# Robot HTTP API

Copy `command_server.py` and `set_home.py` into the same directory on the robot.
The server uses the installed SDK at
`/home/pi/MasterPi/masterpi_sdk/common_sdk` and needs no additional Python packages.
The SDK must support `pwm_servo_read_position`; startup enables reception for readback.
Starting the server does not move the arm.

Sync from this project directory:

```sh
rsync -av --delete \
  -e "ssh -i $HOME/.ssh/sortibot_ed25519" \
  --exclude "__pycache__" \
  --exclude ".venv" \
  --exclude ".git" \
  --exclude "tests" \
  --exclude ".gitignore" \
  . \
  pi@192.168.149.1:~/masterPi-Hiwonder-Robot-Arm-Workcell
```

`--delete` removes destination files that no longer exist locally, except files
matched by the exclusions.

Connect to the robot over SSH:

```sh
ssh pi@192.168.149.1
```

Password:

```text
raspberrypi
```

Run on the robot:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 command_server.py
```

Use `--host 127.0.0.1` for robot-local access or `--port 8001` to change the port.
The default is `0.0.0.0:8000`, with no authentication; use a trusted local network.
Stop with Ctrl+C. Running `set_home.py` separately still commands the saved home pose.

## Joint identifiers and angles

Identifiers follow the physical servo channel numbers, rather than renumbering
joints. There is no configured J2.

| Identifier | Servo channel | Role |
| --- | --- | --- |
| J1 | 1 | Gripper |
| J3 | 3 | Arm joint |
| J4 | 4 | Arm joint |
| J5 | 5 | Arm joint |
| J6 | 6 | Base |

`pulse` is in PWM microseconds, bounded to 500–2500. The existing project's
500–2500 → 0–180° mapping is centered at zero for this API:

```text
angle_degrees = (pulse - 1500) * 180 / 2000
500 → -90°       1500 → 0°       2500 → +90°
```

These signed angles lie within −180°…+180°, but span only 180° in total. Mapping
500–2500 to −180°…+180° would instead imply 360° of travel. Angles describe the
controller PWM convention, not calibrated link angles. For J1, the angle is a
servo command equivalent, not the opening angle between the gripper fingers.

## GET /state

From a computer on the same network, replace `ROBOT_IP` with the robot's IP:

```sh
curl --max-time 10 http://ROBOT_IP:8000/state
```

Example response (illustrative values):

```json
{
  "joints": {
    "J1": 0.0,
    "J3": 12.51,
    "J4": 0.0,
    "J5": 0.0,
    "J6": 0.0
  },
  "end_effector_position": {"x": 0.0, "y": 6.0, "z": 18.0}
}
```

Joint values are degrees; XYZ values are centimetres. Each request reads all five
controller channels exactly once, sequentially under one exclusive controller
lock. The server converts these readings to joint angles and uses the same PWM
values for servos 3–6 to calculate end-effector XYZ with forward kinematics.
The response has no diagnostic servo IDs, PWM, source, or units fields.

Both sections are returned together only after all reads and calculations succeed.
Missing/invalid PWM readings, unavailable IK SDK, or invalid kinematics return 503
with an error, without partial state or cached targets. A state request never
moves the robot. Controller PWM readback does not prove physical arrival.

The former flat `/state` response and separate `GET /end-effector/position` have
been replaced by this combined response. The removed GET route returns 404.
`POST /end-effector/position` remains available and now returns 204 on success.
Deploy mobile and robot together.

## POST /joints/{joint}/step

Increase the base pulse by 50:

```sh
curl --max-time 10 -X POST http://ROBOT_IP:8000/joints/J6/step \
  -H 'Content-Type: application/json' \
  -d '{"direction":"increase"}'
```

Decrease the gripper pulse by 50:

```sh
curl --max-time 10 -X POST http://ROBOT_IP:8000/joints/J1/step \
  -H 'Content-Type: application/json' \
  -d '{"direction":"decrease"}'
```

Use any identifier in the table. Each request reads that channel's current
controller pulse, adds or subtracts **50 PWM units** (4.5° on this scale), clamps
to 500–2500, and sends only that channel with a 3-second duration. Increase and
decrease refer to pulse direction; physical rotation depends on servo mounting.
No client-supplied step size is accepted.

Success returns **204 No Content**, after waiting for the movement duration.
Near a limit, a step can be smaller than 50 PWM units and still succeeds with
204: for example, 2480 + 50 moves to 2500.

An outward step from an existing boundary (2500 + increase, or 500 + decrease)
returns **409 Conflict**, with no movement and no movement-duration wait:

```json
{"error":"Joint angle limit reached"}
```

An inward step from either boundary is allowed. `GET /state` provides fresh
reported angles and XYZ after successful movement. The response acknowledges
movement without verifying physical arrival. Requests execute serially; the
controller lock prevents overlapping SDK access.

## POST /joints/angles

Set one or more joints to absolute angles, in degrees:

```sh
curl --max-time 10 -i -X POST http://ROBOT_IP:8000/joints/angles \
  -H 'Content-Type: application/json' \
  -d '{"J1":12.5,"J3":23.5}'
```

The body must be a nonempty subset of J1, J3, J4, J5, and J6. Each value must
be a finite JSON number from −90 to +90, inclusive. Unknown keys, booleans,
strings, nulls, and invalid angles reject the entire batch with HTTP 400 before
any controller access. To send all angles, include all five keys.

Under the exclusive controller lock, the server reads every requested joint and
converts angles to PWM with the existing rounding:
`round(1500 + angle_degrees * 2000 / 180)`. After all reads succeed, it sends
changed targets together in one `pwm_servo_set_position` call lasting three
seconds, then waits once for movement completion. An unchanged batch sends no
movement and does not wait. A failed or timed-out read cannot dispatch movement.

Success returns **204 No Content**, including an unchanged batch. There is no
JSON acknowledgment to decode. Query `/state` for fresh controller readings;
PWM rounding can make these differ slightly from requested values. The old
`POST /joints/{joint}/angle` endpoint has been removed and returns 404.

Deploy this API and the updated mobile client together: both the `/state`
response shape and the absolute-angle endpoint have changed. The mobile client
reads `/state` immediately after the angle acknowledgment. Enter sends one field;
**Send all angles to robot** sends all five valid drafts. A successful readback
replaces every draft, including unsent edits, even if reported angles are
unchanged. A failed read preserves drafts. The existing XYZ delay is unchanged.

## Errors and timeouts

Errors return JSON with an `error` string:

- **400:** malformed JSON, invalid fields/direction/angle batch, or body outside 1–4096 bytes.
- **404:** unknown endpoint or joint, including J2.
- **408:** request body reception timed out.
- **409:** an outward step was requested from an existing PWM limit.
- **422:** an end-effector coordinate is unreachable.
- **503:** controller read unavailable/invalid, request timed out, or controller busy.
- **500:** unexpected SDK/movement failure.

For POST commands, 400, 404, 409, and 422 are rejections before movement is
dispatched. Mobile handles them as `RobotCommandRejectedException`, preserves the
last successful angles, XYZ, and readback revision, and displays the error in a
snackbar while remaining Connected. Those readings are a previous snapshot, not
a new measurement. Controller failures (503), unexpected failures (500), and a
failed readback after a successful command are not treated as harmless rejections;
the client clears readings when the command outcome may be uncertain.

Controller operations have a five-second response deadline. A blocked SDK call
keeps exclusive access until it finishes; subsequent requests return 503 instead
of queuing movements. A read that completes after the deadline cannot initiate a
step or angle batch. An already-started SDK write cannot be cancelled: after a movement timeout
or failure, query state before retrying, since another relative step could cause
additional movement. Restart the server if the SDK remains blocked indefinitely.

## Test requests with curl on macOS

See [the curl testing guide](docs/API-CURL.md) for every robot endpoint,
successful responses, validation errors, and steps to reproduce each failure
code. It includes a local fake-controller launcher so you can test limits,
timeouts, and SDK failures on your Mac without moving the physical arm.

## Validation

Run hardware-free HTTP and controller tests:

```sh
python3 -m unittest discover -s tests -v
```

Live readback still needs verification on the robot with its installed SDK and
firmware. The implementation accepts an integer or a one-element list/tuple from
`pwm_servo_read_position`, and rejects unavailable or out-of-range readings.

## Set end-effector position

```sh
curl -X POST http://192.168.149.1:8000/end-effector/position \
  -H 'Content-Type: application/json' \
  -d '{"x":-5.5,"y":0,"z":18.25}'
```

All three fields are required and must be finite JSON numbers. Positive, negative,
and zero values are accepted. The
[Hiwonder API documentation](https://docs.hiwonder.com/projects/MasterPi/en/latest/docs/7.basic_course_kinematics.html)
does not specify independent bounds for these coordinates; the SDK determines
reachability. A target with no IK solution returns HTTP 422 and an `error` message.
Invalid payloads return 400, and an unavailable IK SDK returns 503.

The server lazily loads `kinematics.arm_move_ik.ArmIK` from
`/home/pi/MasterPi/masterpi_sdk/kinematics_sdk` and binds it to the same Board
instance used for PWM commands and state reads. Deploy `robot_kinematics.py` beside `command_server.py` and install the MasterPi
kinematics SDK on the robot. Starting the server does not issue an IK movement.

The command calls `MasterPiKinematics.move_to(ArmCoordinate(x, y, z), move_time_ms=3000)`.
This matches the dashboard's `KinematicsArm.move_to`: it delegates to
`setPitchRangeMoving((x, y, z), -90, -90, 0, 3000)` and waits for the SDK-reported
movement duration. Coordinates are in centimetres; pitch defaults to -90 degrees
with a search range of -90 to 0 degrees. `MOVE_DURATION_SECONDS = 3.0` is shared by IK movements, direct
`pwm_servo_set_position` commands, and `set_home.py`. `MOVE_DURATION_MS` converts
that constant for IK. Commands retain the controller lock while waiting for the
movement duration, then return **204 No Content**, with no JSON body.

The existing five-second controller request timeout remains separate from the
three-second movement duration. Timed-out SDK work keeps the controller locked
until it ends, preventing overlapping commands. A timeout cannot cancel a command
already sent by the SDK.

The mobile shared client waits another six seconds after a successful XYZ
response before `GET /state`, which returns both angles and estimated XYZ.
The Android Manual screen has a card with X (cm), Y (cm), and Z (cm) stacked
vertically. Its Send button submits all three values together; typing does not
move the arm. The XYZ command and delay are shared with future iOS UI code.

## End-effector readback in /state

The `end_effector_position` section of `GET /state` uses the installed SDK's servo
ranges, deviation offsets, and link lengths. It computes XYZ from the same PWM
sample used for the joint angles, without additional hardware reads. The reference
point is the SDK's gripper tip (closed gripper), in centimetres. Position is
estimated from controller PWM, not measured by tool position sensors.

The conversion follows the geometry and pulse mapping in Hiwonder's official
[MasterPi SDK](https://github.com/Hiwonder/MasterPi/tree/main/masterpi_sdk/kinematics_sdk/kinematics).

## Mobile command integration

All successful movement endpoints return an empty 204 response. Deploy the mobile
and robot updates together so the client no longer tries to decode a JSON XYZ
acknowledgment. The mobile plus/minus buttons issue one step per tap through the
shared client; the robot computes each target from fresh controller PWM.

The mobile client reads `/state` immediately after a successful angle or step
acknowledgment. XYZ commands retain the additional six-second readback delay.
A 409 limit error is shown as "Joint angle limit reached" in a snackbar, keeps
the connection status Connected, and does not retry or request readback. Rejected
commands preserve the last successful readings and UI drafts without advancing
the readback revision. Failed readbacks preserve drafts but clear stored readings.
