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

Example response **if the controller reports the saved home pulses**:

```json
{
  "source": "controller_pwm",
  "angle_reference": "1500 PWM = 0 degrees; 500..2500 PWM = -90..90 degrees",
  "joints": {
    "J1": {"servo_id": 1, "role": "gripper", "pulse": 2500, "angle_degrees": 90.0},
    "J3": {"servo_id": 3, "role": "joint", "pulse": 1336, "angle_degrees": -14.76},
    "J4": {"servo_id": 4, "role": "joint", "pulse": 2460, "angle_degrees": 86.4},
    "J5": {"servo_id": 5, "role": "joint", "pulse": 1529, "angle_degrees": 2.61},
    "J6": {"servo_id": 6, "role": "base", "pulse": 1480, "angle_degrees": -1.8}
  }
}
```

Every request reads all five channels from the controller, sequentially. The
response is not cached or an atomic hardware snapshot. A missing/invalid reading
returns HTTP 503, rather than substituting a saved command or home value.
Controller PWM readback does not prove that the physical servo reached its target.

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

For J6 starting at 1480, an increase responds:

```json
{
  "status": "sent",
  "joint": "J6",
  "direction": "increase",
  "previous_pulse": 1480,
  "applied_delta_pulse": 50,
  "limited": false,
  "target": {"servo_id": 6, "role": "base", "pulse": 1530, "angle_degrees": 2.7}
}
```

`target` describes the command sent; the response waits for the movement duration
but does not verify physical arrival. Query `/state` to read the controller again.
Near a limit the applied step can be smaller than 50 and `limited` is true. At the
limit an outward step sends nothing and returns `status: "unchanged"` with zero
delta. Requests execute serially. Avoid running another app that controls the
same channels or reads the same serial connection at the same time.

## POST /joints/{joint}/angle

Set a single joint to an absolute angle (decimal values from −90° to +90°):

```sh
curl --max-time 10 -X POST http://ROBOT_IP:8000/joints/J6/angle \
  -H 'Content-Type: application/json' \
  -d '{"angle_degrees":12.5}'
```

The server reads the current pulse, converts the requested angle to the nearest
integer PWM pulse using `round(1500 + angle_degrees * 2000 / 180)`, and moves only
that joint over 3 seconds. If the pulse already matches, no movement is sent.
Values outside −90…90, non-finite values, booleans, strings, and extra fields
return HTTP 400 without accessing the controller. J2 returns HTTP 404.
The response includes `status`, `joint`, `requested_angle_degrees`,
`previous_pulse`, and `target` (the same pulse/angle structure as step responses).
PWM rounding means the target can differ slightly from the requested decimal.
Query `/state` for controller readback; the target is not measured arrival.
The same serialization and timeout rules as step commands apply.

## Errors and timeouts

Errors return JSON with an `error` string:

- **400:** malformed JSON, invalid fields/direction, or body outside 1–4096 bytes.
- **404:** unknown endpoint or joint, including J2.
- **408:** request body reception timed out.
- **503:** controller read unavailable/invalid, request timed out, or controller busy.
- **500:** unexpected SDK/movement failure.

Controller operations have a five-second response deadline. A blocked SDK call
keeps exclusive access until it finishes; subsequent requests return 503 instead
of queuing movements. A read that completes after the deadline cannot initiate a
step. An already-started SDK write cannot be cancelled: after a movement timeout
or failure, query state before retrying, since another relative step could cause
additional movement. Restart the server if the SDK remains blocked indefinitely.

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
movement duration, then return an acknowledgment:

```json
{"status":"sent","target":{"x":-5.5,"y":0,"z":18.25},"duration_seconds":3.0}
```

The existing five-second controller request timeout remains separate from the
three-second movement duration. Timed-out SDK work keeps the controller locked
until it ends, preventing overlapping commands. A timeout cannot cancel a command
already sent by the SDK.

The mobile shared client waits another six seconds after a successful XYZ
response before `GET /state`, which returns controller PWM joint angles.
The Android Manual screen has a card with X (cm), Y (cm), and Z (cm) stacked
vertically. Its Send button submits all three values together; typing does not
move the arm. The XYZ command and delay are shared with future iOS UI code.

## Read end-effector position

```sh
curl http://192.168.149.1:8000/end-effector/position
```

```json
{"x":0.0,"y":6.0,"z":18.0,"source":"controller_pwm_fk","units":"cm"}
```

Every call reads the current PWM positions for servos 3, 4, 5, and 6, subtracts
SDK deviation offsets, and computes forward kinematics using the installed
SDK's servo ranges and link lengths. It never returns a cached requested target.
It does not move the robot or add a movement delay. A failed PWM read or invalid
kinematics configuration returns 503.

The conversion follows the geometry and pulse mapping in Hiwonder's official
[MasterPi SDK](https://github.com/Hiwonder/MasterPi/tree/main/masterpi_sdk/kinematics_sdk/kinematics).
The reference point is the SDK's gripper tip (closed gripper), in centimetres.
The returned position is estimated from controller PWM, not measured by tool
position sensors.