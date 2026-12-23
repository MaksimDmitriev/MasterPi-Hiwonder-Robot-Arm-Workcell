# Robot HTTPS API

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
  --exclude ".github" \
  --exclude ".idea" \
  --exclude "docs" \
  --exclude ".DS_Store" \
  . \
  pi@192.168.149.1:~/masterPi-Hiwonder-Robot-Arm-Workcell
```

`--delete` removes destination files that no longer exist locally, except files
matched by the exclusions.

Connect to the robot over SSH:

```sh
ssh pi@192.168.149.1
```

`192.168.149.1` applies only when your computer is connected to the robot's own
Wi-Fi hotspot. When the robot is connected to a home router, the router assigns a
different address. To find it, log in to the robot console and read the MAC
address of the Wi-Fi module:

```sh
cat /sys/class/net/wlan1/address
```

`wlan1` is the USB Wi-Fi adapter the robot uses.

Then look up that MAC address in the router's list of connected devices to get
the robot's IP. Use that IP in place of `192.168.149.1` (or `ROBOT_IP`) in the
commands below.

Password:

```text
raspberrypi
```

## Start the HTTPS server

Use a PEM server certificate whose subject alternative name includes the IP
clients will use. Copy the certificate and its matching private key to
`~/.masterpi-tls/` on the robot. Keep the private key readable only by the server
user (`chmod 600 ~/.masterpi-tls/robot.key`). With a local CA, keep its signing key
on the issuing computer and give clients only the public CA certificate
(`root.crt`).

In the Android app, open **Settings → Robot pairing** and copy the displayed
SHA-256 hash. The server reads `~/.masterpi-tls/paired-phones.json` from the
home directory of the user running it. Create the file on the robot and replace
the example values with the hashes shown in the app. Use a unique label and a
distinct lowercase hash for each phone.

```json
{
  "Primary phone": "1111111111111111111111111111111111111111111111111111111111111111",
  "Backup phone": "2222222222222222222222222222222222222222222222222222222222222222"
}
```

Restart the robot server after adding or removing a pairing. Replacing a
phone's hash revokes its old token. Pair two phones with separate hashes.

Run on the robot, replacing the example IP with the one in the certificate.

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
ROBOT_IP=192.168.1.50
python3 command_server.py --host "$ROBOT_IP" \
  --tls-cert "$HOME/.masterpi-tls/robot.crt" \
  --tls-key "$HOME/.masterpi-tls/robot.key"
```

`--tls-cert` points to the server certificate (with any intermediate certificates
appended). `--tls-key` points to the matching server private key. The three
files are required. The default port is `8000`.

The app sends its bearer token on each request. On startup and on **Connect**,
it calls `POST /control/claim`. Another paired phone can take control when the
robot is idle. During motion, jogging, or an Auto run, it receives `409` and the
current pairing retains control. After a successful takeover, the previous
phone receives `403` on status reads and commands. It can tap **Connect** to
claim control again.

On your client computer, set the robot address and the path to your local CA's
public certificate. Use the same variables for the curl examples below.

```sh
ROBOT_IP=192.168.1.50
ROBOT_CA_CERT="$HOME/masterpi-tls/root.crt"
BASE_URL="https://${ROBOT_IP}:8000"
```

For the curl examples, use a separately registered test token as described in
[the physical robot section of the curl guide](docs/API-CURL.md#12-use-the-physical-robot).
Claim control once before sending commands.

Stop with Ctrl+C. Running `set_home.py` separately still commands the saved home pose.

## Debugging failed readback

Run the server on the robot and capture its HTTP and PWM logs:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 -u command_server.py --host "$ROBOT_IP" --log-level DEBUG \
  --tls-cert "$HOME/.masterpi-tls/robot.crt" \
  --tls-key "$HOME/.masterpi-tls/robot.key" 2>&1 | tee readback-debug.log
```

Stop the existing server before starting this command, so port 8000 belongs to
the process whose logs you are watching. Deploy the updated `command_server.py`
alongside `robot_kinematics.py` first. The default INFO level shows warnings and
errors. Use DEBUG to include HTTP requests, responses, and PWM reads.

From your client computer, test readback without sending a movement command.

```sh
curl --noproxy '*' --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 "$BASE_URL/state"
```

The mobile command sequence is `POST` → empty `204` acknowledgment → `GET /state`
(XYZ commands wait another six seconds before the GET). An OkHttp
`unexpected end of stream` with an EOF while reading the status line means the
connection ended before an HTTP response status arrived. It does not identify
the server-side cause or mean the preceding command failed to move the arm.
Use GET alone while investigating readback.

The HTTP/1.0 server closes the socket after each response and explicitly sends
`Connection: close` on acknowledgments, state responses, and errors. Without
this header, OkHttp can pool the command's socket and attempt the next GET on
that closing connection. This can produce `unexpected end of stream` without
a `/state` request in the server log. Keep automatic
movement retries disabled; deploy the server header fix instead.

The request log includes the ID, method, path, and body when the handler reads one.
The response log includes the same ID, HTTP status, and JSON body when present.
That ID also appears in the client's `X-Request-ID` response header. PWM reads log
the joint and servo ID before reading, then the pulse and elapsed time on success.
The PWM worker thread is named `robot-<request_id>`.

A 503 response body describes the controller error. A serialization failure returns
a JSON 500 before success headers are sent. If curl cannot connect, verify the
robot IP, port, and network path. If certificate verification fails, check the
IP in the certificate and the CA file. For process exits, check the supervisor
logs. If the robot uses systemd, follow the unit's journal
with `journalctl -u <unit-name> -f`.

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

From a computer on the same network, use the client variables from the server setup.

```sh
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 "$BASE_URL/state"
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
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -X POST "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  -d '{"direction":"increase"}'
```

Decrease the gripper pulse by 50:

```sh
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -X POST "$BASE_URL/joints/J1/step" \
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

## POST /joints/{joint}/jog

Start a jog with `{"action":"start","jog_id":"unique-client-id","direction":"increase"}`
(or `decrease`). The server writes the target at the corresponding joint limit at
250 PWM units per second and returns 204 after dispatch. Use
`{"action":"keepalive","jog_id":"unique-client-id"}` to renew the one-second lease
while the control is held. The Android client renews it every 250 ms.

On release, send `{"action":"stop","jog_id":"unique-client-id"}`. The robot reads
that joint's current controller pulse and commands a hold at that pulse before
returning 204. The watchdog performs the same operation if the lease expires.
Hold uses a short 100 ms retarget. A stale ID cannot stop or renew another jog.
Read `GET /state` after stop to refresh the displayed pose. The robot reserves
the controller for the jog until hold succeeds. The watchdog depends on the
controller accepting the read and hold writes.

## POST /joints/angles

Set one or more joints to absolute angles, in degrees:

```sh
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -i -X POST "$BASE_URL/joints/angles" \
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

## Auto mode

Auto mode runs one pick-and-place cycle, originally specified in
[issue #4](https://github.com/MaksimDmitriev/MasterPi-Hiwonder-Robot-Arm-Workcell/issues/4).
The arm starts at Home, transfers from position 1 to 3 and from position 2 to 4,
then returns Home. The cycle has 18 steps. Each step uses the same three-second
movement wait and five-second controller deadline as an individual angle command,
so the full cycle typically takes about 54 seconds.

The sequence is defined in `AUTO_STEPS` in `command_server.py`. Home is
J1 32°, J3 −14.76°, J4 86.4°, J5 2.61°, J6 −1.8°. The other steps change only
the joints listed:

| Step | Action | Angles |
| --- | --- | --- |
| 1 | Home | Home pose |
| 2–5 | Turn to position 1, lower, close gripper, lift | J6 60°, J5 52.61°, J1 12°, J5 2.61° |
| 6–9 | Turn to position 3, lower, open gripper, lift | J6 −60°, J5 52.61°, J1 32°, J5 2.61° |
| 10–13 | Turn to position 2, lower, close gripper, lift | J6 90°, J5 52.61°, J1 12°, J5 2.61° |
| 14–17 | Turn to position 4, lower, open gripper, lift | J6 −90°, J5 52.61°, J1 32°, J5 2.61° |
| 18 | Return home | Home pose |

```sh
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -i -X POST "$BASE_URL/auto"
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -i "$BASE_URL/auto"
```

`POST /auto` needs no body and returns **202 Accepted** with a run ID. It
returns **503** if the controller is still busy with an earlier request.
`GET /auto` returns the current or most recent run:

```json
{"run_id":"7aab44cd12fe","status":"running","milestone":"placed_at_3"}
```

The status is `idle`, `running`, `stopping`, `completed`, `stopped`, or
`failed`. A failed run includes an `error` with the step and stops there.
While a run is active, additional starts and manual movement requests return
**409 Conflict**. The latest milestone advances after each gripper action:
`picked_from_1`, `placed_at_3`, `picked_from_2`, then `placed_at_4`.
It is null before the first pickup. The run status changes to `completed`
after the arm returns Home. A stopped or failed run retains its last milestone.

To stop, send the run ID returned by Start:

```sh
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -i -X POST "$BASE_URL/auto/stop" \
  -H 'Content-Type: application/json' -d '{"run_id":"7aab44cd12fe"}'
```

The current step finishes and the remaining steps are skipped, including the
return to Home. Check `GET /auto` for the terminal status. A body without a
`run_id` returns **400**. Stopping a run that already finished returns **200**
with its unchanged status.

## Errors and timeouts

Errors return JSON with an `error` string:

- **400:** malformed JSON, invalid fields/direction/angle batch, or body outside 1–4096 bytes.
- **404:** unknown endpoint or joint, including J2.
- **408:** request body reception timed out.
- **409:** an outward step hit a PWM limit, Auto is already active, or an Auto stop request refers to an older run.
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

See [the curl testing guide](docs/API-CURL.md) for the robot routes and request
examples. Run `python3 fake_command_server.py --status 404` to test an HTTP status on
your Mac without connecting to the robot.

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
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" -X POST "$BASE_URL/end-effector/position" \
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
