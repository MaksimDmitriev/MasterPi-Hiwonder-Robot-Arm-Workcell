# MasterPi Robot Arm Backend

This backend runs on the MasterPi robot and lets [the mobile app](https://github.com/MaksimDmitriev/Mobile-Robot-Arm-Workcell) read the arm’s position and send movement commands over HTTPS. The [web dashboard](https://github.com/MaksimDmitriev/Web-dashboard-Robot-Arm-Workcell) displays events and crash reports from the app. This README covers deployment, the API routes, and how to test them with curl.

- Laptop on home Wi-Fi: `192.168.1.100`
- Robot on home Wi-Fi: `192.168.1.107`
- Robot on its own Wi-Fi hotspot: `192.168.149.1`

Copy `command_server.py`, `robot_kinematics.py`, `fake_command_server.py` and `set_home.py` into the same
directory on the robot.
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
  pi@192.168.1.107:~/masterPi-Hiwonder-Robot-Arm-Workcell
```

`--delete` removes destination files that no longer exist locally, except files
matched by the exclusions.

Connect to the robot over SSH:

```sh
ssh pi@192.168.1.107
```

If your laptop is connected to the robot's own Wi-Fi hotspot, use
`192.168.149.1` for the SSH and rsync commands above. If the robot's home Wi-Fi
address changes, read the Wi-Fi adapter's MAC address from the robot console:

```sh
cat /sys/class/net/wlan1/address
```

`wlan1` is the USB Wi-Fi adapter the robot uses.

Look up that MAC address in the router's connected devices list. Use the
assigned IP for SSH and rsync. For HTTPS, use an IP included in the server
certificate.

Password:

```text
raspberrypi
```

## Start the HTTPS server

Use a PEM server certificate whose subject alternative name includes the IP
clients will use. The certificate for this setup was generated with the
[Self-signed TLS certificate repository](https://github.com/MaksimDmitriev/Self-signed-TLS-SSL-Certificate).
Copy the server certificate (`robot.crt`) and its matching private key
(`robot.key`) to `~/.masterpi-tls/` on the robot. Keep the private key readable only by the server
user (`chmod 600 ~/.masterpi-tls/robot.key`). With a local CA, keep its signing key
on the issuing computer and give clients only the public CA certificate
(`root.crt`).

In the Android app, open **Settings → Robot pairing** and copy the displayed
SHA-256 hash. The server reads `~/.masterpi-tls/paired-phones.json` from the
home directory of the user running it. Save the example below as
`paired-phones.json` on your laptop and replace the example values with
the hashes shown in the app. Use a unique label and a distinct lowercase hash
for each phone.

```json
{
  "Primary phone": "1111111111111111111111111111111111111111111111111111111111111111",
  "Backup phone": "2222222222222222222222222222222222222222222222222222222222222222"
}
```

From the directory containing `paired-phones.json` on your laptop, copy it to
the robot. If the robot already has pairings, include the ones you want to keep
because this command replaces the file.

```sh
scp -i "$HOME/.ssh/sortibot_ed25519" ./paired-phones.json \
  pi@192.168.1.107:~/.masterpi-tls/paired-phones.json
```

Restart the robot server after adding or removing a pairing. Replacing a
phone's hash revokes its old token. Pair two phones with separate hashes.

Run on the robot, replacing the example IP with the one in the certificate.

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
ROBOT_IP=192.168.1.107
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
ROBOT_IP=192.168.1.107
ROBOT_CA_CERT="$HOME/masterpi-tls/root.crt"
BASE_URL="https://${ROBOT_IP}:8000"
```

Generate a separate test token for curl.

```sh
ROBOT_TOKEN="$(openssl rand -hex 32)"
printf %s "$ROBOT_TOKEN" | openssl dgst -sha256
```

Add the **SHA-256 hash** to `~/.masterpi-tls/paired-phones.json` on the robot.
Copy only the characters after `SHA2-256(stdin)=`.
Use a unique label and restart the server to load the new pairing.
Please note that a new value of `SHA2-256(stdin)=` is generated each time you run the command, so you must update the robot's pairing file with the new hash.

In the same shell, define `robot_curl` for the curl guide and claim control.
Continue after the claim returns `204`.

```sh
robot_curl() {
  curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" -sS -i "$@"
}

robot_curl --max-time 10 -X POST "$BASE_URL/control/claim"
```

Stop with Ctrl+C. Running `set_home.py` separately still commands the saved home pose.

## Joint identifiers and angles

Identifiers follow the physical servo channel numbers, rather than renumbering
joints. There is no configured J2.

| Identifier | Servo channel | Role     |
| --- | --- |----------|
| J1 | 1 | Gripper  |
| J3 | 3 | Wrist    |
| J4 | 4 | Elbow    |
| J5 | 5 | Shoulder |
| J6 | 6 | Base     |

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
  "end_effector_position": {"x": 0.0, "y": 6.0, "z": 18.0},
  "has_control": true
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

Use the [Android app](https://github.com/MaksimDmitriev/Mobile-Robot-Arm-Workcell) for the plus/minus controls. A short tap sends a step.
Pressing and holding a button starts a jog.
Send `{"action":"start","jog_id":"unique-client-id","direction":"increase"}`
(or `decrease`) with a fresh ID of 1–64 characters. The server moves toward the
corresponding joint limit at 250 PWM units per second and returns 204 after dispatch. Use
`{"action":"keepalive","jog_id":"unique-client-id"}` to renew the one-second lease
while the control is held. The Android client renews it every 250 ms, and each
renewal returns 204. If the app closes or loses Wi-Fi before sending stop,
the lease expires one second after start or the most recent renewal. The
watchdog then tries to hold the joint at its current position. Without the
lease, the joint could continue moving toward the limit.

On release, send `{"action":"stop","jog_id":"unique-client-id"}`. The robot reads
the joint's current controller pulse and sends it back as the new target with
a 100 ms movement duration. This replaces the command to move toward the limit
and tells the joint to stay where it is. The server returns 204 after sending
the new target. The watchdog does the same if the lease expires.

Starting a jog returns 409 if the joint is already at the limit in the
requested direction (2500 PWM for `increase`, 500 PWM for `decrease`). A
competing start or a keepalive for a stale or expired jog also returns 409.
A stop with a mismatched ID returns 409 if a jog is active and 204 if there is
no active jog.
Read `GET /state` after stop to refresh the displayed pose.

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
PWM rounding can make these differ slightly from requested values.

## Auto mode

Auto mode runs one pick-and-place cycle.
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

When testing from your laptop, run `POST /auto` first. Once it returns, run
`GET /auto` in the same terminal while the Auto cycle is still running to
check its progress.

```sh
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -i -X POST "$BASE_URL/auto"
curl --cacert "$ROBOT_CA_CERT" -H "Authorization: Bearer $ROBOT_TOKEN" --max-time 10 -i "$BASE_URL/auto"
```

`POST /auto` needs no body and returns **202 Accepted** with a run ID. A second
`POST /auto` while the first cycle is still running returns **409 Conflict**.
The server returns **503** if no Auto cycle is active and the controller is
still busy with an earlier request. `GET /auto` returns the current or most recent run:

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
- **401:** missing or invalid bearer token.
- **403:** the pairing does not hold control.
- **404:** unknown endpoint or joint, including J2.
- **408:** request body reception timed out.
- **409:** an outward step or jog hit a PWM limit, a jog conflicts with another request,
  Auto is already active, an Auto stop refers to an older run, or a control takeover is blocked.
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

See [the curl testing guide](#masterpi-api-testing-from-your-mac) for the robot routes and request
examples. Run `python3 fake_command_server.py --status 404` to test an HTTP status on
your Mac without connecting to the robot.

## Validation

Run the automated tests after changing backend behavior. They exercise the real
request handlers with simulated controller reads and writes, so they can check
which requests trigger errors, whether an invalid request dispatches movement,
and whether the jog watchdog sends a hold when the lease expires. The suite
also checks HTTPS and control claims locally. It needs no robot.

Some failures are hard to trigger on the robot. The tests can simulate a
controller timeout and check that the real server returns `503`, or simulate an
unexpected SDK write error and check that it returns `500`.

```sh
python3 -m unittest discover -s tests -v
```

Use the physical robot to verify the deployed certificate and pairing, to confirm
that `GET /state` works with the installed SDK and firmware, and to observe
whether the arm moves and holds as expected. The implementation accepts an
integer or a one-element list/tuple from `pwm_servo_read_position` and rejects
unavailable or out-of-range readings.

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

Successful manual movement requests return an empty 204 response. Deploy the mobile
and robot updates together so the client no longer tries to decode a JSON XYZ
acknowledgment. The mobile plus/minus buttons issue one step per tap through the
shared client; the robot computes each target from fresh controller PWM.

The mobile client reads `/state` immediately after a successful angle or step
acknowledgment. XYZ commands retain the additional six-second readback delay.
A 409 limit error is shown as "Joint angle limit reached" in a snackbar, keeps
the connection status Connected, and does not retry or request readback. Rejected
commands preserve the last successful readings and UI drafts without advancing
the readback revision. Failed readbacks preserve drafts but clear stored readings.

## MasterPi API testing from your Mac

- To reproduce a specific HTTP status with curl, [run the fake command server on your Mac](#6-run-the-fake-command-server-on-your-mac). Set `--status` to the code you want. The robot can stay disconnected.
- After changing backend behavior, use the [automated validation suite](#validation) to check how the real handlers respond with a simulated controller.

### 1. Routes and status codes

| Request | Success | Failures implemented for that route |
| --- | --- | --- |
| `GET /control` | `200`, `{"has_control":true}` for the current owner | `403` when the paired phone lacks control |
| `POST /control/claim` | `204`, control granted to this pairing | `409` when the robot is busy |
| `GET /state` | `200`, angles, XYZ, and `has_control` | `409` during an active jog, `503` for controller or kinematics failures and timeouts, `500` for unexpected failures |
| `POST /joints/{joint}/step` | `204`, empty | `400`, `404` (unknown joint), `408`, `409`, `500`, `503` |
| `POST /joints/{joint}/jog` | `204`, empty for start, keepalive, and stop | `400`, `404` (unknown joint), `408`, `409`, `500`, `503` |
| `POST /joints/angles` | `204`, empty | `400`, `408`, `409`, `500`, `503` |
| `POST /end-effector/position` | `204`, empty | `400`, `408`, `409`, `422`, `500`, `503` |
| `POST /auto` | `202`, starts one cycle and returns its run ID | `409`, `503` |
| `GET /auto` | `200`, latest run status and milestone | A failed run includes an `error` field |
| `POST /auto/stop` | `200`, returns the current run status and requests a stop if running | `400`, `408`, `409` |
| Unknown GET/POST path | — | `404`, or `401` or `403` if authentication or control checks fail first |
| Unimplemented method such as PUT | — | `501` from Python's base handler, with an HTML error body |

Normal API errors have the shape `{"error":"description"}`. The HTTPS server requires a registered bearer token and returns `401` for missing or invalid credentials. A paired phone needs control to read status or send commands. Those requests return `403` if the phone lacks control. Oversized request bodies return `400`, not `413`; invalid values use `400`, not `422`. Here `422` specifically means that an XYZ target has no inverse-kinematics solution. Unsupported HTTP methods return `501`, not `405`. No route creates a resource with `201`.

### 2. Successful requests

The HTTPS examples use the [README’s curl setup](#start-the-https-server). POST movement examples move the physical arm.

#### Read state → 200

```sh
robot_curl --max-time 10 "$BASE_URL/state"
```

The robot reads controller PWM and calculates XYZ from the same sample. This request never moves the arm.

#### Increment and decrement a joint → 204

```sh
robot_curl --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  --data-binary '{"direction":"increase"}'

robot_curl --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  --data-binary '{"direction":"decrease"}'
```

Each step changes PWM by 50 (4.5°), clamped to 500–2500. Allowed joints are J1, J3, J4, J5, J6; J2 does not exist. Use `/state` after each request to read the updated joint angles.

#### Start, renew, and stop a joint jog → 204

Run the sequence as a block. Keepalive must arrive within the one-second lease
and uses the same ID as start and stop.

```sh
JOG_ID="$(uuidgen)"
robot_curl --fail --max-time 2 "$BASE_URL/joints/J6/jog" \
  -H 'Content-Type: application/json' \
  --data-binary "{\"action\":\"start\",\"jog_id\":\"$JOG_ID\",\"direction\":\"increase\"}" &&
robot_curl --max-time 2 "$BASE_URL/joints/J6/jog" \
  -H 'Content-Type: application/json' \
  --data-binary "{\"action\":\"keepalive\",\"jog_id\":\"$JOG_ID\"}"
robot_curl --max-time 2 "$BASE_URL/joints/J6/jog" \
  -H 'Content-Type: application/json' \
  --data-binary "{\"action\":\"stop\",\"jog_id\":\"$JOG_ID\"}"
robot_curl --max-time 10 "$BASE_URL/state"
```

If stop fails to arrive, the watchdog attempts to hold the joint when the
lease expires. See [the jog API](#post-jointsjointjog) for details.

#### Set one, several, or all absolute angles → 204

```sh
robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":12.5}'

robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J1":12.5,"J3":-12.5}'

robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' \
  --data-binary '{"J1":0,"J3":0,"J4":0,"J5":0,"J6":0}'
```

Angles are finite JSON numbers from −90 to +90 inclusive. An unchanged batch also returns `204`, without moving or waiting. PWM rounding can make readback differ slightly from a requested angle.

#### Set XYZ in centimetres → 204

```sh
robot_curl --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' \
  --data-binary '{"x":-5.5,"y":0,"z":18.25}'
```

All three coordinates are required. Reachability depends on the robot's installed IK SDK.

#### Run one Auto cycle

This starts the pick-and-place cycle on the robot.

```sh
robot_curl --max-time 10 -X POST "$BASE_URL/auto"
robot_curl --max-time 10 "$BASE_URL/auto"
```

Start returns `202` with the run ID. Poll `GET /auto` to see the last completed
milestone and final status. While the cycle is `running` or `stopping`, another
start returns `409` with `Auto mode is already running`, and manual movement
requests return `409` with `Auto mode is running`.

To request a stop, send that run ID in a JSON body to `POST /auto/stop`. An active
run reports `stopping` while the current step finishes, then `stopped` if there
are steps left to skip. If the final step finishes, the run reports `completed`.
Stopping the latest finished run returns its existing status. A different run ID
returns `409` with `Auto run is no longer current`. See the
[Auto API documentation](#auto-mode).

### 3. Validation failures → 400

These reject the request before controller access.

#### Invalid step direction or extra step fields

```sh
robot_curl --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"up"}'

robot_curl --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  --data-binary '{"direction":"increase","step":100}'
```

Expect `{"error":"Expected {\"direction\":\"increase\"} or {\"direction\":\"decrease\"}"}`. Missing direction, uppercase `"Increase"`, `{}`, `null`, and `[]` also fail.

#### Empty angle batch, unknown joint, out-of-range angle, or wrong value type

Run these individually:

```sh
robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{}'

robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J2":0}'

robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":90.01}'

robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":"12.5"}'
```

Empty/unknown-key batches return `Expected a nonempty map of J1, J3, J4, J5, J6 to angles`. Invalid values return `J6 angle must be a finite number from -90 to 90`. Values below −90, booleans, nulls, arrays, and non-finite numbers also fail. A valid joint alongside an invalid joint rejects the whole batch without movement.

#### Missing XYZ field, extra field, or invalid coordinate type

```sh
robot_curl --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":0,"y":0}'

robot_curl --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":0,"y":0,"z":18,"pitch":0}'

robot_curl --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":"0","y":0,"z":18}'
```

The first two return `Expected {"x": number, "y": number, "z": number}`. The third returns `x must be a finite number`. Booleans, nulls, and non-finite coordinates also fail.

#### Malformed JSON, empty body, or body larger than 4096 bytes

```sh
robot_curl --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":'

robot_curl --max-time 10 -X POST "$BASE_URL/joints/angles"

python3 -c 'import sys; sys.stdout.write("x" * 4097)' |
  robot_curl --max-time 10 "$BASE_URL/joints/angles" \
    -H 'Content-Type: application/json' --data-binary @-
```

The oversized request returns `{"error":"Request body must be between 1 and 4096 bytes"}`. Exactly 4096 bytes passes the size check but must still be valid JSON with valid fields. Routes that take a JSON body require a positive Content-Length and reject any Transfer-Encoding header. `POST /auto` needs no body. Content-Type itself is not validated: changing it alone does not reproduce a failure in this API.

### 4. Unknown routes and joints → 404; unsupported methods → 501

```sh
robot_curl --max-time 10 "$BASE_URL/does-not-exist"

robot_curl --max-time 10 "$BASE_URL/joints/J2/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"increase"}'

robot_curl --max-time 10 "$BASE_URL/joints/J6/angle" \
  -H 'Content-Type: application/json' --data-binary '{"angle_degrees":0}'

robot_curl --max-time 10 "$BASE_URL/end-effector/position"

robot_curl --max-time 10 -X PUT "$BASE_URL/state"
```

The first four return `404`; the old single-joint angle endpoint and separate XYZ GET endpoint have been removed. The last request returns `501` with an HTML error body. DELETE, PATCH, HEAD, and OPTIONS are also unimplemented and return `501`. Paths are exact: `/state/` and `/state?test=1` return `404`.

After a real `500`, controller timeout, or client timeout, read state before
retrying. An SDK write already sent may still move the arm.

### 5. Request body reception timeout → 408

Use the authenticated HTTPS connection. The handler times out after five seconds waiting for body bytes. Send a declared two-byte body with a seven-second gap:

```sh
{ printf '{'; sleep 7; printf '}'; } |
  robot_curl --max-time 15 -X POST --upload-file - \
    -H 'Content-Type: application/json' \
    -H 'Content-Length: 2' \
    -H 'Transfer-Encoding:' \
    -H 'Expect:' \
    "$BASE_URL/joints/angles"
```

Expect `408` with `{"error":"Could not read request body in time"}`. The upload form streams stdin; `--data-binary @-` would buffer the input first and would not reproduce this delay. Transfer-Encoding is suppressed because the API rejects it with `400`. Keep curl's overall timeout above the server's five-second body timeout. This is different from the controller deadline (`503`).

### 6. Run the fake command server on your Mac

Run the fake status server locally with the status you want to test.

```sh
python3 fake_command_server.py --host 127.0.0.1 --status 404
```

In another terminal, send any request to see the configured status and empty body.

```sh
curl -sS -i --max-time 5 http://127.0.0.1:8001/state
```

Stop the fake server with Ctrl+C, then repeat the request to test a connection failure.

```sh
curl -sS -i --connect-timeout 3 --max-time 5 \
  -w '\nHTTP status: %{http_code}\n' http://127.0.0.1:8001/state
echo "curl exit code: $?"
```

With nothing listening on port 8001, expect curl exit code `7` and HTTP status `000`. `000` means curl received no HTTP response; it is not a server status code. Network/client timeouts can instead produce exit code `28`. A stopped server cannot return `503`.

Without `--fail`, an HTTP error such as `400` normally still gives curl exit code `0`: HTTP communication succeeded. Inspect the HTTP status separately.
