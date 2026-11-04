# Robot HTTP API

Deploy this project directory to the robot, including `command_server.py`,
`robot_kinematics.py`, `serial_ownership.py`, and `install_masterpi_http.py`.
The server uses the installed SDK at
`/home/pi/MasterPi/masterpi_sdk/common_sdk` and needs no additional Python packages.
The SDK must support `pwm_servo_read_position`; startup enables reception for readback.
The HTTP server itself does not move the arm at startup.

If the stock `MasterPi.py` service is running, use the shared-Board integration
below. Opening another SDK `Board()` in a separate HTTP process lets two receiver
threads compete for `/dev/ttyAMA0`; the SDK can report a serial read exception
and leave PWM reads blocked. The integration runs HTTP in the existing MasterPi
process with its existing Board and receiver, keeping the stock RPC, camera,
and battery monitoring available. It does not forward through the vendor RPC
methods, whose angle mapping and bus-servo readback differ from this PWM API.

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

## Keep MasterPi running with shared-Board HTTP

### Changes outside this repository

The hook implementation changes the installed vendor program on the robot.
These files live outside this project checkout:

| Robot file or configuration | Required action for the hook implementation |
| --- | --- |
| `/home/pi/MasterPi/MasterPi.py` | Insert the HTTP startup hook inside `startTruckPi()`, immediately after `Running.cam = cam` and before the main `while True` loop. The installer performs this edit. |
| `/home/pi/MasterPi/MasterPi.py.workcell-http.bak` | The installer creates this backup of the original vendor file before applying the hook. Keep it for rollback. |
| `/home/pi/MasterPi/rpc_server.py` | No edit required. Existing vendor RPC remains available; the HTTP handler uses the existing Board directly. |
| `/home/pi/MasterPi/masterpi_sdk/common_sdk/common/ros_robot_controller_sdk.py` | No edit required. Keep the installed SDK's constructor and receiver implementation. |
| Existing MasterPi service/supervisor configuration | No configuration edit required. Restart the existing service after installing or removing the hook. Identify its actual launcher using the commands below. |

With the project deployed at `/home/pi/masterPi-Hiwonder-Robot-Arm-Workcell`, the
inserted code is:

```python
    Running.cam = cam

    # BEGIN workcell shared-Board HTTP
    sys.path.insert(0, '/home/pi/masterPi-Hiwonder-Robot-Arm-Workcell')
    from command_server import start_http_server as _start_workcell_http
    _workcell_http_server = _start_workcell_http(
        board, host='0.0.0.0', port=8000, log_level='INFO',
    )
    # END workcell shared-Board HTTP

    while True:
        # Existing MasterPi main loop continues here.
        ...
```

Only the marked block is added. Keep MasterPi's existing `board = Board()` and
`board.enable_reception()` calls. The hook passes that same object to the HTTP
handler and does not create another Board. The installer records the actual
project path and selected host, port, and log level; the values above show the
default deployment.

### Install and verify the hook

Run these commands on the robot after deploying the project. First preview the
hook against the installed vendor file:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 install_masterpi_http.py
```

The installer checks the structure of `/home/pi/MasterPi/MasterPi.py` and inserts
the hook after `Running.cam = cam`, before its main loop. This layout was checked
against the vendor file supplied from the robot. An unsupported layout is rejected
for inspection. The default command only displays the diff.

Apply the hook:

```sh
python3 install_masterpi_http.py --apply
```

If the vendor file requires elevated write permissions, run that installer command
with `sudo`. It preserves a backup at
`/home/pi/MasterPi/MasterPi.py.workcell-http.bak`. Repeating installation with the
same configuration does nothing; changing an existing hook or overwriting an
existing backup requires review. The SDK and `rpc_server.py` are left as installed.

Restart the **existing** MasterPi service once to load the hook. Find its actual
launcher first; do not assume a systemd unit name:

```sh
ps -eo pid,args | grep '[M]asterPi.py'
# Replace PID below with the PID from that output:
sudo systemctl status PID --no-pager -l
# If systemd owns it, use the unit shown above:
sudo systemctl restart YOUR_MASTERPI_UNIT
```

If it is managed by a different supervisor, restart that existing service instead.
Restarting MasterPi also repeats its normal initialization, which includes the
vendor's startup servo positioning. The HTTP hook adds no startup movements.
The installer does not stop or restart services itself.

After restart, test fresh readback:

```sh
curl --noproxy '*' --max-time 10 http://127.0.0.1:8000/state
sudo fuser -v /dev/ttyAMA0
```

HTTP is now served by the MasterPi process; there should be no additional
`command_server.py` process using the UART. Do not start `python3 command_server.py`
alongside this mode. A bind failure on port 8000 is raised during MasterPi startup,
so stop any old standalone HTTP process before restarting the integrated service.

Use one arm-control interface at a time: vendor RPC or autonomous modes can still
issue competing movement targets. Sharing the receiver solves serial contention;
it does not arbitrate control between those applications. The SDK's existing
servo-read lock is shared because both interfaces use the same Board.

The default listener remains `0.0.0.0:8000`, with INFO logs from `command_server`.
To choose another host, port, or log level before the first installation, pass
`--host`, `--port`, or `--log-level` to the installer. For DEBUG logs, include
`--log-level DEBUG` in both preview and apply commands. The project path is saved
in the hook, so keep the deployed directory at that location.

To undo the integration, restore the backup and restart the same service:

```sh
cp /home/pi/MasterPi/MasterPi.py.workcell-http.bak /home/pi/MasterPi/MasterPi.py
```

Use `sudo cp` if required by the installed file's permissions. The backup is kept.
MasterPi's own startup and hardware still require live verification on the robot.

### Switching between the hook and RPC experiments

Git commits and `git revert` affect this repository only. They do not undo edits
to the installed `/home/pi/MasterPi/MasterPi.py`, its backup, or any vendor RPC/SDK
files changed during an experiment.

If the hook has been installed, restore the original `MasterPi.py` from its backup
and restart the existing MasterPi service **before deploying a repository version
without `start_http_server`**. Otherwise, the remaining vendor hook will try to
import a function that the reverted project no longer provides. If the hook has
never been installed, no vendor rollback is needed.

The hook implementation can be preserved as a commit followed by a revert commit
while testing RPC. To restore it later, revert that revert commit:

```sh
git revert REVERT_COMMIT_SHA
```

Review any conflicts with subsequent RPC work, redeploy the restored project, and
then preview/apply the hook again using the installation steps above. Reinstalling
after restoring the original vendor file requires reviewing the retained backup
first, because the installer refuses to overwrite it. Changes made outside the
repository for the RPC experiment must be reviewed separately.

## Standalone HTTP mode

Use this mode when the vendor service and any other UART users are stopped:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 command_server.py
```

Use `--host 127.0.0.1` for robot-local access or `--port 8001` to change the port.
The default is `0.0.0.0:8000`, with no authentication; use a trusted local network.
Stop with Ctrl+C. Standalone startup checks accessible Linux `/proc` descriptors
before constructing a Board and reports existing owners, such as
`MasterPi.py (PID 733)`, instead of knowingly opening a second connection. This
is a startup check, not a kernel lock: it cannot inspect protected descriptors
belonging to other users or stop another program opening the UART later. Use
`sudo fuser -v /dev/ttyAMA0` when checking all users.

Running `set_home.py` separately still commands the saved home pose and now uses
the same ownership check. While MasterPi owns the UART, use the existing HTTP
angle endpoint instead of opening a second Board with that script.

## Debugging failed readback

For shared-Board mode, install with `--log-level DEBUG` and capture the existing
MasterPi service's journal/output. For standalone mode, run with detailed logs:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 -u command_server.py --log-level DEBUG 2>&1 | tee readback-debug.log
```

Stop the existing server before starting this command, so port 8000 belongs to
the process whose logs you are watching. Deploy the updated `command_server.py`
alongside `robot_kinematics.py` first. INFO logs are enabled by default; DEBUG
also records raw SDK result values/types and calculated XYZ.

Test readback without sending a movement command, first on the robot:

```sh
curl --noproxy '*' -v --max-time 10 http://127.0.0.1:8000/state
```

Then repeat from the computer on the robot network:

```sh
curl --noproxy '*' -v --max-time 10 http://192.168.149.1:8000/state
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
any new connection or `/state` dispatch in the server log. Keep automatic
movement retries disabled; deploy the server header fix instead.

Each accepted connection receives a `request_id`, also returned in the
`X-Request-ID` response header. The controller worker's thread name is
`robot-<request_id>`, matching its HTTP logs. Logs show:

- HTTP acceptance, method/path dispatch, response status/byte count, and elapsed time.
- Kinematics SDK loading, each joint's PWM read start/completion, and forward kinematics.
- Controller timeouts and busy rejections; a timed-out SDK worker retains the lock
  until it finishes, and its later completion is logged separately.
- Full tracebacks for controller/kinematics failures, including underlying exceptions
  previously hidden behind HTTP 503 messages, plus serialization/socket failures.

If the last stage is a PWM read start followed by a timeout, that SDK call is
blocked. A 503 traceback identifies SDK loading, calibration, or read failures.
A response serialization error now returns JSON HTTP 500 before any success
headers are sent; previously an unencodable result could close the connection
without an HTTP response. This is one possible EOF cause, not a diagnosis from
the Android exception alone.

If robot-local curl succeeds but remote curl fails, investigate the listener and
network path. If there is no accepted-connection log for a failed attempt, verify
the robot IP/port and which server process owns it. A process crash or termination
can still end a connection without an application traceback; check the terminal
or service supervisor logs in that case. If the robot uses systemd, capture the
actual unit's journal as well with `journalctl -u <unit-name> -f`.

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
