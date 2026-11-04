# Robot HTTP API

The phone-facing HTTP server sends its movement and state requests to the existing
MasterPi process through JSON-RPC on `127.0.0.1:9030`. MasterPi performs the hardware
operations using its existing `Board` and UART receiver. The HTTP process and
`set_home.py` do not construct a Board or open `/dev/ttyAMA0`.

Deploy `command_server.py`, `rpc_client.py`, `workcell_rpc.py`,
`robot_kinematics.py`, and `set_home.py` together.
MasterPi needs its installed SDK, reception enabled, and the RPC extension below.
No additional Python packages are needed beyond the existing MasterPi environment.
Starting the HTTP server or registering the RPC extension does not move the arm.

## Why PWM is retained with RPC

The user's arm servos are labelled **LDX-218**. Hiwonder specifies their control
method as PWM with 500–2500-microsecond pulses:
[LDX-218 specifications](https://www.hiwonder.com/products/ldx-218).
These servos do not provide the bus-servo communication interface. Calling
`bus_servo_set_position()` targets the controller's bus-servo interface; it does
not generate the PWM output required by these motors. Changing numeric ranges
or rewriting the server cannot add bus-protocol support to the servo hardware.

PWM and bus servos can both move robot joints, but use different hardware
interfaces. A PWM channel number and a bus-servo ID are separate addresses.
`pwm_servo_read_position()` returns a controller pulse-width value; the app derives
an angle from it. It is not an independent measurement of the physical shaft angle.
The existing `GetBusServosPulse` RPC calls `bus_servo_read_position()` and cannot
substitute for PWM readback. See the separate PWM/bus API sections in
[Hiwonder's expansion-board API post](https://forum.hiwonder.com.cn/t/uhandpi-5-api/817).

The serial contention problem is a separate software issue: the original HTTP
server and MasterPi both enabled independent readers of the same UART byte stream.
Ordinary Python Board objects belong to their creating process. This implementation
routes the project's controller access through MasterPi instead of creating another
receiver. RPC is communication between programs; it can request PWM operations
without changing the installed servo hardware or the app's angle convention.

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

## Install PWM readback in the system RPC API

The vendor file to edit is **`/home/pi/MasterPi/rpc_server.py`**, outside this
repository. A reference copy is included in `robot/rpc_server.py`.
Before editing the vendor file on the robot, make a backup:

```sh
cp /home/pi/MasterPi/rpc_server.py /home/pi/MasterPi/rpc_server.py.workcell-rpc.bak
```

Keep any existing backup; choose another backup filename if that one already exists.
In `rpc_server.py`, paste this inside `set_board()`, immediately after `avoidance.AK = AK`:

```python
    sys.path.insert(0, '/home/pi/masterPi-Hiwonder-Robot-Arm-Workcell')
    from workcell_rpc import WorkcellRPC

    names = ("GetPWMServoPosition", "WorkcellRequest")
    existing = []
    for name in names:
        try:
            existing.append(dispatcher[name])
        except KeyError:
            existing.append(None)

    if any(method is not None for method in existing):
        service = getattr(existing[0], "__self__", None)
        if not (
            isinstance(service, WorkcellRPC)
            and service.controller.board is board
            and existing[0] == service.get_pwm_servo_position
            and existing[1] == service.request
        ):
            raise ValueError(
                "Workcell RPC method names are already registered "
                "by another service"
            )
    else:
        service = WorkcellRPC(board)

        logging.getLogger("workcell_rpc").setLevel(logging.INFO)
        logging.getLogger("command_server").setLevel(logging.INFO)

        dispatcher["GetPWMServoPosition"] = service.get_pwm_servo_position
        dispatcher["WorkcellRequest"] = service.request
```

Keep the existing `color_detect.initMove()` and `board.set_buzzer(...)` lines after
this block. `sys` and `logging` are already imported by the vendor file.
Use the actual deployed project directory if it differs. `board` is the object
MasterPi already assigns to the vendor RPC module. The supplied MasterPi calls
`set_board()` twice; registration is idempotent and retains one controller and lock.
If you edit the repository's `robot/rpc_server.py` copy, copy the edited file to
`/home/pi/MasterPi/rpc_server.py` on the robot after preserving its original backup.
`workcell_rpc.py` contains the readback implementation and the methods registered
on the existing RPC dispatcher:

| RPC method | Behavior |
| --- | --- |
| `GetPWMServoPosition(servo_id)` | Fresh PWM readback for one of channels 1, 3, 4, 5, 6 through `board.pwm_servo_read_position()`. Returns the servo ID and pulse value. |
| `WorkcellRequest(operation, payload)` | Runs the complete state, joint step, joint angle, or XYZ operation using the same Board, controller lock, and five-second timeout. |

The project routes movements through `WorkcellRequest` too. This preserves the
existing raw PWM conversion, calibration/FK/IK behavior, batch dispatch, movement
duration, and busy/timeout handling. The vendor's `SetPWMServo` uses a reversed
angle mapping and applies deviation offsets; forwarding the app's existing angle
values to it directly would change movement behavior. Existing vendor methods
remain registered for the vendor applications.

Deploy the project modules before restarting MasterPi so it can import `WorkcellRPC`.
Use `sudo` for editing or copying the vendor file if required by its permissions.
For detailed controller logs, change both `logging.INFO` values in the pasted block
to `logging.DEBUG`, then restart MasterPi.

External changes required for this RPC implementation:

| Robot file/configuration outside the project | Required change |
| --- | --- |
| `/home/pi/MasterPi/rpc_server.py` | Register the extension inside `set_board()` using the block above. |
| `/home/pi/MasterPi/rpc_server.py.workcell-rpc.bak` | Manually preserve the original vendor RPC file before editing. |
| `/home/pi/MasterPi/MasterPi.py` | No new HTTP startup hook. If the earlier hook experiment was installed, restore its original backup before using this separate HTTP process. |
| `/home/pi/MasterPi/masterpi_sdk/common_sdk/common/ros_robot_controller_sdk.py` | Keep the installed SDK unchanged; MasterPi already enables reception. |
| MasterPi service/supervisor configuration | Keep the existing launcher; restart its existing service to load the RPC registration. |

Find the actual MasterPi launcher before restarting it; the unit name has not been
assumed or verified:

```sh
ps -eo pid,args | grep '[M]asterPi.py'
# Replace PID with the PID shown above:
sudo systemctl status PID --no-pager -l
# If systemd owns the process, use the actual unit shown above:
sudo systemctl restart YOUR_MASTERPI_UNIT
```

Use the equivalent restart action if another supervisor manages MasterPi. Restarting
MasterPi repeats its normal vendor initialization, including startup servo
positioning; the RPC extension adds no movement at registration.

Test the new readback RPC locally on the robot before starting the HTTP server:

```sh
curl --noproxy '*' --max-time 7 http://127.0.0.1:9030/ \
  -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"GetPWMServoPosition","params":{"servo_id":6}}'
```

Example success, with an illustrative pulse value:

```json
{"jsonrpc":"2.0","id":1,"result":{"status":200,"payload":{"servo_id":6,"pulse":1500}}}
```

The new RPC methods return a `status`/`payload` result: readback/state succeeds
with 200, movements with 204 and a null payload, and failures with an error payload.
The HTTP gateway maps that status to the unchanged public HTTP API. JSON-RPC
`-32601` means the extension is not installed/loaded; the gateway reports an
actionable HTTP 503. A failed or invalid RPC never falls back to a direct UART
connection and movements are not automatically retried.

All project operations execute in MasterPi's worker with the existing nonblocking
controller lock. A timed-out SDK worker retains the lock until it finishes; later
operations, including XYZ moves, receive busy errors. The gateway sends an absolute
deadline based on the shared Pi's monotonic clock. Expired requests are rejected
before execution even if they waited behind another RPC request. Both programs
must run on the same Pi; the gateway connects only to loopback. The gateway allows
an extra half-second to receive the RPC timeout response, below the phone's
ten-second timeout.

Use one arm-control interface at a time. Vendor actions/autonomous modes can still
issue competing movement targets; the project's lock serializes its RPC operations
and does not arbitrate control with all vendor applications. Their existing Board
and servo-read lock are shared with the extension.

## Run the phone-facing HTTP server

Keep the integrated MasterPi service running, then start this separate process:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 command_server.py
```

Use `--host 127.0.0.1` for robot-local access or `--port 8001` to change the port.
The default is `0.0.0.0:8000`, with no authentication; use a trusted local network.
Use `--rpc-port 9031` if the existing MasterPi RPC listener was configured on another
port. Stop the HTTP server with Ctrl+C; MasterPi remains available. `set_home.py`
now sends the saved home pose through RPC too and accepts the same `--rpc-port` option.
After changing project modules used by the RPC extension, restart MasterPi as well
as the HTTP gateway: the existing MasterPi process keeps imported Python modules
in memory until it restarts.

Verify ownership after starting HTTP:

```sh
sudo fuser -v /dev/ttyAMA0
curl --noproxy '*' --max-time 10 http://127.0.0.1:8000/state
```

The HTTP server should not appear as an additional UART user. Verify the RPC
registration, state response, and real movement/readback on the physical robot;
offline tests do not verify the installed hardware or service configuration.

## Undo the RPC integration

Stop the project's HTTP server, restore the vendor RPC backup, then restart the
same existing MasterPi service:

```sh
cp /home/pi/MasterPi/rpc_server.py.workcell-rpc.bak /home/pi/MasterPi/rpc_server.py
```

Use your chosen backup filename if it differs, and `sudo cp` if required by file
permissions. Keep the original backup for future comparisons. Git commit/revert
changes only this repository, not the vendor files on the robot. Restore vendor
changes separately when comparing implementations. The former HTTP-in-MasterPi
implementation is preserved in commit `b23530c` and reverted by `e498f1f`.

## Debugging failed readback

Run the updated server on the robot with detailed logs captured to a file:

```sh
cd ~/masterPi-Hiwonder-Robot-Arm-Workcell
python3 -u command_server.py --log-level DEBUG 2>&1 | tee readback-debug.log
```

Stop the existing server before starting this command, so port 8000 belongs to
the process whose logs you are watching. Deploy the updated `command_server.py`
alongside the other project modules first. INFO logs are enabled by default.
The HTTP process logs RPC requests and transport failures. SDK reads, movement,
FK/IK, controller timeouts, and raw PWM/XYZ DEBUG details are logged by the MasterPi
process. Capture that service's journal/output as well; choose its RPC extension
log level by changing both `logging.INFO` values in the manual registration block
to `logging.DEBUG` and restarting MasterPi. Both sides use the same HTTP `request_id` to correlate
the gateway with the `robot-<request_id>` controller worker in MasterPi.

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

The MasterPi RPC worker lazily loads `kinematics.arm_move_ik.ArmIK` from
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
