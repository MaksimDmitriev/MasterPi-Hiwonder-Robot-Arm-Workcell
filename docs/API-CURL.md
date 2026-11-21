# Test the MasterPi API with curl on macOS

This guide covers the routes in `command_server.py`, their response codes, and reproducible failures. Start with the local fake controller below: it uses the real HTTP handlers without loading the robot SDK or connecting to hardware. Its PWM values are virtual and its XYZ response is a fixed fixture, not a kinematics simulation.

## 1. Start a local test server on your Mac

In Terminal 1, enter this repository:

```sh
cd '/Users/maksimandpreeti/Desktop/Maksim/Robotics-Projects/Project-1-Robot-Arm-Workcell/MasterPi-Hiwonder-Robot-Arm-Workcell'
python3 --version
```

Python 3 and macOS's built-in curl are sufficient; no pip packages are required. Save this temporary launcher outside the repository:

```sh
cat > /tmp/masterpi-curl-server.py <<'PY'
import argparse
import os
import sys
import time
from http.server import HTTPServer

sys.path.insert(0, os.getcwd())
from command_server import JOINTS, make_handler
from robot_kinematics import UnreachableCoordinateError

parser = argparse.ArgumentParser()
parser.add_argument('--mode', default='normal', choices=[
    'normal', 'read-unavailable', 'read-invalid', 'ik-unavailable',
    'fk-failure', 'write-failure', 'ik-failure', 'unreachable',
    'read-timeout', 'write-timeout',
])
args = parser.parse_args()

class FakeBoard:
    def __init__(self):
        self.positions = {servo: 1500 for servo in JOINTS.values()}

    def pwm_servo_read_position(self, servo):
        if args.mode == 'read-unavailable':
            raise OSError('Simulated unavailable controller')
        if args.mode == 'read-invalid':
            return None
        if args.mode == 'read-timeout':
            time.sleep(30)
        return self.positions[servo]

    def pwm_servo_set_position(self, duration, positions):
        if args.mode == 'write-failure':
            raise RuntimeError('Simulated SDK write failure')
        if args.mode == 'write-timeout':
            time.sleep(30)
        self.positions.update(positions)

class FakeKinematics:
    def read_position(self, pulses):
        if args.mode == 'fk-failure':
            raise ValueError('Simulated invalid kinematics')
        return {'x': 0.0, 'y': 6.0, 'z': 18.0}

    def move_to(self, coordinate, move_time_ms):
        if args.mode == 'unreachable':
            raise UnreachableCoordinateError('Simulated unreachable target')
        if args.mode == 'ik-failure':
            raise RuntimeError('Simulated IK execution failure')
        time.sleep(move_time_ms / 1000)

def load_kinematics(board):
    if args.mode == 'ik-unavailable':
        raise ImportError('Simulated missing SDK')
    return FakeKinematics()

with HTTPServer(('127.0.0.1', 8001), make_handler(
    FakeBoard(), kinematics_factory=load_kinematics,
)) as server:
    print('Fake controller: http://127.0.0.1:8001; mode=' + args.mode, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
PY
python3 /tmp/masterpi-curl-server.py --mode normal
```

Keep Terminal 1 running. In Terminal 2:

```sh
BASE_URL='http://127.0.0.1:8001'
```

Run requests in Terminal 2. To change fault modes, press Ctrl+C in Terminal 1 and run the indicated launcher command from the repository directory. Restarting resets virtual PWM values to 1500 (0°). Fault modes affect only this temporary fake server.

`-i` shows the HTTP status and headers; `-sS` hides progress while retaining connection errors. `--max-time 10` bounds the entire request. Data flags select POST automatically. Do not add `--fail` while learning: the examples display error bodies. A successful movement returns `204` with no JSON body, usually after three seconds.

## 2. Routes and status codes

| Request | Success | Failures implemented for that route |
| --- | --- | --- |
| `GET /state` | `200`, angles and XYZ | `503` for controller/kinematics failure or timeout; unexpected exceptions can yield `500` |
| `POST /joints/{joint}/step` | `204`, empty | `400`, `404` (unknown joint), `408`, `409`, `500`, `503` |
| `POST /joints/angles` | `204`, empty | `400`, `408`, `409`, `500`, `503` |
| `POST /end-effector/position` | `204`, empty | `400`, `408`, `409`, `422`, `500`, `503` |
| `POST /auto` | `202`, starts one cycle and returns its run ID | `409`, `503` |
| `GET /auto` | `200`, latest run status and milestone | A failed run includes an `error` field |
| `POST /auto/stop` | `200`, returns the current run status and requests a stop if running | `400`, `408`, `409` |
| Unknown GET/POST path | — | `404` |
| Unimplemented method such as PUT | — | `501` from Python's base handler, with an HTML error body |

Normal API errors have the shape `{"error":"description"}`. There is no authentication, so no implemented `401`/`403` scenario. Oversized request bodies return `400`, not `413`; invalid values use `400`, not `422`. Here `422` specifically means that an XYZ target has no inverse-kinematics solution. Unsupported HTTP methods return `501`, not `405`. No route creates a resource with `201`.

## 3. Successful requests (normal mode)

### Read state → 200

```sh
curl -sS -i --max-time 10 "$BASE_URL/state"
```

The fresh fake controller returns all five joints at 0° and XYZ `{"x":0.0,"y":6.0,"z":18.0}`. The real robot reads controller PWM and calculates XYZ from the same sample; this request never moves it.

### Increment and decrement a joint → 204

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  --data-binary '{"direction":"increase"}'

curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  --data-binary '{"direction":"decrease"}'
```

Each step changes PWM by 50 (4.5°), clamped to 500–2500. Allowed joints are J1, J3, J4, J5, J6; J2 does not exist. Use `/state` after each request to see virtual joint changes.

### Set one, several, or all absolute angles → 204

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":12.5}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J1":12.5,"J3":-12.5}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' \
  --data-binary '{"J1":0,"J3":0,"J4":0,"J5":0,"J6":0}'
```

Angles are finite JSON numbers from −90 to +90 inclusive. An unchanged batch also returns `204`, without moving or waiting. PWM rounding can make readback differ slightly from a requested angle.

### Set XYZ in centimetres → 204

```sh
curl -sS -i --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' \
  --data-binary '{"x":-5.5,"y":0,"z":18.25}'
```

All three coordinates are required. The fake server accepts this in normal mode; physical reachability depends on the robot's installed IK SDK. Its fixed fake XYZ response does not change after this command.

## 4. Validation failures → 400

These reject the request before controller access. Use normal mode.

### Invalid step direction or extra step fields

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"up"}'

curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' \
  --data-binary '{"direction":"increase","step":100}'
```

Expect `{"error":"Expected {\"direction\":\"increase\"} or {\"direction\":\"decrease\"}"}`. Missing direction, uppercase `"Increase"`, `{}`, `null`, and `[]` also fail.

### Empty angle batch, unknown joint, out-of-range angle, or wrong value type

Run these individually:

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J2":0}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":90.01}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":"12.5"}'
```

Empty/unknown-key batches return `Expected a nonempty map of J1, J3, J4, J5, J6 to angles`. Invalid values return `J6 angle must be a finite number from -90 to 90`. Values below −90, booleans, nulls, arrays, and non-finite numbers also fail. A valid joint alongside an invalid joint rejects the whole batch without movement.

### Missing XYZ field, extra field, or invalid coordinate type

```sh
curl -sS -i --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":0,"y":0}'

curl -sS -i --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":0,"y":0,"z":18,"pitch":0}'

curl -sS -i --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":"0","y":0,"z":18}'
```

The first two return `Expected {"x": number, "y": number, "z": number}`. The third returns `x must be a finite number`. Booleans, nulls, and non-finite coordinates also fail.

### Malformed JSON, empty body, or body larger than 4096 bytes

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":'

curl -sS -i --max-time 10 -X POST "$BASE_URL/joints/angles"

python3 -c 'import sys; sys.stdout.write("x" * 4097)' |
  curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
    -H 'Content-Type: application/json' --data-binary @-
```

The oversized request returns `{"error":"Request body must be between 1 and 4096 bytes"}`. Exactly 4096 bytes passes the size check but must still be valid JSON with valid fields. Routes that take a JSON body require a positive Content-Length and reject any Transfer-Encoding header. `POST /auto` needs no body. Content-Type itself is not validated: changing it alone does not reproduce a failure in this API.

## 5. Unknown routes and joints → 404; unsupported methods → 501

```sh
curl -sS -i --max-time 10 "$BASE_URL/does-not-exist"

curl -sS -i --max-time 10 "$BASE_URL/joints/J2/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"increase"}'

curl -sS -i --max-time 10 "$BASE_URL/joints/J6/angle" \
  -H 'Content-Type: application/json' --data-binary '{"angle_degrees":0}'

curl -sS -i --max-time 10 "$BASE_URL/end-effector/position"

curl -sS -i --max-time 10 -X PUT "$BASE_URL/state"
```

The first four return `404`; the old single-joint angle endpoint and separate XYZ GET endpoint have been removed. The last request returns `501` with an HTML error body. DELETE, PATCH, HEAD, and OPTIONS are also unimplemented and return `501`. Paths are exact: `/state/` and `/state?test=1` return `404`.

### Run one Auto cycle

Use the local fake controller in normal mode.

```sh
curl -sS -i --max-time 10 -X POST "$BASE_URL/auto"
curl -sS -i --max-time 10 "$BASE_URL/auto"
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
[Auto API documentation](../README.md#auto-mode).

## 6. Step outward at a joint limit → 409

Run this sequence against the **local fake controller** in normal mode:

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":90}'

curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"increase"}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":-90}'

curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"decrease"}'
```

The angle requests return `204`; each following outward step returns `409` with `{"error":"Joint angle limit reached"}` and sends no movement. An inward step succeeds. Restore virtual J6 with `{"J6":0}` or restart the fake server. A step from near a limit that reaches the limit still returns `204`; only an outward step already at the boundary returns `409`.

## 7. Unreachable XYZ target → 422

Restart Terminal 1 in this mode:

```sh
python3 /tmp/masterpi-curl-server.py --mode unreachable
```

Then in Terminal 2:

```sh
curl -sS -i --max-time 10 "$BASE_URL/end-effector/position" \
  -H 'Content-Type: application/json' --data-binary '{"x":1000,"y":0,"z":0}'
```

Expect `{"error":"End effector coordinate is unreachable"}`. This mode deterministically rejects any valid XYZ body. On hardware the SDK decides reachability; large finite coordinates commonly have no solution, but use the fake mode for a repeatable error test.

## 8. Controller and kinematics unavailable → 503

Restart Terminal 1 with one mode at a time, then GET `/state` in Terminal 2:

| Terminal 1 mode | Expected error from GET /state |
| --- | --- |
| `--mode read-unavailable` | `Could not read controller position for J1` |
| `--mode read-invalid` | `No valid controller position for J1` |
| `--mode ik-unavailable` | `Could not load MasterPi inverse kinematics` |
| `--mode fk-failure` | `Could not calculate end effector position from controller PWM` |

For example:

```sh
python3 /tmp/masterpi-curl-server.py --mode read-unavailable
```

```sh
curl -sS -i --max-time 10 "$BASE_URL/state"

curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"increase"}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":12.5}'
```

All three requests return `503` in read-unavailable mode; movement requests cannot dispatch after a failed read. A missing IK SDK affects `/state` and XYZ commands, while direct joint commands do not require IK. Failed state reads return an error without partial or cached state.

### Controller deadline and busy controller → 503

Restart Terminal 1:

```sh
python3 /tmp/masterpi-curl-server.py --mode read-timeout
```

Run these consecutively in Terminal 2:

```sh
curl -sS -i --max-time 10 "$BASE_URL/state"
curl -sS -i --max-time 10 "$BASE_URL/state"
```

The first returns `503` after about five seconds with `Controller request timed out`. The fake SDK read remains blocked for 30 seconds, so the immediate second request returns `503` with `Controller is busy with a previous request`. A delayed read cannot subsequently dispatch a step or angle batch.

To reproduce a timeout after a write has started, restart with `--mode write-timeout` and issue a valid step request. It returns `503` with `Controller request timed out; movement may have been sent. Read state before retrying`. Restart the fake server after timeout experiments.

## 9. Unexpected movement failure → 500

Restart Terminal 1:

```sh
python3 /tmp/masterpi-curl-server.py --mode write-failure
```

In Terminal 2:

```sh
curl -sS -i --max-time 10 "$BASE_URL/joints/J6/step" \
  -H 'Content-Type: application/json' --data-binary '{"direction":"increase"}'

curl -sS -i --max-time 10 "$BASE_URL/joints/angles" \
  -H 'Content-Type: application/json' --data-binary '{"J6":12.5}'
```

Both return `500` with `{"error":"Robot request failed; movement may have been sent. Read state before retrying"}`. Terminal 1 prints the simulated exception. To test the same response on the XYZ route, restart with `--mode ik-failure` and send the valid XYZ request from section 3.

Controller-read exceptions and forward-kinematics exceptions are deliberately translated to `503`, so they do not reproduce `500` on `/state`.

## 10. Request body reception timeout → 408

Restart the fake server in normal mode. The HTTP handler times out after five seconds waiting for body bytes. Send a declared two-byte body with a seven-second gap:

```sh
{ printf '{'; sleep 7; printf '}'; } |
  curl -sS -i --max-time 15 -X POST --upload-file - \
    -H 'Content-Type: application/json' \
    -H 'Content-Length: 2' \
    -H 'Transfer-Encoding:' \
    -H 'Expect:' \
    "$BASE_URL/joints/angles"
```

Expect `408` with `{"error":"Could not read request body in time"}`. The upload form streams stdin; `--data-binary @-` would buffer the input first and would not reproduce this delay. Transfer-Encoding is suppressed because the API rejects it with `400`. Keep curl's overall timeout above the server's five-second body timeout. This is different from the controller deadline (`503`).

## 11. Server stopped → no HTTP response

Stop the fake server with Ctrl+C in Terminal 1, then run in Terminal 2:

```sh
curl -sS -i --connect-timeout 3 --max-time 5 \
  -w '\nHTTP status: %{http_code}\n' "$BASE_URL/state"
echo "curl exit code: $?"
```

With nothing listening on port 8001, expect curl exit code `7` and HTTP status `000`. `000` means curl received no HTTP response; it is not a server status code. Network/client timeouts can instead produce exit code `28`. A stopped server cannot return `503`.

Without `--fail`, an HTTP error such as `400` normally still gives curl exit code `0`: HTTP communication succeeded. Inspect the HTTP status separately.

## 12. Use the physical robot

Start `python3 command_server.py` on the robot as described in the README, then set Terminal 2 to the robot's reachable address:

```sh
BASE_URL='http://192.168.149.1:8000'
curl -sS -i --max-time 10 "$BASE_URL/state"
```

POST movement examples now move the physical arm. Use the local fake server for limit/fault experiments. Do not deliberately disconnect hardware during motion to generate errors. After a real `500`, controller timeout, or client timeout, read state before deciding whether to retry: an SDK write already sent cannot be cancelled, and retrying a relative step could add another movement.

There is no `/api` prefix, crash-report endpoint, or command-results endpoint in this robot API. Successful movements return `204`, not a JSON acknowledgment; GET `/state` provides fresh readback.

## Verification

The hardware-free suite (`python3 -B -m unittest discover -s tests -v`) covers
the Auto movement order, stopping between steps, and reporting a failed step.
These checks do not verify the physical robot, firmware, or installed SDK.
