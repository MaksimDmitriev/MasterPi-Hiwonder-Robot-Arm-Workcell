# Robot command server

Copy `command_server.py` and `set_home.py` into the same directory on the robot.
The server uses the robot's installed SDK at
`/home/pi/MasterPi/masterpi_sdk/common_sdk` and needs no additional Python packages.

Sync this project from your computer to the robot by running this command from
the project directory:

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

`--delete` removes files from the destination that no longer exist locally,
except files matched by the exclusions.

Run on the robot:

```sh
python3 command_server.py
```

From a computer on the same network, replace `ROBOT_IP` with the robot's IP:

```sh
curl --max-time 10 -X POST http://ROBOT_IP:8000/command \
  -H 'Content-Type: application/json' \
  -d '{"command":"set_base"}'
```

This sets only the base (assumed to be servo **6**) to PWM pulse **1000**, with
a movement duration of **1.5 seconds**. Verify that servo 6 is your base before
sending the command. Change `BASE_SERVO_ID` in `command_server.py` if needed.
Starting the server does not send any servo positions. Running `set_home.py`
directly still moves the arm to its original home positions.

The server responds after sending the SDK command and waiting for the movement
duration; it does not verify the physical position. Commands execute one at a
time. Invalid commands receive HTTP 400 without moving the arm. Stop with Ctrl+C.

The default listener is `0.0.0.0:8000`, with no authentication. Use it only on a
trusted local network. Use `--host 127.0.0.1` for access from the robot alone,
or `--port 8001` to change the port.

Run the hardware-free tests:

```sh
python3 -m unittest discover -s tests -v
```
