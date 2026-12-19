# ROBOCOMBO 11-DOF hand controller

![Assembled ROBOCOMBO robotic hand with individual servo linkages and Arduino controller](docs/assets/robotic-hand.jpg)

This project uses the movement procedure and calibration from
`~/ee451_ws/arduino_setup/CloseOpenHand/CloseOpenHand.ino`. Arduino runs the
servo control loop; Python or MATLAB sends newline-terminated commands over
USB at 9600 baud. The Desktop firmware copy adds `joint <pin> <angle>` for
single-servo control. The original file in EE451 is untouched.

## 1. Compile and upload

For a fresh Linux installation, install Arduino CLI and its AVR core and Servo
library, then set up Python if needed:

```bash
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib install Servo
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```


Connect the Arduino over USB with the external servo supply switched off.
Close Arduino IDE's Serial Monitor and MATLAB serial connections before upload.

```bash
cd ~/Desktop/RoboticHandController
./firmware.sh ports
./firmware.sh compile
./firmware.sh upload /dev/ttyACM0
```

Use the actual port reported by the first command. At build time the host detected an FTDI serial adapter at /dev/ttyUSB0; use it only if it belongs to this hand. The build targets Arduino Uno
(`arduino:avr:uno`). If you have a different board, use its FQBN when compiling and
uploading, e.g. `FQBN=arduino:avr:mega ./firmware.sh compile`.
The launcher uses your installed Arduino CLI or the EE451 Robocombo CLI.

## 2. Python terminal

```bash
./hand --list
./hand --port /dev/ttyACM0
```

The connection stays open so subsequent commands preserve the Arduino's
commanded joint state. Connecting can reset the Uno. With the hand clear and
the external regulated servo supply ready, send:

```text
status
homeall
```

Wait for `Movement complete.` after every movement. Homing moves one servo at
a time, usually taking about nine seconds. Initial physical angles are unknown
to the controller; the first command uses the calibrated home reference.

Try an individual finger, then an individual joint:

```text
r
f
joint 5 57
status
homeall
```

Use your actual calibration limits. Each finger command moves its two motors by
up to three degrees and each initialized motor changes one degree every 30 ms.

### Commands

| Command | Action |
|---|---|
| homeall | Calibrated home, sequentially |
| closed / opened | Full closing/opening, sequentially |
| close3 / open3 | All calibrated servos by up to 3 degrees |
| closedTogether / openedTogether | Full closing/opening, simultaneously |
| close3Together / open3Together | 3-degree movement, simultaneously |
| grasp | Move to the predefined GRASP pose, simultaneously |
| q / a | Close/open pinky (D11, D12) |
| w / s | Close/open ring (D9, D10) |
| e / d | Close/open middle (D7, D8) |
| r / f | Close/open index (D5, D6) |
| t / g | Close/open thumb (D2, D3) |
| joint 5 57 | Command one servo to an absolute angle within its allowed range |
| d4 60 | Direct D4 calibration command; 0–180 software range |
| y / h | D4 -1 degree / +1 degree |
| d4 | Print last D4 command |
| status | Print home, last commanded angles and targets |
| save / show | Save the current grasp in Arduino EEPROM / display saved values |
| stop / x | Detach signals and invalidate homing |
| help / exit | Terminal help / send stop and close serial connection |

### Calibrated command angles (degrees)

| Pin | Joint group | Home | Minimum | Maximum |
|---|---|---:|---:|---:|
| D2 | Thumb | 40 | 10 | 60 |
| D3 | Thumb | 60 | 30 | 80 |
| D4 | Thumb rotation | 60* | 0* | 180* |
| D5 | Index | 60 | 30 | 80 |
| D6 | Index | 35 | 5 | 55 |
| D7 | Middle | 20 | 0 | 50 |
| D8 | Middle | 35 | 5 | 55 |
| D9 | Ring | 30 | 0 | 50 |
| D10 | Ring | 30 | 0 | 50 |
| D11 | Pinky | 40 | 10 | 60 |
| D12 | Pinky | 50 | 20 | 70 |

*D4 remains uncalibrated and is skipped during every group movement. Its
0–180 range is a software range only; mechanical travel is unverified.
Only use dedicated D4 commands with a physically verified angle. D7's original
negative closed value is clamped at 0.

The copied firmware detaches servo signals after movement, so the hand may not
actively hold a grasp. Simultaneous commands use the original firmware's
enabled setting; verify the supply can drive these loads before using them.
`stop` detaches signals; switch off the external supply for electrical
isolation. Status contains commanded positions, since no feedback sensor is
read by this sketch.

For a Python environment independent of the existing EE451 environment:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

## 3. MATLAB option

Close the Python terminal (`exit`) before MATLAB opens the same port.
Arduino continues running the uploaded firmware. MATLAB can control it directly
using the included serial helpers; no firmware or MATLAB hardware package needs
to be uploaded into MATLAB.

```matlab
cd(fullfile(getenv("HOME"),"Desktop","RoboticHandController","matlab"))
serialportlist("available")
s = connect_hand("/dev/ttyACM0");
send_hand(s,"status")
send_hand(s,"homeall")
% Wait for Movement complete.
send_hand(s,"r")
% Wait for Movement complete.
send_hand(s,"joint 5 57")
% Wait for Movement complete.
disconnect_hand(s)
clear s
```

Use one serial client at a time. Python is the primary terminal interface.

## Named grasp library (Python terminal)

This workflow uses the existing firmware and takes no additional upload.
The hand's existing `save` command captures the exact last-commanded angles and
writes the current snapshot to Arduino EEPROM. Python parses that snapshot and
stores a separate named JSON file on the computer. Every stored grasp remains
available across terminal restarts and Arduino power cycles.

### Define a new grasp

Start `./hand --port /dev/ttyUSB0` (use your actual port).

```text
homeall
```

Wait for completion. Position an object and adjust the fingers using the close
and open keys or individual joint commands. After the hand reaches the desired
shape, send:

```text
save cup
```

Wait for `Saved grasp 'cup'`. Use a new name for each variation, e.g.
`save cup_large`. Name characters may include letters, digits, underscores and
hyphens. Existing names are protected from accidental overwrites.

### Reuse a grasp

```text
grasps
show cup
homeall
```

Wait for homing if needed, then:

```text
apply cup
```

The terminal sends the saved angles through the existing individual-servo
controller in pin order, waits for each movement to complete, and prints
`Grasp 'cup' applied.` Stop at any time with `stop` or `x`. The original
`grasp` command still runs the predefined firmware pose.

D4 is skipped in automatic replay because its calibration flag is disabled.
When D4 had a known commanded position during capture, that angle is saved
and displayed. If its mechanical travel has been verified, `apply cup --d4`
explicitly includes it as the last movement. An unknown D4 angle is skipped.

The computer stores named poses under `grasps/`, one JSON file per name.
The original `save` and `show` without names retain their EEPROM behavior.
Use `./hand --grasps` to list all names without connecting to the board.
