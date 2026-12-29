# Milestone 02 · SO-101 follower checks

This is a separate terminal tool for the six STS3215 servos on this Windows 11 setup. **Start with the read-only check.** The camera dashboard and its S key still have no motor access. You do not need to run LeRobot, the dashboard or either camera during these checks.

## 1. Identify the adapter

Keep the base clamped and secure the links on a stable support so the arm cannot fall with torque off. Leave the gripper empty and clear of the support. Close any programs using the serial adapter. Connect USB. In the VS Code PowerShell terminal in the repo run

```powershell
git pull --ff-only
.\arm.bat ports
```

This installs the Feetech SDK and pyserial into the local virtual environment, then lists ports without opening them. Identify the follower's USB-Enhanced-SERIAL CH343 adapter. It previously appeared as COM3. If unsure, compare the list with the USB adapter unplugged and reconnected while the supported robot is powered down. Never probe an unrelated serial device.

## 2. Read the six servos

With the arm supported, hands clear and the normal servo power disconnect accessible, connect the correct motor supply for this arm. USB alone may power only the adapter. Substitute the confirmed port for COM3.

```powershell
.\arm.bat check --port COM3
```

The default command checks IDs 1–6 at 1 Mbps. It reads the servo registers without writing positions, torque state, offsets or limits. A successful check requires six stationary, torque-off STS3215s in position mode. It compares the live IDs, homing offsets and position limits with the active LeRobot calibration file. The conservative test windows (4.8–6.0 V and 5–49 °C) are for this particular 5 V setup. They are not the manufacturer's full operating limits.

The default calibration path is

```text
%USERPROFILE%\.cache\huggingface\lerobot\calibration\robots\so_follower\my_so101_follower.json
```

If your active file lives elsewhere, pass its path with `--calibration "C:\path\my_so101_follower.json"`. Missing or inconsistent calibration blocks the powered test. Keep the originals intact. The older backups disagree on some joints. Do not overwrite live calibration just to make the check pass.

**Stop here for the first review.** Open the newest `outputs\arm\arm-*.json` even if the check failed. Review it and either attach it to the chat or [upload the JSON to tests/milestone2testset1](https://github.com/BilalBroh1/SO101Arm/upload/main/tests/milestone2testset1) and commit the change to main. Reports include the calibration numbers, port and any errors. The camera ZIP uploader is separate. No automatic uploads occur.

- Access denied or no replies can indicate a busy port, wrong adapter, missing motor power or wiring trouble. Power down before checking wiring.
- If torque is already enabled, the check leaves it alone. Secure the arm before shutting down the existing controller. Never push against powered joints.
- Matching registers establish consistency with the file. They do not verify physical alignment, joint zeroes, workspace reach or the board-to-robot transform. No automatic homing or recalibration occurs.

## 3. Verify the direction by hand

After reviewing a passing check, run `.\arm.bat verify-gripper --port COM3`. This mode also sends only reads. Wait for the prompt confirming torque is off. Gently open the free jaw a few degrees by hand, release it, move clear and type `CHECK`. Stop if there is resistance. The expected change is +20 to +250 counts on ID 6 and at most 8 counts on every other joint. This checks the physical mapping and direction before a motor command.

## 4. Optional powered gripper test

Only proceed after the previous checks pass. Keep the arm mechanically supported, with the jaw free to open, empty and away from hands, cables and objects. Ensure you can cut motor power immediately without reaching into the mechanism. If the arm shifts, motion is unexpected or the program stops responding, **disconnect motor power immediately**. Ctrl+C requests software cleanup and cannot guarantee a stop after a communication failure.

Run `.\arm.bat test-gripper --port COM3` in an interactive terminal. It repeats the read-only and hand-guided checks. When prompted, type `OPEN 6` only after the area is clear. Press Enter without typing to cancel. The software rechecks all six joints and blocks movement on drift or insufficient end-stop clearance.

The powered sequence only addresses ID 6. It caps the volatile torque command at 150/1000 or the existing lower value, preloads the current position, checks readback and enables gripper torque. It requests six increments of five counts, about 2.6 motor degrees total. This is not a guaranteed force or physical travel limit. Each step checks position, operating state and tracking. The tool attempts to turn gripper torque off on success, error or interruption, then restores the previous volatile torque limit only after verifying torque off. It never commands a closing return or powers the other five joints. If torque off cannot be confirmed, keep clear and cut motor power. Do not retry a jam or increase torque to force a pass.

## Development

`requirements.txt` includes both camera and arm dependencies for the full test suite. The batch launchers install their own subset. Run `.\.venv\Scripts\python.exe -m pip install -r requirements.txt` and `.\.venv\Scripts\python.exe -m unittest discover -s tests -v`. The arm tests use the Feetech SDK with emulated serial responses and never open a hardware port.
