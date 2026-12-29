# Milestone 02 · Empty hover route

The operator confirmed this sequence for [the December recording](outputs/routes/route-20261229-142840-183736.json).

| Recorded seconds | Event |
|---|---|
| 0–8 | Supported rest |
| 14.05–17.86 | One dot hover with a small adjustment |
| 19.59–22.86 | Hover over the box |
| 25.59–27.36 | Settling at rest |

The recording has no grasp or release. It doesn't establish the dot's board coordinates, box clearance or pickup height. Keep this file in place. Replay checks its content against the reviewed version.

## Current step after two elbow timeouts

Pause powered trials. In the first run the elbow moved from 3142 to 3131. In the second it started and ended at 3132, with 11 identical readings while targeting 3115. The shoulder advanced seven counts on that second run. At the same target, the elbow was stationary and the progress exception did not apply. During the earlier hand-guided departure it passed through this region (3140, 3120, 3090). The recordings do not establish the reason for the stop.

With the arm mechanically supported, disconnect motor power and inspect for a trapped cable, folded links in contact, or a prop blocking the forearm. Never force the joint. If the path is clear, leave the arm supported, close other controllers, keep hands clear and reconnect the usual supply. From PowerShell on the desktop run

```powershell
git pull --ff-only
.\replay.bat --check --port COM3
```

This reads settings without writing motor registers. Share the **Raw servo settings** table and any errors. The two joints can have different settings by design. Do not copy values between servos. A power cycle may reset volatile torque limits. The table represents present settings only. Future travel reports also include raw load and current, which were absent from the first two reports. Leave the limits and calibration unchanged.

## Preview on Windows

From the repo folder in PowerShell, run

```powershell
git pull --ff-only
.\replay.bat
```

The default preview works offline. It skips most initial idle time, keeps both parts of the dot hover and interpolates the original joint positions in steps of at most six encoder counts per 50 ms. It reports 60.2 seconds of planned motion. The shoulder still passes within 18 counts of its calibrated minimum during the return. The full route is **offline only**. No collision or load simulation is included.

## Review a stopped trial without moving the arm

Run `.\replay.bat --last-trial` in PowerShell. The command reads the newest short trial in `outputs\routes` and skips later read-only checks. It works with the original trial reports and never opens the serial port. Share the printed table or the named JSON. Leave the arm supported and avoid repeating a failed trial or raising limits while diagnosing it.

The table uses encoder counts. **Moved** compares the last measured position with the starting position. **Goal-actual** is the remaining signed position error. A tracking timeout is a 0.65 second deadline for one step. At turnaround and final rest, all five body joints must come within 12 counts and the moving flags must clear. At intermediate points the same 12-count position tolerance applies, with one elbow exception described below. A sample can arrive after the deadline even if it shows a small error. The time between the first and last readings excludes the wait before the first reading. The final torque-off check happens after these samples.

### Why the first trial stopped

In the December 29 trial the shoulder reached 855 against 859. The elbow moved from 3142 to 3131 and stayed there against a target of 3115. At the tenth outbound step it missed the intermediate tolerance by four counts. The log shows enabled torque and no servo status fault. It cannot establish the cause of the lag.

The revised controller can continue one intermediate step at a time with 13–16 counts of elbow lag if the last three changes in both feedback and commands have all been in the intended direction, spanning at least six measured counts in at most 250 ms. The next elbow goal must continue in that direction. All other joints must be within 12 counts, the commanded increment stays at six counts or less and the next goal must be within 22 counts of the latest readings. The exception does not apply to a plateau, a reversal, or either endpoint. The 24-count immediate stop, 0.65 second timeout and torque caps remain in place. The second physical trial stopped before the elbow showed the progress needed to use this exception.

## Short powered trial reference · paused pending inspection

This trial is limited to the beginning of the departure from rest. It anchors the recorded shoulder lift and elbow changes to the current rest pose, then reverses them. The maximum requested changes are +103 and −94 counts (about 9° and 8°). Pan, wrist flex and wrist roll hold their measured positions. The program sends **no writes to the gripper**.

1. Close other arm software. Confirm the base is clamped, the jaws empty and the arm in the folded resting position. Arrange stable mechanical support to catch the arm if torque drops at any point. The support must allow the small movement. Never hold the arm during a powered trial.
2. Clear people, objects and cables from the motion area. Keep the physical motor power disconnect within reach. If these conditions cannot be met, stay with the offline preview.
3. With the usual motor supply and the confirmed COM3 adapter, run the command below. For a read-only start check, substitute `--check` for `--trial`. The powered command already includes this check.

```powershell
.\replay.bat --trial --port COM3
```

4. Check the displayed limits. Only type `RUN SHORT` when ready. Blank Enter cancels. Current-position preload may briefly energize the five arm motors at their existing limits, potentially 1000/1000. The trial then requests torque off, verifies the goals and reduces any higher arm limits to 350/1000. It leaves those limits reduced. These register settings do not guarantee a particular physical force. Calibration and gains are unchanged.
5. The program explicitly requests torque on for the five body joints, checks feedback after each step and requests torque off on exit, including on failure. A fault can leave the arm short of rest. **Cut motor power immediately if motion is unexpected, the program hangs or release is unconfirmed.** Ctrl+C requests software cancellation. Serial calls can block, so software cannot guarantee shutdown.
6. Share the terminal result or the latest `outputs\routes\trial-*.json`. If a check fails, keep the report and stop. Avoid increasing limits or forcing joints into position.

The initial 24-count limit margin, tracking tolerances and timing checks are software guards for this bounded trial. They do not establish physical clearance. Offline tests use a simulated bus. The Windows launcher uses the existing Miniforge LeRobot environment.

## Record a new route by hand

Use the follower as a six-joint recorder, as in the [October pickup](docs/pickup-replay-review.md). This first pass records an empty approach to a pickup point and the fixed box. It sends no motor commands, changes no settings and has no powered replay. The motors will not hold the arm or grip an object.

### On the Windows desktop

1. Close all other arm controllers. Keep the base clamped, arm in its stable supported resting position and jaws empty. Clear the route. Use the usual servo supply and confirmed COM3 adapter. Keep the power disconnect accessible.
2. In the repo's PowerShell terminal run

   ```powershell
   git pull --ff-only
   .\teach.bat
   ```

3. The launcher uses the existing Miniforge LeRobot environment. It prints the latest saved comparison if available, then reads all six joints and checks calibration. Leave the arm still. Press Enter at the start prompt and wait for **RECORDING**. If it stops or reports torque enabled, leave the arm supported and do not guide it.
4. Pause for two seconds at rest. Support the weight of the links as you slowly guide the empty gripper above one reachable grid dot. Pause for two seconds. Lift clear of obstructions and guide it above the center of the fixed box opening, clear of the rim and flaps. Pause for two seconds. Remember the dot you chose. Leave the jaw alone.
5. Return to supported rest, wait two seconds and press Enter to finish. There is a 90-second recording limit. Keep fingers out of joints and jaws. Stop at any resistance or cable tension. Never force the arm to reach the box. If motion or torque is unexpected, cut motor power with the arm supported. Ctrl+C cancels recording only.

Use `.\teach.bat --port COM4` only if COM4 is the confirmed follower adapter. If the launcher cannot find Miniforge, activate the existing LeRobot environment and use `python teach.py`.

### What to share

Send the comparison lines and route summary, or the resulting `outputs\routes\route-*.json` with the chosen dot noted separately. Incomplete recordings are marked as such. A completed recording means the operator stopped capture and the data could be read. It does not certify a safe path or a successful grasp.

The recorder requests raw positions at 20 Hz and checks torque and servo status at each sample. Serial reads can block. The software cannot prevent another controller from energizing motors. The review flags gaps over 150 ms, little arm travel, missing start or end pauses and fewer than two intermediate pauses. It estimates pauses from a second or more of arm readings within 12 counts of a reference pose. A pause cannot identify the box or a grid dot by itself.

### Offline commands

These commands do not connect to the arm. Substitute your saved filename for the example.

```powershell
.\teach.bat --last-check
.\teach.bat --review .\outputs\routes\route-YYYYMMDD-HHMMSS-ffffff.json
```

The first command compares the last recorded sample from the previous +16 test with its expected torque, limit and goal. The final torque-off message describes cleanup. Earlier +8 tests logged torque enabled during opening. Leave the limit and calibration unchanged. Powered motion remains unverified.

<details>
<summary>Historical diagnostics only · skip these during hand-guided recording</summary>

## Original LeRobot inspection

Support the arm so it cannot sag, keep clear of the gripper and close other programs using the CH343 adapter. With the usual servo supply connected and the adapter confirmed on COM3, run `.\check_lerobot.bat` in PowerShell from this repository. To specify a different confirmed adapter, pass `--port COM4` with the actual port.

The launcher uses `%USERPROFILE%\miniforge3\envs\lerobot\python.exe` without installing packages. If your working environment is elsewhere, activate it and run `python check_lerobot.py`. The camera dashboard stays in its own environment.

The script opens the LeRobot SOFollower motor bus directly with the existing `my_so101_follower` calibration. It reads all six joints, compares their calibration and collects gripper settings. It skips robot configuration and leaves torque unchanged, including when disconnecting. Keep clear if torque is already enabled. A pass verifies communication and calibration consistency only.

Share the newest `outputs\arm\arm-*.json` in `tests/milestone2testset1/` or in chat. The report includes LeRobot and Python versions, raw readings and any errors. Review it before uploading.

## LeRobot gripper test after a passing check

This is a **powered test** for the previously verified follower with gripper ID 6. The default command remains read-only. Support the links mechanically, keep the jaws empty and clear of hands and cables, and keep the motor power disconnect within reach. Stop if there is a jam. Cut motor power immediately if the program hangs, motion is unexpected or torque off cannot be verified.

Run `.\check_lerobot.bat --test-gripper --port COM3` once. Leave the jaw in place. The tool checks all six motors, waits for `OPEN 6`, then repeats the checks. Enter a blank line to cancel.

With a zero startup goal and the expected settings, the tool requests a brief hold at the measured position and immediately requests torque off. **This hold can energize the gripper at the existing 500/1000 limit.** It verifies release and position before reducing the volatile limit. It checks the new limit and hold before requesting one opening of eight encoder counts (about 0.7 motor degrees) at 150/1000 or less. The motion may be hard to see. These settings do not guarantee actual travel or force.

The tool samples the same opening command at approximately 60 ms intervals. If the encoder shows progress, it can keep observing through 360 ms. Success requires two consecutive readings within three counts of the goal, at most one count apart, with zero velocity and the moving flag clear. It stops on no progress, reversal, overshoot or a fault. The software timeout is 420 ms, but a blocked serial call can delay shutdown.

The report includes the goal, position, current, load, velocity, voltage and temperature. The terminal prints the opening samples after cleanup. Each row contains separate register reads. The timestamp is for position. The tool attempts to verify torque off on exit, leaves any reduced limit in place and sends no closing command. Share the output even on failure. Do not repeat an unsuccessful test or increase the limit.

## Compare the two short openings with one larger command

The [October pickup review](docs/pickup-replay-review.md) explains the earlier commands and why the old tracking thresholds do not establish jaw accuracy. If the eight-count opening moved four counts and torque release was verified, the separate comparison requests one **16-count opening** (about 1.4 motor degrees). Only run it with the arm supported, the empty gripper clear of the table and fingers, and motor power easy to disconnect. Stop if the mechanism binds or anything moves unexpectedly.

Run `.\check_lerobot.bat --compare-gripper --port COM3` and confirm with `OPEN 16` only when clear. The test requires the existing limit to be 150 before and after confirmation. It never raises the limit, runs a cold-start hold at 500, or commands another joint. If blocked, leave the registers alone. The same three-count tolerance and release checks apply. Share the printed table and measured change, including a failed result. Do not repeat automatically.

## Earlier standalone diagnostics

The following `arm.bat` commands use the standalone Feetech driver. They are independent of the LeRobot check above. Skip these during the LeRobot transition.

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

For a gripper tracking error, use the same read-only `check` command and stop after sharing the new report. It prints the gripper settings and saves them under `initial.gripper.settings` using the same two register reads for ID 6. The report includes both dead zones, control gains, minimum startup force, maximum torque limit, acceleration, goal time and goal velocity. The active torque limit is in `initial.gripper.torque_limit`. These are current settings. They cannot tell us the force or current during a previous movement. A passing read does not confirm that the gripper can move.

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

## 4. Check gripper setup after an unexpected torque reading

Use this diagnostic when the usual opening test reports unexpected torque. The [reviewed probe for this follower](tests/milestone2testset1/arm-20261229-000631-683890.json) already isolated the change to the position write and verified torque off afterward. For this arm, continue with section 5.

Keep the base clamped, the links mechanically supported and the empty jaws clear of cables, fingers and objects. Close other controllers. Keep the motor power disconnect within reach outside the mechanism. **Cut motor power immediately if the arm shifts, the jaw moves unexpectedly, the program hangs or torque off cannot be confirmed.** Ctrl+C alone cannot guarantee a stop.

From the Windows repository folder run

```powershell
git pull --ff-only
.\arm.bat probe-gripper --port COM3
```

Stop if the pull fails. Leave the jaw where it is. The probe first reads all six joints. If it reports torque already on, keep clear and disconnect motor power with the arm supported. Only type `PROBE 6` when prompted and clear of the arm. Press Enter with no text to cancel.

This is a **powered diagnostic**. It writes only to ID 6 and requests no travel. A setup write may energize the servo. The tool checks all six joints again after confirmation. It will refuse to change the limit if the saved goal differs from the current position by more than two counts, including a stale zero goal. Do not reposition the jaw or override a stop to get past this check.

- `set_limit` lowers the volatile torque limit to 150/1000 if needed and immediately checks the result.
- `hold_current_position` writes the measured position as the goal and checks again. The probe never explicitly enables torque or requests an opening.
- Unexpected torque stops the sequence. After any setup write, the tool attempts to disable torque and verify it by reading back register 40. It leaves the reduced limit in place because writing the limit again could reactivate torque. Calibration and persistent settings stay unchanged.

**Stop after one run.** Share the newest `outputs\arm\arm-*.json` in `tests/milestone2testset1/` or attach it in chat, even if the probe stopped early. The report records the last attempted stage and each readback. A passing probe alone does not verify powered movement.

## 5. Small powered opening for this follower

Use `test-gripper-auto` only for a gripper whose probe showed torque off after setting the limit and on immediately after writing the current position. The original `test-gripper` expects torque to remain off until a separate enable command.

Keep the arm mechanically supported, leave the jaw empty with room to open and keep the power disconnect within reach. Close other controllers. **Cut motor power immediately if anything moves unexpectedly, the program hangs or torque off cannot be confirmed.**

In PowerShell, run `git pull --ff-only` from the repository. If it succeeds, run

```powershell
.\arm.bat test-gripper-auto --port COM3
```

1. Leave the jaw where it is until the tool confirms torque is off. At the hand-check prompt, gently open it a few degrees more. Stop if you feel resistance. Release it, move clear and enter `CHECK`.
2. Make sure fingers, cables and objects are clear. Enter `OPEN 6` only when ready for the motor to power on. Press Enter without typing to cancel.
3. Stop after one run. Share the newest `outputs\arm\arm-*.json` even if blocked. If the saved target is stale and the limit needs changing, the tool stops before any write. Leave the jaw alone and share that report.

The test rechecks all six joints. It requires torque off before the position write and a torque limit of at most 150/1000. The first position write tells ID 6 to hold the measured position. The tool verifies torque on, position and limit immediately and again after 120 ms. It sends no separate torque-on command in this mode. If both checks pass, it requests six steps of five counts each, about 2.6 motor degrees total. Actual travel and force can vary. It checks each step, requests no closing return and uses the same torque-off procedure as the probe. Never increase torque to force a pass.

## 6. Diagnose a tracking error on the goal-enabled gripper

Use this **powered** diagnostic only on the follower whose probe confirmed that a position write enables torque. It is a single small opening test. Leave cameras and other controllers closed. Clamp the base, support every link mechanically, leave the jaws empty with clearance and keep the power disconnect reachable from outside the mechanism. **Disconnect motor power immediately for unexpected motion, a hang or unconfirmed torque-off.** Do not rely on Ctrl+C alone.

Follow sections 1 and 2 to confirm the adapter and run the read-only check. If that check fails or the active limit is outside 1–150, stop and share the check JSON. The volatile limit may reset when power is removed. Never adjust it to get past this check.

With COM3 confirmed, run once in PowerShell.

```powershell
.\arm.bat trace-gripper --port COM3
```

1. Only after the torque-off prompt, gently open the free jaw a few degrees by hand as in section 3. Stop if there is resistance. Release it, move clear and type `CHECK`.
2. At the powered prompt, press Enter to cancel or type `TRACE 6` only when everyone is clear. ID 6 will energize to hold the measured position. After verifying the hold, the tool requests one opening of eight encoder counts (about 0.7 motor degrees). Actual travel can differ. There is no return command.
3. The tool attempts to release torque and verify it after any write. Keep clear until confirmed. Stop after one run and share the newest `outputs\arm\arm-*.json` even if blocked.

The report saves raw velocity, load and current registers for ID 6. Opening samples target 40, 80 and 120 ms after the command acknowledgement. Check actual elapsed times in the JSON. A fault or moving flag stops the test early. The final position must be within three counts of the target. These samples may miss brief transients and do not measure jaw force. This mode never writes limits or calibration.

## 7. Initialize this follower after a power cycle

This is a separate **powered** operation for the follower whose ID 6 probe showed torque switching on with a position write. Use it only after reviewing the read-only check in sections 1 and 2. The trace still refuses limits above 150. Never use a forced movement, calibration edit or manual register change to get past a stop.

1. Clamp the base, mechanically support the links with torque off, empty the jaws and leave clearance in both directions. Close all other controllers. Confirm the follower port. Keep everyone clear of the arm and the power disconnect reachable from outside the mechanism.
2. Check for six healthy stationary servos with torque off, a gripper goal of 0, and active and maximum limits of 500. The command also checks this gripper's calibration (1995–3436, offset 731), end margins and zero acceleration, goal time and goal velocity registers. If a check fails, stop and share the JSON. Leave the jaw alone.
3. With COM3 confirmed, run `.\arm.bat init-gripper --port COM3`. Press Enter to cancel. Only type `INIT 6` if clear and ready for possible motion. **The gripper may energize at the original limit of 500. Disconnect motor power immediately for unexpected motion, a hang or uncertain torque-off.** Ctrl+C cannot guarantee a stop.
4. Stop after one attempt and review the newest `outputs\arm\arm-*.json`, including on failure. Keep the arm supported. Do not proceed automatically to a movement test. Power removal can reset the volatile settings again.

After confirmation the tool reads all joints again and checks that ID 6 stays at the same position across two readings. It sends one addressed RAM write to registers 42–49 with that position as the goal, the unchanged zero time and velocity fields, and a limit of 150. No opening or closing is requested. A single packet cannot guarantee the order in which firmware applies the fields or the peak force. The tool immediately attempts torque-off even on a missing reply and never retries the position command. Success requires torque-off readback and two state checks including the goal, limit and position. A passing result only describes the sampled states. There are no persistent writes.

## Development

`requirements.txt` includes both camera and arm dependencies for the full test suite. The batch launchers install their own subset. Run `.\.venv\Scripts\python.exe -m pip install -r requirements.txt` and `.\.venv\Scripts\python.exe -m unittest discover -s tests -v`. The arm tests use the Feetech SDK with emulated serial responses and never open a hardware port.

</details>
