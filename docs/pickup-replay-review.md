# What the October pickup demonstrates

The October 7 recording is usable as an offline reference. The archived replay should stay off the live arm while the board, gripper and box coordinates are being verified.

## Matching the recording to its log

The file named `calibration/saved_home_pose_reference.json` in `SO101_All_Code_And_Explanation.zip` holds 640 samples. Its parsed JSON matches the separately supplied `so101_pickup_demo_objective_success_20261007_214642.json`. The archived `source/so101_objective_success_0p075_20261007_214642/replay.py` expects a sibling `demo.json`, which the ZIP omits.

Applying the replay's default trim and conversion to the saved samples gives 382 commands at indices 200 through 581. All 77 logged shoulder goals at the replay checkpoints match the separately supplied `so101_replay_tracking_objective_success_20261007_214642.json`. The log reports shoulder feedback. It contains no measured gripper positions to quantify gripper accuracy.

## Commands and checks

| Detail | October pickup | Current LeRobot opening test |
|---|---|---|
| Interface | SOFollower bus, raw position sync writes | Same interface, only motor 6 |
| Startup | Disables torque, writes shoulder gains if needed, writes calibration, preloads actual positions, enables torque | Checks calibration, verifies current-position hold, leaves gains and calibration alone |
| Gripper torque | Replay does not set or log a specific gripper limit | Opening at 150/1000 or lower |
| Commands | 75 ms requested delay between poses, with extra time for feedback and shoulder catch-up | One opening target after the hold |
| Feedback | Every fifth replay sample and the final sample, up to 3 seconds for shoulder catch-up | Position, velocity, moving flag, load, current, voltage, temperature and status |
| Criteria | Stops above 45 counts of shoulder error or 150 counts of worst joint error | Two settled readings within 3 counts of the goal |
| Exit | Holds the pose pending input, then disconnects with torque off | Attempts immediate gripper release and checks torque readback |

The old 150-count threshold measures tracking error across the arm. The new 150/1000 setting limits torque. They have different units and purposes.

## What to reuse

Use the recording's own calibration to interpret it. For each body joint, round its recorded range midpoint plus the saved degrees times 4095/360. For the jaw, round 1995 plus the saved percentage times 1441/100. The recorded shoulder lift minimum is 809 and the active one is 804. The gripper range matches. All 382 converted poses fit the active position limits. This check cannot establish collision clearance or box alignment.

The replay's gripper goals span 2013 to 2813. Its 45 positive increments have a median of 27 counts and a maximum of 60. For example, the first opening includes 2055, 2060, 2079, 2109 and 2145. The old manual controller also uses different units. Its gripper change of 10 percentage points corresponds to about 144 counts.

The two recent eight-count commands moved the encoder by four counts each. A single sixteen-count comparison can distinguish two hypotheses. Twelve measured counts would be consistent with a fixed four-count shortfall. Eight would be consistent with half travel. Neither result alone identifies the physical cause. Keep the three-count pass criterion separate from interpreting this measurement.

For sorting, reuse raw LeRobot position commands and measured feedback. Calibrate useful jaw openings against the physical pieces before judging grasp accuracy in millimetres. The old script can expand limits and write calibration, and the old pickup path has no verified relationship to the current box. Avoid running it on the present setup.
