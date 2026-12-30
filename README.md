# SO-101 sorting arm

- **Milestone 02** | [Preview the empty hover route and review the short trial instructions](MILESTONE02.md). Run `.\replay.bat` for an offline preview.
- **Milestone 01** | Camera dashboard and capture instructions below.

## Milestone 01 · Sorting vision

A live, camera-only preview for the 22 × 28 inch dot board. It estimates the colour, shape, position and rotation of separated pieces. Keep the pieces upright for sorting. The dashboard flags likely sideways cylinders and triangular prisms for manual repositioning. **The camera dashboard never connects to the robot.** Leave the arm parked and supported. No servo power, LeRobot session, GPU or training data is required.

## Windows 11 quick start

1. Use 64-bit Python 3.12 (3.11 and 3.13 should also work). Close other camera apps. Connect the overhead camera and put the fixed box in place. Keep the 50 mm grid visible, including the outer rows.
2. Open the repository folder and double-click **run.bat**. It creates an isolated `.venv`, installs the two packages from PyPI and starts camera 0. It can use Python from the existing Miniforge lerobot environment to create the separate environment. First start requires internet.
3. Check the empty workspace. The rectified board should have the wall at the top, the robot on the right and the light blue outline on the box opening. Check that the green marks on the small camera image coincide with black dots. If the view is wrong, use **G** below.
4. Place the five pieces upright, separated by at least one grid interval of free space, away from the shaded regions and edges. Check the IDs and colours. Press **C** once to select green. Expect three matches among the five reference pieces. **F** cycles shape filters. Both filters apply together.
5. Press **S** to save a diagnostic ZIP under `outputs`. Save an empty board and a board with the five pieces. Review the images for private details before sharing. **Q** exits and releases the cameras.

### Camera options

From PowerShell in the repository, run one at a time.

```powershell
.\run.bat --camera 0 --wrist 1
.\run.bat --camera 1
.\run.bat --width 1280 --height 720
.\run.bat --color green --shape triangle
.\run.bat --once
.\run.bat --image "C:\captures\overhead.png" --once
```

- The default request is DirectShow MJPG 1920 × 1080. The camera may negotiate another size. Check the reported resolution. If it fails, try 1280 × 720. Camera indices can change. If a webcam or gripper appears, quit and try another index. Check Windows **Privacy & security → Camera → Let desktop apps access your camera**.
- The optional wrist stream requests 640 × 480 and is for visual inspection only. Streams are read sequentially. Start with overhead only if USB bandwidth is limited.
- If you have a headless OpenCV installation, use the isolated launcher. For a command-line capture without opening windows use `--once`. Exit codes are 0 for success, 1 for runtime failure and 2 for an invalid grid or arguments. A valid grid with zero pieces is a successful empty scan.
- For manual installation use `py -3.12 -m venv .venv`, then `.\.venv\Scripts\python.exe -m pip install -r requirements.txt` and `.\.venv\Scripts\python.exe milestone01.py`. Run the tests with `.\.venv\Scripts\python.exe -m unittest discover -s tests -v`.

## Controls and calibration

The overhead camera preview is cropped to the outlined board workspace, including the arm section on the left. This display boundary follows the supplied camera framing and scales with resolution. Outside the outline is hidden. Detection and saved raw captures still use the full frame. Pressing **G** shows the full image for corner selection so existing calibration coordinates remain valid.

| Key | Action |
| --- | --- |
| G | In the **raw camera view**, click four **outermost dot centres**, starting top left, then top right, bottom right, bottom left. Avoid paper corners. Press G to start over or Esc to cancel. |
| R | Repeat calibration with the current corner estimates. |
| C / F | Cycle through all / green / red / blue and all / cylinder / cube / triangle. |
| S | Save the current frame, including when no reliable grid is found. |
| Q / Esc | Close the preview. |

Automatic indexing uses the supplied 16:9 wall-camera framing as a starting point. Keep the mounted view upright, with the arm on the **left** of the raw image. A successful manual fit in live mode saves normalized seed corners in `outputs/camera-corners.json`. Use `--reset-grid` to ignore them for one run. In photo mode use the same raw orientation, without annotations, cropping or letterboxing. Manual photo clicks are temporary.

Calibration needs at least 75 of 180 dots, including four or more on each extreme row and column. The program fits a planar perspective transform plus a smooth residual correction and checks dot contrast during use. If alignment is lost it clears detections and retries. Repeated grid patterns can produce ambiguous fits. Always check the orientation and outer dots visually. **Fit RMS** measures grid agreement in mm. It does not measure absolute grasp accuracy.

## Reading the dashboard

- Coordinates are millimetres relative to the wall-left **dot** when facing the desk. +X points right, +Y towards you. The span is 550 × 700 mm. The origin is the bottom-right grid dot in the raw camera view. Crosses indicate estimated footprint centres. IDs are local to each frame.
- **Box** uses the marked test set 1 view. Light blue traces the opening and its centre. Brown traces the visible walls. The shaded exclusion covers both the box footprint with 25 mm padding and the projected rim. The overlay is fixed. If the box or camera moves, verify the alignment and update `sorter/geometry.py` before relying on it.
- **Box coordinates** are saved in `report.json` under `fixed_box_estimate`. The opening centre at (257.5, 494.5) pixels in the rectified view is elevated above the grid. Accounting for the 63.5 mm rim height gives an estimated board position of (263, 459) mm, rotated about 58° clockwise. The supplied 114.3 × 50.8 mm dimensions are nominal. Verify the internal clearance, actual rim height, camera pose and board-to-robot calibration before planning any release. The crosshair is a visual reference only.
- The detector segments saturated colours, then compares each region with silhouettes of the three supplied geometries. Cube side and cylinder diameter are 35 mm. The equilateral triangle has 40 mm sides. All stand 35 mm tall when upright. Side templates project both ends of a horizontal cylinder or triangular prism. Height compensation assumes a camera 876.3 mm above the board with a vertical projection near (330.2, 0) mm. This is an estimate pending measurement.
- **POSE** shows `upright`, `side` or `unknown` in the dashboard and as `pose` in each saved object record. Only upright detections can match the filters. Amber outlines on objects indicate skipped pieces. Place cylinders on a circular face and prisms on a triangular face. A cube resting on any face counts as upright. Shape and pose are estimates from one view. Similar outlines can be ambiguous.
- **DEG** is clockwise in the board view. At 0° a cube edge runs along X or a triangle points toward the wall. Rotations repeat every 90° or 120° respectively. An upright cylinder has no preferred rotation. For a sideways piece, DEG follows the 35 mm axis between its ends, repeating every 180°.
- **FIT** measures silhouette overlap from 0 to 1. The report's gap is the lead over the next best distinct shape across poses. The minimum gap is 0.025 for upright pieces and 0.03 for the more ambiguous side views. Weak or ambiguous matches appear as unknown and cannot be selected. Mint outlines and asterisks mark filter matches. Shadows, partial occlusion, touching pieces or similar-coloured objects can cause misses and false positives.
- The ZIP includes raw overhead, optional wrist, dashboard and JSON report. For a valid grid it also includes the rectified board, colour mask and annotated view. Nothing is uploaded. Board coordinates still need independent physical validation and a board-to-robot transform before use in any future motion system.

## Send captures to GitHub

After pressing **S** for the empty, five-piece and shuffled scenes, quit with **Q**. Check the ZIP images for private details, then double-click **upload_tests.bat**. Press Enter for the latest three available captures or enter specific file numbers. Check the filenames and type **UPLOAD** to commit the selected ZIPs to [tests/milestone1testset1](https://github.com/BilalBroh1/SO101Arm/tree/main/tests/milestone1testset1) on main. The ZIPs include full camera frames and will be visible in Git history to anyone with repository access.

This uses Git for Windows, your configured Git author and GitHub write access. Sign in through Git if prompted. A temporary clone isolates the upload from your own staged changes. Existing identical files are skipped. Local captures stay in `outputs`. Use `git pull --ff-only` on main to see the uploaded files locally.

Without Git, [open GitHub's upload page](https://github.com/BilalBroh1/SO101Arm/upload/main/tests/milestone1testset1), drag in the selected ZIPs from `outputs` and click **Commit changes**.
