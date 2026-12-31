# K26 Assignment 1 - Lane-Following Two-Wheel Robot

![Demo of the finished robot following the lane, with the live camera feed](recording/demo.gif)

*Left: the PyBullet simulator, the robot drives down the lane and stops on the green finish stripe.
Right: the "Robot camera feed" window showing each stage of your vision pipeline (camera, gray + blur, edges after ROI, line segments).*
Full-quality video: [`recording/demo.mp4`](recording/demo.mp4)

A differential-drive robot starts a little off-centre and off-heading in a straight lane (two white lines, 0.5 m apart).
Its only senses are a forward-looking **camera**, **wheel encoders** and **wheel-speed sensors**. Your code must
**see the lane, steer with PID, turn wheel-speed commands into motor torques with PID, keep track of where it is with odometry,
and stop on the green finish stripe 6 m ahead**, without leaving the lane.

| | |
|---|---|
| **You edit** | only `student.py` (everything else is provided) |
| **Topics** | kinematics, odometry, transforms, PID, grayscale / blur / Canny / Hough, lane following |
| **Works on** | Linux, macOS, Windows |

## Contents
1. [Install](#1-install) &nbsp;|&nbsp; 2. [Run it](#2-run-it) &nbsp;|&nbsp; 3. [What you write](#3-what-you-write) &nbsp;|&nbsp; 4. [How it fits together](#4-how-it-fits-together) &nbsp;|&nbsp; 5. [Submitting](#5-submitting-graded-run) &nbsp;|&nbsp; 6. [Rules and hints](#6-rules-and-hints) &nbsp;|&nbsp; 7. [Troubleshooting](#7-troubleshooting)

## 1. Install

You need **Python 3.9 to 3.12** (3.10 or 3.11 is the safest choice) and about 500 MB of disk space.
Get the files first: `git clone <this repo's URL>`, or press **Code > Download ZIP** and extract it. Then open a
terminal **inside the extracted folder** and follow the section for your system.

<details open>
<summary><b>Linux (Ubuntu / Debian)</b></summary>

```bash
sudo apt update
sudo apt install -y python3 python3-venv python3-pip python3-dev build-essential libgl1
python3 -m venv venv
source venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```
`build-essential` and `python3-dev` are needed because PyBullet is compiled on Linux (the install takes a few minutes).
On Fedora use `sudo dnf install python3 python3-devel gcc-c++ mesa-libGL` instead of the `apt` lines.
</details>

<details>
<summary><b>macOS</b></summary>

```bash
xcode-select --install            # compiler tools; PyBullet is compiled on a Mac (a few minutes)
brew install python@3.11          # or install Python 3.11 from python.org
python3.11 -m venv venv
source venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```
</details>

<details>
<summary><b>Windows (PowerShell)</b></summary>

1. Install **Python 3.11** from [python.org](https://www.python.org/downloads/windows/) and tick **"Add python.exe to PATH"**.
2. Open **PowerShell** in the project folder and run:

```powershell
py -3.11 -m venv venv
venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```
* If PowerShell says *"running scripts is disabled"*, run `Set-ExecutionPolicy -Scope Process Bypass` and activate again.
  In the old Command Prompt use `venv\Scripts\activate.bat` instead.
* If `pip` stops with *"Microsoft Visual C++ 14.0 or greater is required"*, install
  [Build Tools for Visual Studio](https://visualstudio.microsoft.com/visual-cpp-build-tools/) (tick **Desktop development with C++**)
  and run the `pip install` again, or use the conda route below.
</details>

<details>
<summary><b>Any system with Anaconda / Miniconda (easiest if pip fails)</b></summary>

```bash
conda create -n k26 python=3.11 -y
conda activate k26
conda install -c conda-forge pybullet numpy opencv cryptography -y
```
</details>

**Check that it worked** (the prompt should start with `(venv)` or `(k26)`):
```bash
python -c "import pybullet, cv2, numpy, cryptography; print('all libraries OK')"
python self_test.py
```
The second command should list every check as `TODO`. That is correct, you have not written anything yet.

> **From now on use `python`** (not `python3`) in the activated environment, on every system.
> Open a new terminal later? Activate again first: `source venv/bin/activate` (Linux/macOS) or `venv\Scripts\Activate.ps1` (Windows).

> Developed and tested on Ubuntu 22.04 with Python 3.10. The Windows and macOS steps are the standard ones for these libraries.
> If something fails that is not in the [Troubleshooting](#7-troubleshooting) table, tell your instructor which system and Python version you use.

## 2. Run it

```bash
python run_mission.py              # opens the simulator window
python run_mission.py --seed 5     # a different start position
python run_mission.py --headless   # no window (faster, for testing)
```

Besides the simulator, a second window **"Robot camera feed"** opens with four live panels, which is the best tool for Part 5:

| Panel | Shows |
|-------|-------|
| 1. camera | what the robot sees |
| 2. gray + blur | the output of your `to_grayscale` and `gaussian_blur` |
| 3. edges after ROI | the output of your `detect_edges` and `region_of_interest` |
| 4. line segments | your `detect_line_segments` result in green |

A panel that says *waiting for: `<function>`* means that stage is not written yet. Tune the Canny thresholds, the ROI and the Hough
parameters while watching it. Hide it with `--no-feed`. Debug images are also saved to `output/segments.png` and `output/edges.png`.

The robot does **as much as your finished functions allow**. Anything still `NotImplementedError` is skipped and listed in
orange text in the window and in the console, so you can write one function, run it, and watch what changed.
The window stays open until you close it.

**Double-clicking** `run_mission.py` also works, but it uses your *system* Python, not the virtual environment. It only works if
you installed the libraries system-wide (`pip install -r requirements.txt` with no environment). The reliable way is the terminal.
On Windows double-click works in that case, on macOS use right-click > *Open With* > *Python Launcher*, on Linux right-click > *Run as a Program*.

## 3. What you write

All 7 parts live in **`student.py`**. Each function has a docstring that says exactly what it must do.

| # | Topic | Functions | Pts |
|---|-------|-----------|-----|
| 1 | Differential-drive kinematics | `wheel_speeds_from_twist`, `twist_from_wheel_speeds` | 10 |
| 2 | Wheel odometry | `update_odometry` | 15 |
| 3 | Transforms and camera geometry | `pose_to_transform`, `transform_point`, `pixel_to_ground` | 15 |
| 4 | PID (used twice) | `PID`, then tune `WHEEL_GAINS` and `STEER_GAINS` | 10 |
| 5 | Computer vision | `to_grayscale`, `gaussian_blur`, `detect_edges`, `region_of_interest`, `detect_line_segments` | 20 |
| 6 | Lane geometry and logic | `lane_center_from_segments`, `steering_error`, `plan_speed` | 15 |
| 7 | Full mission | everything together, with good gains | 15 |

Check one part at a time: `python self_test.py --part 3`

**What counts as a pass in Part 7** (on 4 start positions): the robot stops within 15 cm of the green stripe, never leaves the lane,
finishes in **18 s or less**, and is within **2 cm of the lane centre** after the first 4 s. The starter gains are too weak to do
that, so tuning is part of the job.

## 4. How it fits together

```mermaid
flowchart TD
    subgraph V["Vision and steering (15 times per second)"]
        A[camera image] --> B[to_grayscale]
        B --> C[gaussian_blur]
        C --> D[detect_edges]
        D --> E[region_of_interest]
        E --> F[detect_line_segments]
        F --> G["pixel_to_ground<br/>(pixels to metres on the floor)"]
        G --> H[lane_center_from_segments]
        H --> I[steering_error]
        I --> J["steering PID"]
    end
    subgraph O["Odometry and speed (60 times per second)"]
        K[wheel encoders] --> L[update_odometry]
        L --> M[plan_speed]
    end
    J -- "turn rate w" --> N[wheel_speeds_from_twist]
    M -- "speed v" --> N
    N -- "target wheel speeds" --> P["wheel PID (one per wheel)"]
    P -- "motor torques" --> R((robot))
```

**In words:** the camera finds the lane lines, they are converted to floor coordinates, and the angle to the lane centre feeds the
steering PID, which outputs a turn rate. Odometry tells how far along the lane the robot is, so `plan_speed` slows it to a stop at
the finish. Speed and turn rate become two wheel speeds, and one PID per wheel turns the speed error into motor torque.

**Frames and conventions**
* Units: metres, radians, seconds. Images are RGB `uint8`, pixel `(u, v)` = (column, row).
* Robot (base) frame: x forward, y **left**, z up, origin on the floor under the wheel axle. A positive turn rate turns left.
* Camera frame (OpenCV style): x right, y down, z forward. The camera is mounted 0.2 m above the floor, 7 cm in front of the axle, and tilted 35 degrees down.
* A positive wheel angle drives the robot **forward**. Wheel radius 0.04 m, wheel spacing 0.16 m.

## 5. Submitting (graded run)

1. Finish and test with `python self_test.py`. It shows what passes or fails and why, **not** marks.
2. **Start a screen recording** of your whole screen (it must show the terminal and the simulator).
3. Run **`python submit.py`** (or double-click it). The first time, enter your name and roll number. It re-runs every check
   and the 4 missions with the simulator visible, then prints an **encrypted submission code**.
   Only the instructor can read it. You cannot, and neither can any tool.
4. Stop the recording after the code appears and send your instructor these **3 things**:

| # | What | Notes |
|---|------|-------|
| 1 | **`submission_code.txt`** | Send the *file itself*, in the same folder as `submit.py`. Do not retype or screenshot it, a copied code can lose characters. One file holds **every attempt** (each run adds an encrypted block), so always send the whole file. |
| 2 | Your **screen recording** | The full graded run, from starting `submit.py` until the code appears. |
| 3 | Your **`student.py`** | The same file that was graded. |

Every `submit.py` run is one attempt (counted even if you cancel), so run it only when you are ready.
Do not edit anything except `student.py`: changed files are detected, and your instructor re-runs your `student.py` on their own
machine with start positions you have never seen to confirm the marks.

## 6. Rules and hints

**Rules**
* Edit only `student.py`. Keep the function names and arguments.
* `cv2` is allowed only in `gaussian_blur`, `detect_edges`, `region_of_interest` and `detect_line_segments`.
* Grading uses other random start positions, so do not hard-code anything.
* The robot may use only what the mission loop gives your functions (no ground truth).

**Hints**
* Tune the wheel PID first (so the wheels follow their targets), then the steering PID.
* Too much steering `kp`: the robot snakes, add `kd`. Too little: it drifts towards a line.
* The torque limit is 0.1 N*m per wheel, so a huge `kp` just saturates.
* Odometry drifts a little because wheels slip. That is normal.
* If steering is wrong, check in this order: the feed window, `pixel_to_ground`, `lane_center_from_segments`, then the gains.

## 7. Troubleshooting

| Problem | Fix |
|---------|-----|
| `ModuleNotFoundError: No module named 'pybullet'` (or `cv2`, `numpy`) | The environment is not active. Activate it (see the note in step 1), then `python -m pip install -r requirements.txt`. |
| `pip install pybullet` fails with a compiler error | Linux: `sudo apt install build-essential python3-dev`. macOS: `xcode-select --install`. Windows: install the C++ Build Tools. Or use the **conda** route in step 1. |
| The PyBullet window does not open, or is black | Update your graphics driver. In a virtual machine, over SSH or in WSL without a display use `--headless`. |
| No "Robot camera feed" window, or `cv2.error ... imshow` | You have `opencv-python-headless`. Run `pip uninstall -y opencv-python-headless` then `pip install opencv-python`. Or hide the feed with `--no-feed`. |
| Double-clicking does nothing or opens an editor | Use the terminal instead (step 2). |
| The window shows orange "TODO: ..." text | That is expected. It lists the functions you have not written yet. |
| `self_test.py` says FAIL | Read the message under it. It says what was expected and what you returned. `K26_TRACE=1 python self_test.py` also prints the Python traceback (on Windows PowerShell: `$env:K26_TRACE=1`). |
