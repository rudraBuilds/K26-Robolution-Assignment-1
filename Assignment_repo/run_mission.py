"""Run the lane-following mission.

Double-click this file (or run `python run_mission.py`) to watch the robot in
the PyBullet window.  It does as much as your finished functions allow;
anything still `NotImplementedError` is skipped and listed in the window and
in this console.  Close the PyBullet window to exit.

Options:  --headless   run without a window     --no-feed  hide the camera-feed window
             --seed N   other start position
"""
import argparse
import os
import sys

os.environ.setdefault("QT_LOGGING_RULES", "*.warning=false")   # hide harmless OpenCV/Qt font warnings
HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)                      # so it also works when double-clicked
sys.path.insert(0, HERE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true", help="no window")
    ap.add_argument("--no-feed", action="store_true", help="do not open the camera-feed window")
    ap.add_argument("--seed", type=int, default=2, help="changes the start offset")
    a = ap.parse_args()
    import student
    from sim.mission import run_mission
    run_mission(student, seed=a.seed, gui=not a.headless, feed=False if a.no_feed else None)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
    if len(sys.argv) == 1:          # launched by double-click: keep the console readable
        try:
            input("\nPress Enter to close this window...")
        except EOFError:
            pass
