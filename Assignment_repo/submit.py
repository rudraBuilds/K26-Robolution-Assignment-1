"""GRADED RUN - produces your submission code.

Double-click this file (or run `python submit.py`).  Before you start:
  1. START YOUR SCREEN RECORDING (the whole screen, including this console and
     the simulator window).  Keep it running until the code appears.
  2. Do not touch anything while the robot runs.

At the end you get an encrypted code.  EVERY attempt is saved (encrypted) in the one
file submission_code.txt - each run adds a new block to it.  Send your instructor 3
things:  the FILE submission_code.txt,  the screen recording,  and your student.py.
Every run of this file counts as an attempt and the attempt number is inside the code.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
os.environ.setdefault("QT_LOGGING_RULES", "*.warning=false")
sys.path.insert(0, HERE)


def main():
    from sim import grading, submission, k26_pub
    banner = f"K26 {k26_pub.ASSIGNMENT} - GRADED RUN"
    print("=" * 64 + f"\n  {banner}\n" + "=" * 64)
    print("Start your SCREEN RECORDING now (full screen: this console + the simulator).")
    if not os.environ.get("K26_NO_PROMPT"):
        input("Press Enter when the recording is running...")
    ident, attempt, prev, run_id, first_ts = submission.begin_attempt(HERE)
    print(f"\n{ident['name']} ({ident['roll']}) - attempt #{attempt}\n")
    student = grading.load_student(os.path.join(HERE, "student.py"))
    gui = not os.environ.get("K26_HEADLESS")
    last = [0]

    def show(it):
        if it["part"] != last[0]:
            last[0] = it["part"]
            print(f"Part {it['part']}")
        print(grading.format_item(it, points=False), flush=True)

    result = grading.grade(student, mission_gui=gui, on_item=show)
    code, _ = submission.build_code(HERE, ident, attempt, prev, run_id, first_ts, result)
    all_codes = submission.record_code(HERE, code)
    with open("submission_code.txt", "w") as f:
        f.write("\n\n".join(all_codes) + "\n")
    print("\n" + "=" * 64)
    print("  THIS ATTEMPT'S CODE (attempt #%d) - for your recording; send the FILE, not this text" % attempt)
    print("=" * 64)
    print(code)
    print("=" * 64)
    print(f"This attempt's code was added to  submission_code.txt  (next to submit.py), which now holds all {len(all_codes)} attempt(s).")
    print("Send your instructor:")
    print("  1) the FILE submission_code.txt (not a screenshot / retyped; all attempts are inside)")
    print("  2) your screen recording   3) your student.py")
    print("Every run of submit.py is one attempt and the attempt number is inside the code,\nso only run it when you are ready.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nCancelled.")
    except Exception:
        import traceback
        traceback.print_exc()
    if len(sys.argv) == 1 and not os.environ.get("K26_NO_PROMPT"):
        try:
            input("\nPress Enter to close this window...")
        except EOFError:
            pass
