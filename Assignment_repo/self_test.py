"""Self-test: checks your functions and tells you what passes / fails and why.

    python self_test.py             # all parts
    python self_test.py --part 3    # one part

It does NOT show marks.  When you are ready, run  submit.py  (see README).
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
sys.path.insert(0, HERE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", type=int, choices=range(1, 8))
    a = ap.parse_args()
    from sim import grading
    student = grading.load_student(os.path.join(HERE, "student.py"))
    last = [0]

    def show(it):
        if it["part"] != last[0]:
            last[0] = it["part"]
            print(f"Part {it['part']}")
        print(grading.format_item(it, points=False), flush=True)

    res = grading.grade(student, parts=None if a.part is None else [a.part], on_item=show)
    ok = sum(i["status"] == "pass" for i in res["items"])
    print(f"\n{ok} of {len(res['items'])} checks fully passing.")
    if ok < len(res["items"]):
        print("Fix the FAIL/TODO items, then run again.   (K26_TRACE=1 shows Python tracebacks)")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()
    if len(sys.argv) == 1:
        try:
            input("\nPress Enter to close this window...")
        except EOFError:
            pass
