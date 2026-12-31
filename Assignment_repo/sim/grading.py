"""Grading engine (PROVIDED - do not edit).  Used by self_test.py and submit.py."""
import argparse
import importlib.util
import math
import os
import sys
import traceback

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
MISSION_SEEDS = (0, 1, 2, 3)


def load(path):
    spec = importlib.util.spec_from_file_location("student_mod", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# --------------------------------------------------------------------------
def part1(s):
    r, T = 0.04, 0.16
    assert np.allclose(s.wheel_speeds_from_twist(0.4, 0.0, r, T), (10, 10)), "straight: both wheels at v/r"
    assert np.allclose(s.wheel_speeds_from_twist(0.0, 1.0, r, T), (-2, 2)), \
        "spin left (w>0): left wheel backwards, right wheel forwards"
    assert np.allclose(s.wheel_speeds_from_twist(0.3, -0.5, r, T), (8.5, 6.5)), "wheel_speeds_from_twist wrong"
    assert np.allclose(s.twist_from_wheel_speeds(10, 10, r, T), (0.4, 0)), "twist_from_wheel_speeds straight wrong"
    assert np.allclose(s.twist_from_wheel_speeds(8.5, 6.5, r, T), (0.3, -0.5)), "twist_from_wheel_speeds wrong"
    rng = np.random.default_rng(0)
    for _ in range(5):
        v, w = rng.uniform(-1, 1, 2)
        assert np.allclose(s.twist_from_wheel_speeds(*s.wheel_speeds_from_twist(v, w, r, T), r, T), (v, w)), \
            "forward and inverse kinematics are not inverses of each other"


def part2(s):
    from sim import world as W
    r, T = 0.04, 0.16
    p = np.asarray(s.update_odometry([1.0, 2.0, 0.0], 0.5, 0.5, r, T), float)
    assert np.allclose(p, [1.02, 2.0, 0.0]), f"straight drive wrong: {p}"
    p = np.asarray(s.update_odometry([0.0, 0.0, math.pi / 2], 0.5, 0.5, r, T), float)
    assert np.allclose(p, [0.0, 0.02, math.pi / 2], atol=1e-9), "heading must be used"
    p = np.asarray(s.update_odometry([0, 0, 0], -1.0, 1.0, r, T), float)
    assert np.allclose(p[:2], 0, atol=1e-9) and abs(p[2] - 0.5) < 1e-9, "spin in place wrong (left wheel back, right forward -> +theta)"
    # constant arc, only 10 coarse steps -> needs the midpoint rule
    v, w, dt, n = 0.4, 0.5, 0.3, 10
    wl, wr = (v - w * T / 2) / r, (v + w * T / 2) / r
    pose = np.zeros(3)
    for _ in range(n):
        pose = np.asarray(s.update_odometry(pose, wl * dt, wr * dt, r, T), float)
    t = n * dt
    exact = np.array([v / w * math.sin(w * t), v / w * (1 - math.cos(w * t)), w * t])
    assert np.allclose(pose, exact, atol=2e-3), f"arc integration error (use the midpoint heading): got {pose.round(3)}, exact {exact.round(3)}"
    # real simulator
    for tl, tr in ((0.03, 0.03), (0.03, 0.036)):
        wd = W.World(seed=1, speed_noise=0.0)
        try:
            pose = wd.true_pose().copy()
            last = wd.get_encoders()
            for k in range(360):
                wd.apply_wheel_torques([tl, tr])
                wd.step()
                if k % 4 == 3:
                    e = wd.get_encoders()
                    d = e - last
                    last = e
                    pose = np.asarray(s.update_odometry(pose, d[0], d[1], W.R_WHEEL, W.TRACK), float)
            tp = wd.true_pose()
            assert np.hypot(*(pose[:2] - tp[:2])) < 0.06 and abs(wrap(pose[2] - tp[2])) < 0.06, \
                f"odometry disagrees with the simulator: odom {pose.round(3)} truth {tp.round(3)}"
        finally:
            wd.close()


def part3(s):
    from sim import world as W
    from sim.utils import project_point
    T = s.pose_to_transform(1.0, 2.0, math.pi / 2)
    assert T.shape == (4, 4) and np.allclose(T[3], [0, 0, 0, 1]), "pose_to_transform: not a 4x4 homogeneous matrix"
    assert np.allclose(T @ [1, 0, 0, 1], [1, 3, 0, 1]), "pose_to_transform wrong (rotation then translation)"
    assert np.allclose(s.transform_point(T, [1, 0, 0.5]), [1, 3, 0.5]), "transform_point wrong"
    K, Tbc = W.K, W.T_BASE_CAM
    for pt in ([1.0, 0.0, 0.0], [0.8, 0.25, 0.0], [2.5, -0.3, 0.0]):
        u, v = project_point(K, Tbc, pt)
        got = np.asarray(s.pixel_to_ground(u, v, K, Tbc), float)
        assert got.shape == (3,) and np.allclose(got, pt, atol=1e-6), f"pixel_to_ground({u:.1f},{v:.1f}) = {got}, expected {pt}"
    # pixel -> ground (base) -> world must hit the true lane line
    wd = W.World(seed=3)
    try:
        x, y, th = wd.true_pose()
        Twb = s.pose_to_transform(x, y, th)
        for yl in (W.LANE_WIDTH / 2, -W.LANE_WIDTH / 2):
            pw = np.array([x + 1.2, yl, 0.0])
            Tw_cam = Twb @ Tbc
            u, v = project_point(K, Tw_cam, pw)
            pg = s.pixel_to_ground(u, v, K, Tbc)
            back = s.transform_point(Twb, pg)
            assert np.allclose(back, pw, atol=1e-5), f"camera->base->world chain gave {back}, expected {pw}"
    finally:
        wd.close()


def part4(s):
    p = s.PID(2.0, 0.0, 0.0)
    assert abs(p.update(0.5, 0.01) - 1.0) < 1e-9, "P term wrong"
    p = s.PID(0.0, 1.0, 0.0)
    p.update(1.0, 0.1)
    assert abs(p.update(1.0, 0.1) - 0.2) < 1e-9, "I term wrong (integral += error*dt)"
    p = s.PID(0.0, 0.0, 1.0)
    assert abs(p.update(1.0, 0.1)) < 1e-9, "first D term must be 0"
    assert abs(p.update(2.0, 0.1) - 10.0) < 1e-9, "D term wrong"
    p = s.PID(0.0, 1.0, 0.0, i_limit=0.15)
    for _ in range(5):
        out = p.update(1.0, 0.1)
    assert abs(out - 0.15) < 1e-9, "anti-windup (i_limit) not applied"
    p = s.PID(10.0, 0.0, 0.0, out_limit=5.0)
    assert p.update(1.0, 0.1) == 5.0 and p.update(-1.0, 0.1) == -5.0, "out_limit not applied"
    p = s.PID(1.0, 1.0, 1.0)
    p.update(3.0, 0.1)
    p.reset()
    assert abs(p.update(1.0, 0.1) - 1.1) < 1e-9, "reset() must clear integral and previous error"
    pid = s.PID(40.0, 20.0, 12.0, i_limit=10.0)
    x = v = 0.0
    dt = 0.002
    for _ in range(int(6 / dt)):
        u = pid.update(1.0 - x, dt)
        v += (u - 0.5 * v - 1.0) * dt
        x += v * dt
    assert abs(x - 1.0) < 0.02, f"closed loop did not settle at the set-point (x={x:.3f})"


def part5_basic(s):
    import cv2
    rng = np.random.default_rng(5)
    img = rng.integers(0, 256, (40, 50, 3), dtype=np.uint8)
    g = s.to_grayscale(img)
    ref = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    assert g.dtype == np.uint8 and g.shape == (40, 50), "grayscale: wrong dtype/shape"
    assert np.abs(g.astype(int) - ref.astype(int)).max() <= 1, "grayscale values wrong"
    gray = rng.integers(0, 256, (60, 70), dtype=np.uint8)
    b = s.gaussian_blur(gray)
    assert b.shape == gray.shape and b.dtype == np.uint8 and b.std() < 0.6 * gray.std(), "blur does not smooth the image"
    sq = np.zeros((240, 320), np.uint8)
    sq[100:200, 100:200] = 200
    e = s.detect_edges(s.gaussian_blur(sq))
    assert e.dtype == np.uint8 and set(np.unique(e)) <= {0, 255} and (e > 0).sum() > 100, "detect_edges: expected a 0/255 outline"
    roi = s.region_of_interest(np.full((240, 320), 255, np.uint8))
    assert roi.shape == (240, 320) and roi.dtype == np.uint8, "region_of_interest: wrong shape/dtype"
    assert roi[0].max() == 0, "region_of_interest must remove the top rows (horizon)"
    assert roi[235, 100:220].max() == 255, "region_of_interest must KEEP the bottom of the image"
    assert 0.2 < (roi > 0).mean() < 0.95, "region_of_interest keeps almost nothing / everything"
    assert s.detect_line_segments(np.zeros((240, 320), np.uint8)) == [], "empty image must give []"
    ln = np.zeros((240, 320), np.uint8)
    cv2.line(ln, (20, 200), (200, 120), 255, 1)
    segs = s.detect_line_segments(ln)
    assert len(segs) >= 1 and all(len(t) == 4 for t in segs), "detect_line_segments missed an obvious line"


def _dist_point_to_line(pt, a, b):
    a, b, pt = np.asarray(a, float), np.asarray(b, float), np.asarray(pt, float)
    d = b - a
    return abs(d[0] * (pt[1] - a[1]) - d[1] * (pt[0] - a[0])) / np.hypot(*d)


def part5_sim(s):
    from sim import world as W
    from sim.utils import project_point
    found = tot = false_seg = 0
    for seed in range(4):
        wd = W.World(seed=seed)
        try:
            img = wd.get_camera_image()
            x, y, th = wd.true_pose()
        finally:
            wd.close()
        c, sn = math.cos(th), math.sin(th)
        Twb = np.eye(4)
        Twb[:2, :2] = [[c, -sn], [sn, c]]
        Twb[:2, 3] = [x, y]
        Twc = Twb @ W.T_BASE_CAM
        edge_lines = {}
        for side in (+1, -1):
            for off in (-W.LINE_W / 2, W.LINE_W / 2):
                yy = side * W.LANE_WIDTH / 2 + off
                a = project_point(W.K, Twc, [x + 0.8, yy, 0.0])
                b = project_point(W.K, Twc, [x + 6.0, yy, 0.0])
                edge_lines[(side, off)] = (a, b)
        gray = s.to_grayscale(img)
        edges = s.region_of_interest(s.detect_edges(s.gaussian_blur(gray)))
        segs = s.detect_line_segments(edges)
        hit = {1: False, -1: False}
        for x1, y1, x2, y2 in segs:
            mid = ((x1 + x2) / 2, (y1 + y2) / 2)
            best, bside = 1e9, None
            for (side, off), (a, b) in edge_lines.items():
                dd = _dist_point_to_line(mid, a, b)
                if dd < best:
                    best, bside = dd, side
            if best < 4.0:
                hit[bside] = True
            else:
                false_seg += 1
        found += sum(hit.values())
        tot += 2
    return found, tot, false_seg


def part6(s):
    lw = 0.5

    def lane_world_to_robot(pose, y_line, xs):
        x0, y0, th = pose
        c, sn = math.cos(th), math.sin(th)
        out = []
        for xw in xs:
            dx, dy = xw - x0, y_line - y0
            out.append((c * dx + sn * dy, -sn * dx + c * dy))
        return out

    def segs_for(pose, lines=(+1, -1)):
        segs = []
        for side in lines:
            (xa, ya), (xb, yb) = lane_world_to_robot(pose, side * lw / 2, (pose[0] + 0.6, pose[0] + 3.0))
            segs.append((xa, ya, xb, yb))
        return segs

    for pose in ((0, 0, 0), (0, 0.1, math.radians(-8)), (0, -0.08, math.radians(6))):
        a_true = math.tan(-pose[2])
        b_true = -pose[1] * 1.0 / math.cos(pose[2]) + 0.0
        # exact centre line in the robot frame
        (x1, y1), (x2, y2) = lane_world_to_robot(pose, 0.0, (pose[0] + 0.6, pose[0] + 3.0))
        a_true = (y2 - y1) / (x2 - x1)
        b_true = y1 - a_true * x1
        for lines in ((+1, -1), (+1,), (-1,)):
            res = s.lane_center_from_segments(segs_for(pose, lines), lw)
            assert res is not None, f"returned None although {len(lines)} lane line(s) visible"
            a, b = res
            assert abs(a - a_true) < 1e-3 and abs(b - b_true) < 1e-3, \
                f"lane centre wrong for pose {pose}, lines {lines}: got (a={a:.3f}, b={b:.3f}), expected (a={a_true:.3f}, b={b_true:.3f})"
    junk = (0.7, -0.4, 0.8, 0.4)    # sideways segment (e.g. the finish stripe) must be ignored
    a, b = s.lane_center_from_segments(segs_for((0, 0, 0)) + [junk], lw)
    assert abs(a) < 1e-3 and abs(b) < 1e-3, "sideways segments (|dx| < |dy|) must be ignored"
    assert s.lane_center_from_segments([], lw) is None, "no segments -> None"
    assert s.lane_center_from_segments([junk], lw) is None, "only junk -> None"
    assert abs(s.steering_error((0.0, 0.3), 0.6) - math.atan2(0.3, 0.6)) < 1e-9, "steering_error wrong"
    assert abs(s.steering_error((0.5, -0.1), 1.0) - math.atan2(0.4, 1.0)) < 1e-9, "steering_error ignores the slope?"
    assert s.plan_speed(5.0, 0.5) == 0.5 and abs(s.plan_speed(0.2, 0.5) - 0.3) < 1e-9, "plan_speed wrong"
    assert s.plan_speed(0.02, 0.5) == 0.0 and s.plan_speed(-0.3, 0.5) == 0.0, "plan_speed must stop at/after the finish"


# ============================================================================
# grading engine (returns data; printing is done by the caller)
# ============================================================================
def _item(label, pts, fn, *a):
    try:
        fn(*a)
        return dict(label=label, got=pts, max=pts, status="pass", msg="")
    except NotImplementedError:
        return dict(label=label, got=0, max=pts, status="todo", msg="not implemented yet")
    except AssertionError as e:
        return dict(label=label, got=0, max=pts, status="fail", msg=str(e))
    except Exception as e:
        if os.environ.get("K26_TRACE"):
            traceback.print_exc()
        return dict(label=label, got=0, max=pts, status="fail", msg=f"{type(e).__name__}: {e}")


def _crash_item(label, pts, e):
    if isinstance(e, NotImplementedError):
        return dict(label=label, got=0, max=pts, status="todo", msg="not implemented yet")
    return dict(label=label, got=0, max=pts, status="fail", msg=f"{type(e).__name__}: {e}")


def format_item(it, points=False):
    tag = {"pass": "PASS", "fail": "FAIL", "todo": "TODO", "part": "PART"}[it["status"]]
    pts = f"  (+{it['got']}/{it['max']})" if points else ""
    msg = ("\n" + "\n".join("        " + m for m in it["msg"].splitlines())) if it["msg"] else ""
    return f"  [{tag}] {it['label']}{pts}{msg}"


def load_student(path):
    return load(path)


MAX_TIME, MAX_SETTLED_OFFSET = 18.0, 0.02


def _verdict(r):
    """None if the run passes, else the reason it failed."""
    if not r["finished"]:
        return r["reason"]
    if r["max_offset"] >= 0.2:
        return "left the lane"
    if abs(r["final_x_err"]) >= 0.15:
        return "stopped %+.2f m from the finish stripe (needs < 0.15)" % r["final_x_err"]
    if r["time"] > MAX_TIME:
        return "too slow: %.1f s (needs <= %.0f s) - tune WHEEL_GAINS" % (r["time"], MAX_TIME)
    if r["late_offset"] >= MAX_SETTLED_OFFSET:
        return "still %.0f mm off-centre after 4 s (needs < %.0f mm) - tune STEER_GAINS / WHEEL_GAINS" % (
            r["late_offset"] * 1000, MAX_SETTLED_OFFSET * 1000)
    return None


def mission_runs(s, seeds, gui=False):
    from sim.mission import run_mission
    out = []
    for sd in seeds:
        print(f"  >> mission run, start position {sd} ...", flush=True)
        r = run_mission(s, seed=sd, gui=gui, feed=gui, hold=False, verbose=False, save_debug=False, strict=True)
        why = _verdict(r)
        out.append(dict(seed=sd, ok=why is None, why=why or "ok",
                        time=None if r["time"] is None else round(r["time"], 2),
                        max_offset=round(r["max_offset"], 3), settled=round(r["late_offset"], 3),
                        stop_err=round(r["final_x_err"], 3), odom_err=round(r["odom_err"], 3)))
    return out


def grade(s, parts=None, mission_gui=False, mission_seeds=MISSION_SEEDS, on_item=None):
    """Run the checks; returns dict(items=[...], score, total, mission=[...])."""
    items, mission = [], []
    want = lambda n: parts is None or n in parts

    def add(part, it):
        it["part"] = part
        items.append(it)
        if on_item:
            on_item(it)

    if want(1):
        add(1, _item("wheel speeds <-> (v, w)", 10, part1, s))
    if want(2):
        add(2, _item("update_odometry (+ matches the simulator)", 15, part2, s))
    if want(3):
        add(3, _item("pose_to_transform / transform_point / pixel_to_ground", 15, part3, s))
    if want(4):
        add(4, _item("PID controller", 10, part4, s))
    if want(5):
        add(5, _item("grayscale / blur / canny / ROI / Hough on simple images", 8, part5_basic, s))
        try:
            found, tot, fs = part5_sim(s)
            pts = round(8 * found / tot) + (4 if (found == tot and fs == 0) else 0)
            add(5, dict(label="lane lines in camera images", got=pts, max=12,
                        status="pass" if pts == 12 else "part",
                        msg=f"found {found}/{tot} lines, {fs} segment(s) NOT on a lane line"))
        except Exception as e:
            add(5, _crash_item("lane lines in camera images", 12, e))
    if want(6):
        add(6, _item("lane centre / steering error / speed plan", 15, part6, s))
    if want(7):
        try:
            mission = mission_runs(s, mission_seeds, mission_gui)
            ok = sum(m["ok"] for m in mission)
            pts = round(15 * ok / len(mission))
            msg = "\n".join(f"seed {m['seed']}: {'ok' if m['ok'] else 'FAIL - ' + m['why']}" for m in mission)
            add(7, dict(label=f"mission: {ok}/{len(mission)} runs completed", got=pts, max=15,
                        status="pass" if ok == len(mission) else "part", msg=msg))
        except Exception as e:
            add(7, _crash_item("mission", 15, e) if isinstance(e, NotImplementedError) else
                dict(label="mission", got=0, max=15, status="fail", msg=f"{type(e).__name__}: {e}"))
    return dict(items=items, score=sum(i["got"] for i in items), total=sum(i["max"] for i in items), mission=mission)
