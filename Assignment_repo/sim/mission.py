"""Runs the lane-following mission using whatever the student has implemented.
Functions that are missing (NotImplementedError) or crash are skipped with a
message, so the robot always does as much as the finished code allows.
PROVIDED to students - do not edit."""
import os
import time

import numpy as np

from . import world as W
from .feed import Feed
from .guard import Guard


def _hold_window(w, log, feed=None):
    """Keep the PyBullet window open (and responsive) until the user closes it."""
    log("[window] Simulation finished - close the PyBullet window to exit.")
    try:
        while w.p.isConnected():
            w.p.getBasePositionAndOrientation(w.robot)   # raises when the window is closed
            if feed:
                feed.pump()
            time.sleep(0.05)
    except Exception:
        pass


def run_mission(student, seed=0, gui=False, max_time=30.0, save_debug=True, verbose=True, strict=False, feed=None, hold=True):
    """strict=True re-raises NotImplementedError / student crashes (used by the grader).
    feed: show the live camera/pipeline window (default: on when gui=True)."""
    import cv2
    log = print if verbose else (lambda *a, **k: None)
    g = Guard(strict=strict, log=log)
    w = W.World(gui=gui, seed=seed)
    P = w.p
    feed = Feed(gui if feed is None else feed, log=log)
    res = dict(finished=False, max_offset=0.0, late_offset=0.0, final_x_err=None, odom_err=None, time=None,
               left_lane=False, lost_frames=0, frames=0, reason="timeout", todo="")
    status_id = P.addUserDebugText(" ", [0, 0, 0.5]) if gui else None

    def show(text, color=(1, 1, 0)):
        if gui:
            x, y, _ = w.true_pose()
            P.addUserDebugText(text, [x - 0.1, y, 0.45], textColorRGB=list(color), textSize=1.3,
                               replaceItemUniqueId=status_id)

    try:
        steer_pid = g.run("PID", student.PID, None, **student.STEER_GAINS)
        wheel_pids = [g.run("PID", student.PID, None, **student.WHEEL_GAINS) for _ in range(2)]
        pose = w.true_pose().copy()                 # the robot starts at a known pose
        last_enc = w.get_encoders()
        w_cmd, stopped_for = 0.0, 0.0
        tp = w.true_pose()
        for k in range(int(max_time / W.CTRL_DT)):
            # ---- odometry (every control tick) --------------------------------
            enc = w.get_encoders()
            d = enc - last_enc
            last_enc = enc
            new = g.run("update_odometry", student.update_odometry, None, pose, d[0], d[1], W.R_WHEEL, W.TRACK)
            if new is not None:
                pose = np.asarray(new, dtype=float)

            # ---- vision + steering (15 Hz) -----------------------------------
            if k % W.VISION_DIV == 0:
                res["frames"] += 1
                img = w.get_camera_image()
                x = img
                stage = {}
                for name in ("to_grayscale", "gaussian_blur", "detect_edges", "region_of_interest"):
                    x = g.run(name, getattr(student, name), None, x) if x is not None else None
                    stage[name] = x
                edges = x
                segs = g.run("detect_line_segments", student.detect_line_segments, None, edges) if edges is not None else None
                feed.update(img, stage["gaussian_blur"], edges, segs, g.missing)
                segs = segs or []
                ground = []
                for (x1, y1, x2, y2) in segs:
                    p1 = g.run("pixel_to_ground", student.pixel_to_ground, None, x1, y1, W.K, W.T_BASE_CAM)
                    p2 = g.run("pixel_to_ground", student.pixel_to_ground, None, x2, y2, W.K, W.T_BASE_CAM)
                    if p1 is None or p2 is None:
                        ground = []
                        break
                    ground.append((p1[0], p1[1], p2[0], p2[1]))
                center = g.run("lane_center_from_segments", student.lane_center_from_segments, None,
                               ground, W.LANE_WIDTH) if ground else None
                if center is None:
                    res["lost_frames"] += 1
                else:
                    err = g.run("steering_error", student.steering_error, None, center, W.LOOKAHEAD)
                    if err is not None and steer_pid is not None:
                        out = g.run("PID.update", steer_pid.update, None, float(err), W.VISION_DT)
                        if out is not None:
                            w_cmd = float(out)
                if save_debug and res["frames"] == 20 and edges is not None:
                    os.makedirs("output", exist_ok=True)
                    dbg = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                    for (x1, y1, x2, y2) in segs:
                        cv2.line(dbg, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
                    cv2.imwrite(os.path.join("output", "segments.png"), dbg)
                    cv2.imwrite(os.path.join("output", "edges.png"), np.asarray(edges, dtype=np.uint8))

            # ---- speed profile + kinematics -----------------------------------
            v_cmd = g.run("plan_speed", student.plan_speed, 0.0, W.FINISH_X - pose[0], W.V_MAX)
            v_cmd = float(v_cmd)
            if v_cmd <= 0.0:
                w_cmd = 0.0
            targets = g.run("wheel_speeds_from_twist", student.wheel_speeds_from_twist, (0.0, 0.0),
                            v_cmd, w_cmd, W.R_WHEEL, W.TRACK)
            wl_t, wr_t = targets

            # ---- wheel-speed PIDs -> motor torques ----------------------------
            meas = w.get_wheel_speeds()
            tau = [0.0, 0.0]
            for i, (tgt, m) in enumerate(((wl_t, meas[0]), (wr_t, meas[1]))):
                if wheel_pids[i] is not None:
                    t = g.run("PID.update", wheel_pids[i].update, 0.0, float(tgt - m), W.CTRL_DT)
                    tau[i] = float(t)
            w.apply_wheel_torques(tau)
            for _ in range(W.CTRL_DIV):
                w.step()
                if gui:
                    time.sleep(W.DT)

            # ---- bookkeeping (ground truth, never given to the student) -------
            tp = w.true_pose()
            if gui and k % 4 == 0:      # follow the robot, keeping the user's camera angle
                _, _, _, _, _, _, _, _, yaw, pitch, dist, _ = P.getDebugVisualizerCamera()
                P.resetDebugVisualizerCamera(dist, yaw, pitch, [tp[0], tp[1], 0.0])
                show(g.summary() and "TODO: " + g.summary() or "running...", (1, 0.6, 0) if g.summary() else (0.2, 1, 0.2))
            res["max_offset"] = max(res["max_offset"], abs(tp[1]))
            if k * W.CTRL_DT > 4.0:                 # after the initial correction
                res["late_offset"] = max(res["late_offset"], abs(tp[1]))
            if abs(tp[1]) > 0.22:
                res["left_lane"], res["reason"] = True, "left the lane"
                break
            stopped = v_cmd <= 0.0 and np.abs(meas).max() < 0.5 and tp[0] > W.FINISH_X - 1.0
            stopped_for = stopped_for + W.CTRL_DT if stopped else 0.0
            if stopped_for > 0.5:
                res.update(finished=True, reason="stopped", time=k * W.CTRL_DT)
                break
        tp = w.true_pose()
        res["final_x_err"] = float(tp[0] - W.FINISH_X)
        res["odom_err"] = float(np.hypot(tp[0] - pose[0], tp[1] - pose[1]))
        res["todo"] = g.summary()
        msg = (f"{res['reason']} after {(res['time'] if res['time'] is not None else k * W.CTRL_DT):.1f} s: max offset {res['max_offset']:.3f} m, "
               f"settled offset {res['late_offset']:.3f} m, stop error {res['final_x_err']:+.3f} m, "
               f"odometry error {res['odom_err']:.3f} m, lost frames {res['lost_frames']}/{res['frames']}")
        log("[mission] " + msg)
        if g.summary():
            log("[mission] unfinished parts -> " + g.summary())
        if gui:
            show(("DONE: " if res["finished"] else "STOPPED (" + res["reason"] + "): ") +
                 f"x = {tp[0]:.2f} m, offset {tp[1]*100:+.0f} cm" + ("  | TODO: " + g.summary() if g.summary() else ""),
                 (0.2, 1, 0.2) if res["finished"] and not g.summary() else (1, 0.6, 0))
            if hold:
                _hold_window(w, log, feed)
    finally:
        feed.close()
        try:
            w.close()
        except Exception:
            pass
    return res
