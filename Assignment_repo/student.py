"""
K26 ROBOTICS ASSIGNMENT 1  -  "Lane-following 2-wheel robot"
The ONLY file you edit.  Replace every `raise NotImplementedError`.

Test as you go:       python self_test.py --part 1      (parts 1..7, or no flag = all)
Run the whole robot:  python run_mission.py --gui

Rules
 * numpy is allowed everywhere; cv2 only where a function says so.
 * Do not change function names or argument lists.
 * Do NOT use ground truth: the robot may only use the camera, the wheel
   encoders and the wheel-speed sensors (that is what the mission loop gives
   your functions).

Conventions: radians, metres, seconds.  Robot (base) frame: x forward, y LEFT,
z up, origin on the floor under the wheel axle.  Positive wheel angle = the
wheel drives the robot FORWARD.  Images are RGB uint8 (H x W x 3); pixel
(u, v) = (column, row).  Camera frame: x right, y down, z forward.
"""
import cv2  # only for gaussian_blur, detect_edges, detect_line_segments
import numpy as np

# =============================================================================
# PART 1 - Differential-drive kinematics (wheel speeds <-> robot motion) (10)
# =============================================================================
# r = wheel radius, track = distance between the wheels,
# v = forward speed (m/s), w = turning rate (rad/s, counter-clockwise > 0),
# wl / wr = left / right wheel angular speed (rad/s).


def wheel_speeds_from_twist(v, w, r, track):
    """Inverse kinematics: desired (v, w) -> return (wl, wr) in rad/s."""
    # TODO
    raise NotImplementedError


def twist_from_wheel_speeds(wl, wr, r, track):
    """Forward kinematics: wheel speeds -> return (v, w)."""
    # TODO
    raise NotImplementedError


# =============================================================================
# PART 2 - Wheel odometry                                              (15)
# =============================================================================


def update_odometry(pose, d_phi_l, d_phi_r, r, track):
    """Dead-reckoning step.

    pose            : (x, y, theta) of the robot in the world
    d_phi_l/d_phi_r : how far each wheel turned since the last call (rad)
    Return the new pose as a numpy array [x, y, theta].

    Use the MIDPOINT rule (exact enough for arcs):
        ds     = (r*d_phi_l + r*d_phi_r) / 2          distance travelled
        dtheta = (r*d_phi_r - r*d_phi_l) / track      heading change
        x     += ds * cos(theta + dtheta/2)
        y     += ds * sin(theta + dtheta/2)
        theta += dtheta
    """
    # TODO
    raise NotImplementedError


# =============================================================================
# PART 3 - Transforms & the camera                                      (15)
# =============================================================================


def pose_to_transform(x, y, theta):
    """4x4 homogeneous transform of a planar pose (the robot base frame
    expressed in the world): rotation theta about +z, translation (x, y, 0)."""
    # TODO
    raise NotImplementedError


def transform_point(T, p):
    """Apply the 4x4 transform T to the 3D point p; return a length-3 array."""
    # TODO
    raise NotImplementedError


def pixel_to_ground(u, v, K, T_base_cam):
    """Back-project pixel (u, v) onto the FLOOR (plane z = 0 of the base frame).

    K          : 3x3 camera intrinsics
    T_base_cam : 4x4 pose of the camera in the robot base frame
    Ray direction in the camera frame = K^-1 [u, v, 1]; rotate it into the base
    frame; the ray starts at the camera position; intersect with z = 0.
    Return a length-3 array (x, y, 0) in the BASE frame.
    """
    # TODO
    raise NotImplementedError


# =============================================================================
# PART 4 - PID controller (used twice: wheel speed, and steering)       (10)
# =============================================================================


class PID:
    """Discrete PID controller.  update(error, dt) must:
      1. integral += error * dt, clamped to [-i_limit, +i_limit]  (anti-windup)
      2. derivative = (error - previous_error) / dt
         (the first call after construction/reset has derivative = 0)
      3. out = kp*error + ki*integral + kd*derivative
      4. clamp out to [-out_limit, +out_limit] and return it (a float)
    """

    def __init__(self, kp, ki, kd, i_limit=float("inf"), out_limit=float("inf")):
        # TODO: store gains / limits and call self.reset()
        raise NotImplementedError

    def reset(self):
        """Forget the integral and the previous error."""
        # TODO
        raise NotImplementedError

    def update(self, error, dt):
        # TODO
        raise NotImplementedError


# TUNE THESE (the starter values are deliberately poor).
#
# WHEEL_GAINS: one PID per wheel.  error = target wheel speed - measured speed
#   (rad/s); output = motor torque (N*m), clamped to +/-0.1 by the simulator.
#   Cruising at 0.5 m/s is about 12.5 rad/s.  Updated at 60 Hz.
# STEER_GAINS: error = steering_error() (rad, + means "target is to my left");
#   output = turning rate w (rad/s).  Updated at 15 Hz.
WHEEL_GAINS = dict(kp=0.001, ki=0.0, kd=0.0, i_limit=1.0, out_limit=0.1)
STEER_GAINS = dict(kp=0.5, ki=0.0, kd=0.0, i_limit=1.0, out_limit=2.0)

# =============================================================================
# PART 5 - Computer vision: finding the lane lines                      (20)
# =============================================================================
# The mission calls, in order:
#   gray = to_grayscale(img); blurred = gaussian_blur(gray)
#   edges = region_of_interest(detect_edges(blurred))
#   segments = detect_line_segments(edges)
# Each white lane line has TWO edges, so expect two segments per line.
# Look at output/segments.png and output/edges.png after running the mission.


def to_grayscale(img):
    """RGB uint8 (H,W,3) -> grayscale uint8 (H,W):
    0.299 R + 0.587 G + 0.114 B (round to nearest).  Write it yourself (no cv2)."""
    # TODO
    raise NotImplementedError


def gaussian_blur(gray, ksize=5, sigma=1.4):
    """Smooth the image so noise does not make edges.  cv2.GaussianBlur allowed."""
    # TODO
    raise NotImplementedError


def detect_edges(blurred, low=50, high=150):
    """Binary edge map (uint8, 0 or 255).  cv2.Canny allowed - choose the thresholds."""
    # TODO
    raise NotImplementedError


def region_of_interest(edges):
    """Return a copy of `edges` with everything outside the region where lane
    lines can be (e.g. the top rows near the horizon, where lines are tiny and
    noisy) set to 0.  The image is 240 rows x 320 columns.  A rectangle or a
    polygon (cv2.fillPoly) both work."""
    # TODO
    raise NotImplementedError


def detect_line_segments(edges):
    """Probabilistic Hough transform.  Return a list of (x1, y1, x2, y2) pixel
    tuples.  cv2.HoughLinesP allowed - tune threshold, minLineLength, maxLineGap.
    Return [] if nothing is found (HoughLinesP then returns None!)."""
    # TODO
    raise NotImplementedError


# =============================================================================
# PART 6 - Lane geometry & driving logic                                (15)
# =============================================================================


def lane_center_from_segments(segs, lane_width):
    """segs: list of (x1, y1, x2, y2) in the ROBOT frame (metres, x forward,
    y left) - the ground points of each detected segment.

    1. Ignore segments that are more sideways than forward (|dx| < |dy|):
       e.g. the green finish stripe.
    2. A segment whose mean y > 0 belongs to the LEFT lane line, mean y < 0 to
       the RIGHT line.
    3. For each side that has segments, least-squares fit  y = a*x + b  through
       ALL their end points (np.polyfit(xs, ys, 1)).
    4. Both sides found -> centre line = average of the two  (a, b).
       Only the left found  -> same slope a, intercept b - (lane_width/2)*sqrt(1+a^2)
       Only the right found -> same slope a, intercept b + (lane_width/2)*sqrt(1+a^2)
       Nothing usable       -> return None
    Return (a, b) of the lane CENTRE line y = a*x + b.
    """
    # TODO
    raise NotImplementedError


def steering_error(center, lookahead):
    """Angle (rad) from the robot's heading to the point on the lane centre line
    at x = lookahead:   atan2(a*lookahead + b, lookahead).
    Positive = the point is to the robot's left."""
    # TODO
    raise NotImplementedError


def plan_speed(dist_remaining, v_max):
    """Speed command for the straight run to the finish line.
    dist_remaining = FINISH_X - odometry x  (metres).
      * dist_remaining <= 0.02  -> 0.0 (stop)
      * otherwise               -> min(v_max, 1.5 * dist_remaining)
    """
    # TODO
    raise NotImplementedError
