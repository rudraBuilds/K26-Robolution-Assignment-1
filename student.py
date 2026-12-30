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

# Name - Rudranil Bhattacharya
# Roll no - IMH/10059/26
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
    wl = (v - w*(track/2))/r
    wr = (v + w*(track/2))/r

    return(wl, wr)



def twist_from_wheel_speeds(wl, wr, r, track):
    """Forward kinematics: wheel speeds -> return (v, w)."""
    # TODO
    left = wl*r
    right = wr*r

    v = (left + right)/2
    w = ((wr-wl)*r)/track

    return(v,w)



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
    x, y, theta = pose
    ds = (r*d_phi_l + r*d_phi_r) / 2
    dtheta = (r*d_phi_r - r*d_phi_l) / track
    x     += ds * np.cos(theta + dtheta/2)
    y     += ds * np.sin(theta + dtheta/2)
    theta += dtheta

    return np.array([x,y,theta])

# =============================================================================
# PART 3 - Transforms & the camera                                      (15)
# =============================================================================


def pose_to_transform(x, y, theta):
    """4x4 homogeneous transform of a planar pose (the robot base frame
    expressed in the world): rotation theta about +z, translation (x, y, 0)."""
    # TODO
    T = np.eye(4)

    T[0, 0] = np.cos(theta)
    T[1, 0] = np.sin(theta)
    T[2, 0] = 0
    T[3, 0] = 0

    T[0, 1] = -np.sin(theta)
    T[1, 1] = np.cos(theta)
    T[2, 1] = 0
    T[3, 1] = 0

    T[0, 2] = 0
    T[1, 2] = 0
    T[2, 2] = 1
    T[3, 2] = 0

    T[0, 3] = x
    T[1, 3] = y
    T[2, 3] = 0
    T[3, 3] = 1

    return T


def transform_point(T, p):
    """Apply the 4x4 transform T to the 3D point p; return a length-3 array."""
    # TODO
    p4 = np.array([p[0], p[1], p[2], 1])
    p_world = T@p4

    return np.array(p_world[:3])


def pixel_to_ground(u, v, K, T_base_cam):
    """Back-project pixel (u, v) onto the FLOOR (plane z = 0 of the base frame).

    K          : 3x3 camera intrinsics
    T_base_cam : 4x4 pose of the camera in the robot base frame
    Ray direction in the camera frame = K^-1 [u, v, 1]; rotate it into the base
    frame; the ray starts at the camera position; intersect with z = 0.
    Return a length-3 array (x, y, 0) in the BASE frame.
    """
    # TODO
    ray_cam = np.linalg.inv(K)@[u,v,1]
    R = T_base_cam[:3, :3]
    start = T_base_cam[:3, 3]
    d = R@ray_cam
    t = -start[2] / d[2]
    return start + t * d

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
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.i_limit = i_limit
        self.out_limit = out_limit
        self.reset()


    def reset(self):
        """Forget the integral and the previous error."""
        # TODO
        self.integral = 0
        self.prev_error = None

    def update(self, error, dt):
        # TODO
        
        #integral part
        self.integral += error * dt
        self.integral = np.clip(self.integral, -self.i_limit, self.i_limit)

        #derivativeparrrt 
        if self.prev_error is None:
            derivative = 0
        else:
            derivative = (error - self.prev_error) / dt

        #update error
        self.prev_error = error

        #final output
        out = self.kp * error + self.ki * self.integral + self.kd * derivative

        return float(np.clip(out, -self.out_limit, self.out_limit))


# TUNE THESE (the starter values are deliberately poor).
#
# WHEEL_GAINS: one PID per wheel.  error = target wheel speed - measured speed
#   (rad/s); output = motor torque (N*m), clamped to +/-0.1 by the simulator.
#   Cruising at 0.5 m/s is about 12.5 rad/s.  Updated at 60 Hz.
# STEER_GAINS: error = steering_error() (rad, + means "target is to my left");
#   output = turning rate w (rad/s).  Updated at 15 Hz.
WHEEL_GAINS = dict(kp=0.02, ki=0.04, kd=0.0, i_limit=1.0, out_limit=0.1)
STEER_GAINS = dict(kp=2.0, ki=0.0, kd=0.2, i_limit=1.0, out_limit=2.0)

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
    red = img[:, :, 0]
    green = img[:, :, 1]
    blue = img[:, :, 2]

    gray = 0.299 * red + 0.587 * green + 0.114 * blue
    return np.round(gray).astype(np.uint8)


def gaussian_blur(gray, ksize=5, sigma=1.4):
    """Smooth the image so noise does not make edges.  cv2.GaussianBlur allowed."""
    # TODO
    blurred = cv2.GaussianBlur(gray, (ksize,ksize), sigma)
    return blurred

def detect_edges(blurred, low=50, high=150):
    """Binary edge map (uint8, 0 or 255).  cv2.Canny allowed - choose the thresholds."""
    # TODO
    edges = cv2.Canny(blurred, low, high)
    return edges


def region_of_interest(edges):
    """Return a copy of `edges` with everything outside the region where lane
    lines can be (e.g. the top rows near the horizon, where lines are tiny and
    noisy) set to 0.  The image is 240 rows x 320 columns.  A rectangle or a
    polygon (cv2.fillPoly) both work."""
    # TODO
    roi = edges.copy()
    roi[:80, :] = 0      # blank rows 0 to 79 (the top third)
    return roi
    


def detect_line_segments(edges):
    """Probabilistic Hough transform.  Return a list of (x1, y1, x2, y2) pixel
    tuples.  cv2.HoughLinesP allowed - tune threshold, minLineLength, maxLineGap.
    Return [] if nothing is found (HoughLinesP then returns None!)."""
    # TODO
    lines = cv2.HoughLinesP(edges, 1, np.pi / 180, threshold=30,minLineLength=20, maxLineGap=10)
    if lines is None:
        return []
    return [tuple(line) for line in lines.reshape(-1, 4)]
   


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
    left_x, left_y = [], []
    right_x, right_y = [], []

    
    for x1, y1, x2, y2 in segs:
        if abs(x2 - x1) < abs(y2 - y1):
            continue
        mean_y = (y1 + y2) / 2
        if mean_y > 0:
            left_x += [x1, x2]
            left_y += [y1, y2]
        elif mean_y < 0:
            right_x += [x1, x2]
            right_y += [y1, y2]

    
    left = np.polyfit(left_x, left_y, 1) if left_x else None
    right = np.polyfit(right_x, right_y, 1) if right_x else None

    
    if left is not None and right is not None:
        a = (left[0] + right[0]) / 2
        b = (left[1] + right[1]) / 2
    elif left is not None:
        a = left[0]
        b = left[1] - (lane_width / 2) * np.sqrt(1 + a**2)
    elif right is not None:
        a = right[0]
        b = right[1] + (lane_width / 2) * np.sqrt(1 + a**2)
    else:
        return None

    return a, b


def steering_error(center, lookahead):
    """Angle (rad) from the robot's heading to the point on the lane centre line
    at x = lookahead:   atan2(a*lookahead + b, lookahead).
    Positive = the point is to the robot's left."""
    # TODO
    a, b = center
    y = a * lookahead + b
    return float(np.arctan2(y, lookahead))


def plan_speed(dist_remaining, v_max):
    """Speed command for the straight run to the finish line.
    dist_remaining = FINISH_X - odometry x  (metres).
      * dist_remaining <= 0.02  -> 0.0 (stop)
      * otherwise               -> min(v_max, 1.5 * dist_remaining)
    """
    # TODO
    if dist_remaining <= 0.02:
        return 0.0
    return min(v_max, 1.5 * dist_remaining)
