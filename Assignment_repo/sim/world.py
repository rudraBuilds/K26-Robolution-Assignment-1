"""PyBullet world for Assignment 1: a differential-drive robot in a straight
lane.  PROVIDED to students - do not edit.

Frames (right-handed, metres, radians):
  world : x along the lane, y to the LEFT, z up, floor at z = 0.
          Lane lines are at y = +/- LANE_WIDTH/2 (white, LINE_W wide).
          A green finish stripe lies across the lane at x = FINISH_X.
  base  : the robot "footprint" frame: origin on the floor directly below the
          wheel axle centre, x forward, y left, z up.  A pose (x, y, theta)
          is the base frame expressed in the world (theta = heading from +x,
          counter-clockwise positive).
  camera: OpenCV convention (x right, y down, z forward), mounted on the robot.
          T_BASE_CAM is the camera pose in the base frame.  Pixel (u, v) =
          (column, row), origin at the image's top-left.

Wheels: rotating a wheel with positive angle drives the robot FORWARD.
"""
import math
import os
import tempfile

import numpy as np
import pybullet as pb
from pybullet_utils import bullet_client

# ---- constants students may read -------------------------------------------
R_WHEEL = 0.04               # wheel radius
TRACK = 0.16                 # distance between the two wheels
LANE_WIDTH = 0.5             # distance between the centres of the 2 lane lines
LINE_W = 0.04                # width of a lane line
FINISH_X = 6.0               # finish stripe position along the lane
V_MAX = 0.5                  # cruising speed (m/s)
LOOKAHEAD = 0.6              # steering look-ahead distance (m)
DT = 1.0 / 240.0             # physics step
CTRL_DIV = 4
CTRL_DT = CTRL_DIV * DT      # wheel-PID / odometry period  (60 Hz)
VISION_DIV = 4
VISION_DT = VISION_DIV * CTRL_DT   # camera / steering period (15 Hz)
TORQUE_LIMIT = 0.1           # N*m per wheel
ENC_TICKS = 360              # encoder ticks per wheel revolution

IMG_W, IMG_H = 320, 240
CAM_FOV = 70.0               # vertical field of view (deg)
CAM_POS = (0.07, 0.0, 0.20)  # camera position in the base frame
CAM_PITCH = math.radians(35.0)   # tilted down by 35 degrees

_f = (IMG_H / 2) / math.tan(math.radians(CAM_FOV) / 2)
K = np.array([[_f, 0, IMG_W / 2], [0, _f, IMG_H / 2], [0, 0, 1.0]])
_cp, _sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
_X, _Y, _Z = np.array([0, -1.0, 0]), np.array([-_sp, 0, -_cp]), np.array([_cp, 0, -_sp])
T_BASE_CAM = np.eye(4)
T_BASE_CAM[:3, :3] = np.stack([_X, _Y, _Z], axis=1)
T_BASE_CAM[:3, 3] = CAM_POS

_AXLE_Z = R_WHEEL


def _urdf():
    def caster(name, x):
        return f"""
  <link name="{name}">
    <contact><lateral_friction value="0.0"/></contact>
    <inertial><mass value="0.02"/><inertia ixx="1e-6" iyy="1e-6" izz="1e-6" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><sphere radius="0.015"/></geometry></collision>
    <visual><geometry><sphere radius="0.015"/></geometry><material name="mc_{name}"><color rgba="0.7 0.7 0.7 1"/></material></visual>
  </link>
  <joint name="{name}_j" type="fixed"><parent link="chassis"/><child link="{name}"/>
    <origin xyz="{x} 0 {0.015 - _AXLE_Z}"/></joint>"""

    def wheel(name, y):
        return f"""
  <link name="{name}">
    <contact><lateral_friction value="1.0"/></contact>
    <inertial><mass value="0.15"/><inertia ixx="6.5e-5" iyy="1.2e-4" izz="6.5e-5" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="{R_WHEEL / 1.021}" length="0.02"/></geometry></collision>
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="{R_WHEEL}" length="0.02"/></geometry>
      <material name="mw_{name}"><color rgba="0.05 0.05 0.05 1"/></material></visual>
  </link>
  <joint name="{name}_joint" type="continuous"><parent link="chassis"/><child link="{name}"/>
    <origin xyz="0 {y} 0"/><axis xyz="0 1 0"/><dynamics damping="0.0005" friction="0.0"/></joint>"""

    return f"""<?xml version="1.0"?>
<robot name="diffbot">
  <link name="chassis">
    <inertial><mass value="1.2"/><inertia ixx="0.0025" iyy="0.0045" izz="0.0065" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><box size="0.20 0.12 0.05"/></geometry></collision>
    <visual><geometry><box size="0.20 0.12 0.05"/></geometry>
      <material name="mchassis"><color rgba="0.9 0.2 0.1 1"/></material></visual>
    <visual><origin xyz="0.07 0 0.04"/><geometry><box size="0.03 0.04 0.03"/></geometry>
      <material name="mcam"><color rgba="0.1 0.1 0.9 1"/></material></visual>
  </link>
  {wheel("wheel_l", TRACK / 2 / 1.04)}
  {wheel("wheel_r", -TRACK / 2 / 1.04)}
  {caster("caster_f", 0.09)}
  {caster("caster_r", -0.09)}
</robot>
"""


class World:
    def __init__(self, gui=False, seed=0, noise_sigma=5.0, speed_noise=0.1):
        self.rng = np.random.default_rng(seed)
        self._tau = np.zeros(2)
        self.noise_sigma, self.speed_noise = noise_sigma, speed_noise
        self.p = bullet_client.BulletClient(pb.GUI if gui else pb.DIRECT)
        p = self.p
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(DT)
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.resetDebugVisualizerCamera(1.6, 90, -35, [1.0, 0, 0])

        # floor, lane lines, finish stripe
        half = [20, 20, 0.01]
        floor = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=half),
                                  p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=[0.3, 0.3, 0.3, 1]),
                                  [0, 0, -0.01])
        p.changeDynamics(floor, -1, lateralFriction=1.0)
        x0, x1 = -1.5, 9.0
        for sgn in (+1, -1):
            h = [(x1 - x0) / 2, LINE_W / 2, 0.0005]
            p.createMultiBody(0, -1, p.createVisualShape(p.GEOM_BOX, halfExtents=h, rgbaColor=[1, 1, 1, 1]),
                              [(x0 + x1) / 2, sgn * LANE_WIDTH / 2, 0.0005])
        h = [0.03, LANE_WIDTH / 2 + 0.1, 0.0005]
        p.createMultiBody(0, -1, p.createVisualShape(p.GEOM_BOX, halfExtents=h, rgbaColor=[0.1, 0.8, 0.2, 1]),
                          [FINISH_X, 0, 0.0005])

        # robot (random start offset so that steering is actually needed)
        path = os.path.join(tempfile.gettempdir(), "k26_diffbot.urdf")
        with open(path, "w") as f:
            f.write(_urdf())
        y0 = self.rng.uniform(-0.10, 0.10)
        yaw0 = math.radians(self.rng.uniform(-8, 8))
        self.robot = p.loadURDF(path, [0, y0, _AXLE_Z], p.getQuaternionFromEuler([0, 0, yaw0]))
        names = {p.getJointInfo(self.robot, j)[1].decode(): j for j in range(p.getNumJoints(self.robot))}
        self.wheels = [names["wheel_l_joint"], names["wheel_r_joint"]]
        for j in self.wheels:
            p.setJointMotorControl2(self.robot, j, p.VELOCITY_CONTROL, force=0)
            p.changeDynamics(self.robot, j, lateralFriction=1.0)
        for _ in range(60):          # let the robot settle on the floor
            p.stepSimulation()

    # ---------------------------------------------------------- sensors --
    def true_pose(self):
        """Ground-truth (x, y, theta) of the base frame.  For the mission loop
        and grading only - the robot itself must use odometry."""
        pos, orn = self.p.getBasePositionAndOrientation(self.robot)
        yaw = self.p.getEulerFromQuaternion(orn)[2]
        return np.array([pos[0], pos[1], yaw])

    def get_encoders(self):
        """Wheel angles [left, right] in rad, quantised to ENC_TICKS per rev."""
        q = np.array([s[0] for s in self.p.getJointStates(self.robot, self.wheels)])
        step = 2 * math.pi / ENC_TICKS
        return np.round(q / step) * step

    def get_wheel_speeds(self):
        """Measured wheel angular speeds [left, right] in rad/s (noisy)."""
        w = np.array([s[1] for s in self.p.getJointStates(self.robot, self.wheels)])
        return w + self.rng.normal(0, self.speed_noise, 2)

    def get_camera_image(self):
        """(H, W, 3) uint8 RGB image from the robot's camera."""
        p = self.p
        pos, orn = p.getBasePositionAndOrientation(self.robot)
        R = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        eye = np.array(pos) + R @ (np.array(CAM_POS) - np.array([0, 0, _AXLE_Z]))
        fwd, up = R @ T_BASE_CAM[:3, 2], R @ (-T_BASE_CAM[:3, 1])
        view = p.computeViewMatrix(eye.tolist(), (eye + fwd).tolist(), up.tolist())
        proj = p.computeProjectionMatrixFOV(CAM_FOV, IMG_W / IMG_H, 0.03, 40.0)
        _, _, rgba, _, _ = p.getCameraImage(IMG_W, IMG_H, viewMatrix=view, projectionMatrix=proj,
                                            renderer=p.ER_TINY_RENDERER)
        img = np.asarray(rgba, dtype=np.uint8).reshape(IMG_H, IMG_W, 4)[:, :, :3].astype(np.float32)
        img += self.rng.normal(0.0, self.noise_sigma, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)

    # --------------------------------------------------------- actuators --
    def apply_wheel_torques(self, tau):
        """Set the motor torques [left, right] (N*m).  They are held (zero-order
        hold) until you call this again."""
        self._tau = np.clip(np.asarray(tau, dtype=float), -TORQUE_LIMIT, TORQUE_LIMIT)

    def step(self):
        self.p.setJointMotorControlArray(self.robot, self.wheels, self.p.TORQUE_CONTROL,
                                         forces=self._tau.tolist())
        self.p.stepSimulation()

    def close(self):
        self.p.disconnect()
