"""Helpers PROVIDED to students (do not edit)."""
import numpy as np


def wrap_angle(a):
    """Wrap an angle (or array) to [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def project_point(K, T_frame_cam, p_frame):
    """Project a 3D point given in some frame to pixel (u, v), where
    T_frame_cam is the camera pose expressed in that frame."""
    pc = (np.linalg.inv(T_frame_cam) @ np.append(np.asarray(p_frame, float), 1.0))[:3]
    uvw = K @ pc
    return uvw[:2] / uvw[2]
