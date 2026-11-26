"""
Board geometry from config/board_frame.yaml (written by calibrate_board.py).

Converts a dot (row, col) into the arm_tool0 pose that puts the PEN TIP on that dot,
using the taught pen orientation and the tip offset from the calibration.
"""

import numpy as np
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf.transformations import quaternion_from_matrix, quaternion_matrix

from calib_common import DEFAULT_CONFIG, load_yaml


def average_quaternion(quats):
    q0 = np.array(quats[0], dtype=np.float64)
    acc = np.zeros(4)
    for q in quats:
        q = np.array(q, dtype=np.float64)
        acc += q if np.dot(q, q0) >= 0 else -q     # q and -q are the same rotation
    return acc / np.linalg.norm(acc)


class BoardFrame:
    def __init__(self, config_dir=DEFAULT_CONFIG):
        d = load_yaml(config_dir, "board_frame.yaml")
        self.base_frame = d["base_frame"]
        self.tool_frame = d["tool_frame"]
        self.rows, self.cols = d["rows"], d["cols"]
        self.origin = np.array(d["origin"])
        self.col_step = np.array(d["col_step"])
        self.row_step = np.array(d["row_step"])
        self.normal = np.array(d["normal"])
        self.tip_offset = np.array(d["tip_offset"])

        # Drawing orientation = mean of the orientations used while touching the dots.
        self.pen_quat = average_quaternion([p["tool_quat"] for p in d["taught_points"]])
        self.pen_R = quaternion_matrix(self.pen_quat)[:3, :3]

    def dot_tip(self, row, col, height=0.0):
        """Pen tip position for dot (row, col), `height` metres above the paper."""
        if not (0 <= row <= self.rows and 0 <= col <= self.cols):
            raise ValueError("dot (%s, %s) is outside the %dx%d dot grid"
                             % (row, col, self.rows + 1, self.cols + 1))
        return self.origin + col * self.col_step + row * self.row_step + height * self.normal

    def tool_pose(self, row, col, height=0.0):
        """arm_tool0 pose (in the base frame) that puts the pen tip on / above the dot."""
        flange = self.dot_tip(row, col, height) - self.pen_R @ self.tip_offset
        ps = PoseStamped()
        ps.header.frame_id = self.base_frame
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = flange
        (ps.pose.orientation.x, ps.pose.orientation.y,
         ps.pose.orientation.z, ps.pose.orientation.w) = self.pen_quat
        return ps

    def board_transform(self, stamp):
        """TF 'board' at dot (0,0): x along columns, y along rows, z = board normal."""
        x = self.col_step / np.linalg.norm(self.col_step)
        z = self.normal
        y = np.cross(z, x)
        M = np.eye(4)
        M[:3, :3] = np.column_stack([x, y, z])
        q = quaternion_from_matrix(M)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.base_frame
        t.child_frame_id = "board"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = self.origin
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        return t
