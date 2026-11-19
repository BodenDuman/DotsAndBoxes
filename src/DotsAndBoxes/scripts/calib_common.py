"""Shared helpers for calibrate_tcp.py and calibrate_board.py."""

import os
import threading

import cv2
import numpy as np
import rospy
import tf2_ros
import yaml
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from tf.transformations import quaternion_matrix

ROWS, COLS = 4, 4                      # boxes -> 5x5 dots
BOARD_PX, MARGIN = 400, 50             # must match vision_node.py
SPACING = (BOARD_PX - 2 * MARGIN) // COLS
DEFAULT_CONFIG = "/home/project26-group6/ros/src/DotsAndBoxes/config"

KEY_ENTER = (13, 10, 32)               # Enter / Return / Space
KEY_BACKSPACE = (8, 127)

YELLOW, GREEN, RED, WHITE, ORANGE = (0, 255, 255), (0, 220, 0), (0, 0, 255), (255, 255, 255), (0, 165, 255)


def load_yaml(config_dir, name):
    with open(os.path.join(config_dir, name)) as f:
        return yaml.safe_load(f)


def save_yaml(config_dir, name, data):
    path = os.path.join(config_dir, name)
    with open(path, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return path


def rotation_deg(R1, R2):
    """Angle of the rotation between two rotation matrices."""
    return float(np.degrees(np.arccos(np.clip((np.trace(R1.T @ R2) - 1) / 2, -1.0, 1.0))))


class CalibUI:
    """Robot TF reader + live camera window with the board dots overlaid."""

    def __init__(self, node_name, window):
        rospy.init_node(node_name)
        self.window = window
        self.config_dir = rospy.get_param("~config_dir", DEFAULT_CONFIG)
        self.base_frame = rospy.get_param("~base_frame", "arm_base")
        self.tool_frame = rospy.get_param("~tool_frame", "arm_tool0")

        H = np.array(load_yaml(self.config_dir, "homography.yaml")["homography_matrix"]["data"],
                     dtype=np.float64).reshape(3, 3)
        dots = np.array([(MARGIN + c * SPACING, MARGIN + r * SPACING)
                         for r in range(ROWS + 1) for c in range(COLS + 1)],
                        dtype=np.float32).reshape(-1, 1, 2)
        cam = cv2.perspectiveTransform(dots, np.linalg.inv(H)).reshape(-1, 2)
        self.dot_cam = {(i // (COLS + 1), i % (COLS + 1)): (int(x), int(y))
                        for i, (x, y) in enumerate(cam)}

        self.tf_buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buf)

        self.bridge = CvBridge()
        self.frame = None
        self.lock = threading.Lock()
        rospy.Subscriber(rospy.get_param("~image_topic", "/cam/color/image_raw"),
                         Image, self._on_image, queue_size=1)
        cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)

    def _on_image(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        with self.lock:
            self.frame = img

    def flange(self):
        """(R, p, quat) of the tool frame in the base frame, or None if TF is not available."""
        try:
            t = self.tf_buf.lookup_transform(self.base_frame, self.tool_frame,
                                             rospy.Time(0), rospy.Duration(0.2))
        except tf2_ros.TransformException:
            return None
        p = np.array([t.transform.translation.x, t.transform.translation.y,
                      t.transform.translation.z])
        q = [t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w]
        return quaternion_matrix(q)[:3, :3], p, q

    def show(self, dot_styles, lines):
        """Draw the camera image, styled dots and a text panel; return the pressed key."""
        with self.lock:
            img = None if self.frame is None else self.frame.copy()
        if img is None:
            img = np.zeros((720, 1280, 3), np.uint8)
            cv2.putText(img, "no camera image on /cam/color/image_raw", (300, 400),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, WHITE, 2)

        for rc, center in self.dot_cam.items():
            style = dot_styles.get(rc)
            if style == "target":
                cv2.circle(img, center, 16, YELLOW, 3)
                cv2.putText(img, "TOUCH %s" % (rc,), (center[0] + 18, center[1] - 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, YELLOW, 2)
            elif style == "done":
                cv2.circle(img, center, 8, GREEN, -1)
            else:
                cv2.circle(img, center, 4, RED, -1)

        scale, step = 0.6, 26
        h = 12 + step * len(lines)
        overlay = img.copy()
        cv2.rectangle(overlay, (0, 0), (img.shape[1], h), (0, 0, 0), -1)
        img = cv2.addWeighted(overlay, 0.6, img, 0.4, 0)
        for k, line in enumerate(lines):
            text, color = line if isinstance(line, tuple) else (line, WHITE)
            cv2.putText(img, text, (10, 26 + step * k), cv2.FONT_HERSHEY_SIMPLEX,
                        scale, color, 2)

        cv2.imshow(self.window, img)
        return cv2.waitKey(30) & 0xFF

    def wait_for_key(self, dot_styles, lines):
        while not rospy.is_shutdown():
            if self.show(dot_styles, lines) != 255:
                return

    def close(self):
        cv2.destroyAllWindows()
