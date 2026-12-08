#!/usr/bin/env python3
"""
vision_node.py - detects the line the human drew on the Dots and Boxes board.

Warps the camera image to the 400px board view (homography), checks every edge for ink,
and publishes the ONE new edge once it has been stable for ~stable_s seconds
(a hand over the board flickers / looks like many edges, so it is ignored).

Turn handling comes from game_node: detection runs only while /game_state says
turn == "human". All edges in the game state (robot + human) count as already drawn,
so the robot's own lines are never reported as human moves.

Topics:
  Sub: /cam/color/image_raw   sensor_msgs/Image
  Sub: /game_state            std_msgs/String   JSON (from game_node, latched)
  Pub: /human_move            std_msgs/String   JSON {"r1":0,"c1":0,"r2":0,"c2":1}

Params:
  ~config_dir    path to config folder
  ~ink_dist      (50)   colour difference from the paper that counts as ink
                         (any marker colour; paper vs empty edge ~15, pink marker ~100)
  ~min_fraction  (0.7)  share of samples along an edge that must be ink
  ~stable_s      (1.0)  how long a new edge must stay unchanged before it counts
  ~settle_s      (1.5)  pause after the turn switches to the human
  ~blob_px       (15)   anything thicker than this (hand, marker, shadow) over the
                         board pauses detection; lines/dots/X/O are ~5-10 px thick
  ~debug         (False) show the board view window
"""

import itertools
import json
import os
import threading

import cv2
import numpy as np
import rospy
import yaml
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

# ── Board constants ──────────────────────────────────────────────────────────

ROWS, COLS = 4, 4                       # 4x4 boxes -> 5x5 dots
BOARD_PX = 400                          # warped board image size in pixels
MARGIN = 50                             # pixels from edge to first dot
SPACING = (BOARD_PX - 2 * MARGIN) // COLS   # 75 px


def dot_px(row, col):
    return (MARGIN + col * SPACING, MARGIN + row * SPACING)


def all_edges():
    edges = []
    for r in range(ROWS + 1):           # horizontal
        for c in range(COLS):
            edges.append((r, c, r, c + 1))
    for r in range(ROWS):               # vertical
        for c in range(COLS + 1):
            edges.append((r, c, r + 1, c))
    return edges


ALL_EDGES = all_edges()


def completes_box(edge, claimed):
    """True if `edge` closes a box. `claimed` must already contain `edge`."""
    r1, c1, r2, c2 = edge
    boxes = [(r1 - 1, c1), (r1, c1)] if r1 == r2 else [(r1, c1 - 1), (r1, c1)]
    for r, c in boxes:
        if 0 <= r < ROWS and 0 <= c < COLS and all(e in claimed for e in [
                (r, c, r, c + 1), (r + 1, c, r + 1, c + 1),
                (r, c, r + 1, c), (r, c + 1, r + 1, c + 1)]):
            return True
    return False


def chain_order(new, known, max_len=4):
    """Several new lines seen at once: the human completed boxes and kept playing
    before vision caught each line. Return an order in which every line except the
    last completes a box (a legal sequence of turns), or None if there is none."""
    if len(new) > max_len:
        return None
    for order in itertools.permutations(sorted(new)):
        claimed = set(known)
        for i, e in enumerate(order):
            claimed.add(e)
            if i < len(order) - 1 and not completes_box(e, claimed):
                break
        else:
            return list(order)
    return None


def load_homography(config_dir):
    with open(os.path.join(config_dir, "homography.yaml")) as f:
        data = yaml.safe_load(f)
    return np.array(data["homography_matrix"]["data"], dtype=np.float64).reshape(3, 3)

# ── Edge detection ────────────────────────────────────────────────────────────


def ink_map(warped_bgr):
    """Per-pixel colour distance from the paper colour (median of the board image).
    Works for any ink colour: black, blue, red, green all differ from white paper."""
    img = cv2.GaussianBlur(warped_bgr, (5, 5), 0).astype(np.float32)
    paper = np.median(img.reshape(-1, 3), axis=0)
    return np.linalg.norm(img - paper, axis=2)


def ink_fraction(dist, edge, ink_dist, band=4, n_samples=12):
    """Share of sample points along the edge that have ink nearby.

    Samples only the middle 20-80% (the dots themselves are dark) and looks
    +-band px sideways, so a line drawn slightly off the dot centres still counts.
    """
    r1, c1, r2, c2 = edge
    p1 = np.array(dot_px(r1, c1), float)
    p2 = np.array(dot_px(r2, c2), float)
    d = p2 - p1
    side = np.array([-d[1], d[0]]) / np.linalg.norm(d)
    offsets = np.arange(-band, band + 1)[:, None] * side
    h, w = dist.shape
    hits = 0
    for t in np.linspace(0.2, 0.8, n_samples):
        pts = np.rint(p1 + t * d + offsets).astype(int)
        xs = np.clip(pts[:, 0], 0, w - 1)
        ys = np.clip(pts[:, 1], 0, h - 1)
        if dist[ys, xs].max() > ink_dist:
            hits += 1
    return hits / n_samples


def hand_over_board(dist, ink_dist, blob_px, min_area=150):
    """True if something thick (hand, marker, arm, shadow) is over the dot area.
    Thin marks (lines, dots, crosses, circles) vanish under a blob_px opening."""
    a, b = MARGIN - 15, BOARD_PX - MARGIN + 15
    mask = (dist[a:b, a:b] > ink_dist).astype(np.uint8)
    thick = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((blob_px, blob_px), np.uint8))
    return int(thick.sum()) > min_area


def detect_drawn_edges(dist, ink_dist, min_fraction):
    return {e for e in ALL_EDGES if ink_fraction(dist, e, ink_dist) >= min_fraction}

# ── Debug view ────────────────────────────────────────────────────────────────


def draw_debug(warped, known, current, status):
    vis = warped.copy()
    for e in current:
        r1, c1, r2, c2 = e
        color = (255, 255, 255) if e in known else (0, 0, 255)    # new = red
        cv2.line(vis, dot_px(r1, c1), dot_px(r2, c2), color, 2)
    for e in known - current:                                      # known but not seen
        r1, c1, r2, c2 = e
        cv2.line(vis, dot_px(r1, c1), dot_px(r2, c2), (0, 200, 255), 1)
    for r in range(ROWS + 1):
        for c in range(COLS + 1):
            cv2.circle(vis, dot_px(r, c), 4, (0, 255, 0), -1)
    cv2.rectangle(vis, (0, 0), (BOARD_PX, 22), (0, 0, 0), -1)
    cv2.putText(vis, status, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return vis

# ── ROS node ──────────────────────────────────────────────────────────────────


class VisionNode:
    def __init__(self):
        rospy.init_node("vision_node")
        config_dir = rospy.get_param("~config_dir",
                                     "/home/project26-group6/ros/src/DotsAndBoxes/config")
        self.ink_dist = rospy.get_param("~ink_dist", 50)
        self.min_fraction = rospy.get_param("~min_fraction", 0.7)
        self.stable_s = rospy.get_param("~stable_s", 1.0)
        self.settle_s = rospy.get_param("~settle_s", 1.5)
        self.blob_px = rospy.get_param("~blob_px", 15)
        self.debug = rospy.get_param("~debug", False)

        self.H = load_homography(config_dir)
        self.bridge = CvBridge()
        self.lock = threading.Lock()

        self.known = set()          # edges already on the paper (from the game state)
        self.active = False         # True only during the human's turn
        self.game = {}              # last /game_state
        self.resume_at = rospy.Time(0)
        self.candidate = None       # set of new edges currently seen
        self.candidate_since = None

        self.pub = rospy.Publisher("/human_move", String, queue_size=10)
        rospy.Subscriber("/game_state", String, self._on_game_state)
        rospy.Subscriber("/cam/color/image_raw", Image, self._on_image,
                         queue_size=1, buff_size=2 ** 24)
        rospy.loginfo("Vision ready - waiting for /game_state from game_node.")

    def _on_game_state(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            rospy.logerr("Bad /game_state message")
            return
        with self.lock:
            self.game = s
            for e in s.get("r_edges", []) + s.get("h_edges", []):
                self.known.add(tuple(e))
            was_active = self.active
            self.active = s.get("turn") == "human"
            if self.active and not was_active:
                self.resume_at = rospy.Time.now() + rospy.Duration(self.settle_s)
                self.candidate = None
                rospy.loginfo("Your turn - draw a line. (%d edges on the board)", len(self.known))
            elif not self.active:
                self.candidate = None

    def _on_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logerr_throttle(5, "cv_bridge error: %s", exc)
            return

        # Homography was calibrated on raw (distorted) pixels - do not undistort.
        warped = cv2.warpPerspective(frame, self.H, (BOARD_PX, BOARD_PX))
        dist = ink_map(warped)
        current = detect_drawn_edges(dist, self.ink_dist, self.min_fraction)
        hand = hand_over_board(dist, self.ink_dist, self.blob_px)

        with self.lock:
            status = self._update(current, hand)
            known = set(self.known)

        if self.debug:
            cv2.imshow("Vision", draw_debug(warped, known, current, status))
            cv2.waitKey(1)

    def _update(self, current, hand=False):
        """Turn logic. Returns a status line for the debug window."""
        if not self.active:
            if self.game.get("turn") == "over":
                return "GAME OVER  robot (O) %d : %d you (X)" % (
                    self.game.get("r_score", 0), self.game.get("h_score", 0))
            return "waiting (robot's turn / no game)"
        now = rospy.Time.now()
        if now < self.resume_at:
            return "settling..."

        if hand:                       # never judge while a hand/marker is over the board
            self.candidate = None
            return "hand over the board - waiting"

        new = frozenset(current - self.known)
        if new != self.candidate:
            self.candidate, self.candidate_since = new, now
            return "new: %d" % len(new)
        if not new:
            return "your turn - draw a line"
        if (now - self.candidate_since).to_sec() < self.stable_s:
            return "checking %d new..." % len(new)

        order = [next(iter(new))] if len(new) == 1 else chain_order(new, self.known)
        if order is None:
            rospy.logwarn_throttle(5, "%d new edges seen %s - hand over the board, or more "
                                   "than one line drawn? Waiting.", len(new), sorted(new))
            return "%d new edges - waiting" % len(new)
        if len(order) > 1:
            rospy.loginfo("%d new lines at once - box chain, sending them in order.", len(order))

        for edge in order:             # same topic -> game_node gets them in this order
            data = json.dumps({"r1": edge[0], "c1": edge[1], "r2": edge[2], "c2": edge[3]})
            self.pub.publish(data)
            rospy.loginfo("Human move detected: %s", data)
            self.known.add(edge)
        self.active = False            # wait for game_node's next /game_state
        self.candidate = None
        return "sent move" if len(order) == 1 else "sent %d moves" % len(order)

    def spin(self):
        rospy.spin()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    VisionNode().spin()
