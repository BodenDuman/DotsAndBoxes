#!/usr/bin/env python3
"""
game_node.py — Dots and Boxes game state + Minimax AI (ROS node).

Board: 4x4 boxes (5x5 dots), 40 edges total.

Turn flow:  human draws -> vision_node /human_move -> robot thinks -> /robot_move (one
message per edge, several if the robot completes boxes) -> move_robot draws them ->
/robot_done -> turn goes back to the human. /game_state "turn" is the single source of
truth for whose turn it is ("human", "robot", "over"); vision only looks while "human".

Topics:
  Sub: /human_move  std_msgs/String  JSON {"r1":0,"c1":0,"r2":0,"c2":1}
  Sub: /robot_done  std_msgs/String  (from move_robot)
  Pub: /robot_move  std_msgs/String  JSON {"r1":0,"c1":0,"r2":0,"c2":1}
  Pub: /game_state  std_msgs/String  JSON full board state (latched)

Params:
  ~max_depth  (int, default 10)    deepest Minimax search
  ~think_s    (float, default 3.0) time budget per robot move (iterative deepening)
"""

import json
import time

import rospy
from std_msgs.msg import String

# ── Board constants ──────────────────────────────────────────────────────────

ROWS, COLS = 4, 4   # 4x4 grid of boxes → 5x5 dots

def _make_all_edges():
    edges = []
    for r in range(ROWS + 1):          # horizontal edges
        for c in range(COLS):
            edges.append((r, c, r, c + 1))
    for r in range(ROWS):              # vertical edges
        for c in range(COLS + 1):
            edges.append((r, c, r + 1, c))
    return tuple(edges)

ALL_EDGES = _make_all_edges()          # 40 edges in fixed order

BOX_EDGES = {
    (r, c): [
        (r,     c,     r,     c + 1),  # top
        (r + 1, c,     r + 1, c + 1),  # bottom
        (r,     c,     r + 1, c    ),  # left
        (r,     c + 1, r + 1, c + 1),  # right
    ]
    for r in range(ROWS) for c in range(COLS)
}

# ── Board utilities ──────────────────────────────────────────────────────────

def count_new_boxes(edge, claimed_after):
    """Count boxes completed by this edge. claimed_after must already include edge."""
    r1, c1, r2, c2 = edge
    total = 0
    if r1 == r2:                           # horizontal edge
        candidates = [(r1 - 1, c1), (r1, c1)]
    else:                                  # vertical edge
        candidates = [(r1, c1 - 1), (r1, c1)]
    for br, bc in candidates:
        if 0 <= br < ROWS and 0 <= bc < COLS:
            if all(e in claimed_after for e in BOX_EDGES[(br, bc)]):
                total += 1
    return total


def _order_moves(available, claimed):
    """Put box-completing moves first to improve alpha-beta pruning."""
    completers, others = [], []
    for edge in available:
        if count_new_boxes(edge, claimed | {edge}) > 0:
            completers.append(edge)
        else:
            others.append(edge)
    return completers + others


def edge_from_dict(d):
    return (d["r1"], d["c1"], d["r2"], d["c2"])


def edge_to_dict(e):
    return {"r1": e[0], "c1": e[1], "r2": e[2], "c2": e[3]}

# ── Minimax with alpha-beta pruning ──────────────────────────────────────────

class _Timeout(Exception):
    pass


_deadline = [float("inf")]


def _minimax(claimed, r_score, h_score, is_robot, alpha, beta, depth, max_depth):
    if time.monotonic() > _deadline[0]:
        raise _Timeout()
    available = [e for e in ALL_EDGES if e not in claimed]
    if not available or depth >= max_depth:
        return r_score - h_score

    available = _order_moves(available, claimed)

    if is_robot:
        best = -float("inf")
        for edge in available:
            nc = claimed | {edge}
            nb = count_new_boxes(edge, nc)
            next_is_robot = bool(nb)           # robot goes again if it scored
            score = _minimax(nc, r_score + nb, h_score,
                             next_is_robot, alpha, beta, depth + 1, max_depth)
            best = max(best, score)
            alpha = max(alpha, best)
            if beta <= alpha:
                break
        return best
    else:
        best = float("inf")
        for edge in available:
            nc = claimed | {edge}
            nb = count_new_boxes(edge, nc)
            next_is_robot = not bool(nb)       # human goes again if it scored
            score = _minimax(nc, r_score, h_score + nb,
                             next_is_robot, alpha, beta, depth + 1, max_depth)
            best = min(best, score)
            beta = min(beta, best)
            if beta <= alpha:
                break
        return best


def _best_at_depth(claimed, r_score, h_score, max_depth):
    available = _order_moves(
        [e for e in ALL_EDGES if e not in claimed], claimed
    )
    best_val  = -float("inf")
    best_edge = available[0]

    for edge in available:
        nc = claimed | {edge}
        nb = count_new_boxes(edge, nc)
        next_is_robot = bool(nb)
        val = _minimax(nc, r_score + nb, h_score, next_is_robot,
                       -float("inf"), float("inf"), 1, max_depth)
        if val > best_val:
            best_val  = val
            best_edge = edge

    return best_edge


def best_move(claimed, r_score, h_score, max_depth=10, think_s=3.0):
    """Best edge for the robot: search depth 1, 2, 3, ... until the time budget is
    used up, and keep the answer of the deepest search that finished."""
    remaining = len(ALL_EDGES) - len(claimed)
    best_edge, reached = None, 0
    _deadline[0] = time.monotonic() + think_s
    try:
        for depth in range(1, min(max_depth, remaining) + 1):
            best_edge = _best_at_depth(claimed, r_score, h_score, depth)
            reached = depth
    except _Timeout:
        pass
    finally:
        _deadline[0] = float("inf")
    return best_edge, reached

# ── Game state ────────────────────────────────────────────────────────────────

class GameState:
    def __init__(self):
        self.claimed = set()
        self.r_edges = set()
        self.h_edges = set()
        self.r_score = 0
        self.h_score = 0

    def apply(self, edge, is_robot):
        """
        Apply a move. Returns number of boxes completed (-1 if invalid move).
        Caller uses return value: 0 = turn passes, >0 = same player goes again.
        """
        if edge in self.claimed:
            return -1
        self.claimed.add(edge)
        nb = count_new_boxes(edge, self.claimed)
        if is_robot:
            self.r_edges.add(edge)
            self.r_score += nb
        else:
            self.h_edges.add(edge)
            self.h_score += nb
        return nb

    def is_over(self):
        return len(self.claimed) == len(ALL_EDGES)

    def winner(self):
        if self.r_score > self.h_score:
            return "robot"
        if self.h_score > self.r_score:
            return "human"
        return "draw"

    def to_dict(self, turn):
        return {
            "turn":      turn,
            "r_score":   self.r_score,
            "h_score":   self.h_score,
            "r_edges":   [list(e) for e in self.r_edges],
            "h_edges":   [list(e) for e in self.h_edges],
            "game_over": self.is_over(),
            "winner":    self.winner() if self.is_over() else None,
        }

# ── ROS node ─────────────────────────────────────────────────────────────────

class GameLogicNode:
    def __init__(self):
        rospy.init_node("game_logic_node")
        self.state     = GameState()
        self.turn      = "human"           # human always goes first
        self.max_depth = rospy.get_param("~max_depth", 10)
        self.think_s   = rospy.get_param("~think_s", 3.0)

        self.pub_move  = rospy.Publisher("/robot_move", String, queue_size=10)
        self.pub_state = rospy.Publisher("/game_state", String, queue_size=10, latch=True)
        rospy.Subscriber("/human_move", String, self._on_human_move)
        rospy.Subscriber("/robot_done", String, self._on_robot_done)

        rospy.loginfo("Board: %dx%d boxes, max_depth=%d, think %.1f s",
                      ROWS, COLS, self.max_depth, self.think_s)
        rospy.sleep(0.5)                   # let subscribers connect
        self._publish_state()
        rospy.loginfo("Game ready - human goes first.")

    def _publish_state(self):
        self.pub_state.publish(json.dumps(self.state.to_dict(self.turn)))

    def _announce_end(self):
        rospy.loginfo("Game over — winner: %s  (robot %d vs human %d)",
                      self.state.winner(), self.state.r_score, self.state.h_score)

    def _do_robot_turn(self):
        """Plays until the robot stops scoring. Turn stays 'robot' until /robot_done."""
        while True:
            t = time.monotonic()
            edge, depth = best_move(frozenset(self.state.claimed),
                                    self.state.r_score, self.state.h_score,
                                    self.max_depth, self.think_s)
            nb = self.state.apply(edge, is_robot=True)
            rospy.loginfo("Robot plays %s  (boxes: %d, depth %d, %.1f s)",
                          edge_to_dict(edge), nb, depth, time.monotonic() - t)
            self.pub_move.publish(json.dumps(edge_to_dict(edge)))
            if nb == 0 or self.state.is_over():
                break
        self._publish_state()              # turn == "robot" while it draws

    def _on_robot_done(self, msg):
        if self.turn != "robot":
            rospy.logwarn("Got /robot_done but it is not the robot's turn - ignored.")
            return
        if self.state.is_over():
            self.turn = "over"
            self._announce_end()
        else:
            self.turn = "human"
            rospy.loginfo("Robot finished drawing - human's turn.")
        self._publish_state()

    def _on_human_move(self, msg):
        if self.turn != "human":
            rospy.logwarn("Ignoring human move — it is not the human's turn (%s).", self.turn)
            self._publish_state()
            return

        try:
            edge = edge_from_dict(json.loads(msg.data))
        except (KeyError, ValueError) as exc:
            rospy.logerr("Bad /human_move message: %s", exc)
            self._publish_state()
            return

        nb = self.state.apply(edge, is_robot=False)
        if nb == -1:
            rospy.logwarn("Edge %s is already claimed.", edge)
            self._publish_state()
            return
        rospy.loginfo("Human plays %s  (boxes: %d)", edge_to_dict(edge), nb)

        if self.state.is_over():
            self.turn = "over"
            self._publish_state()
            self._announce_end()
            return

        if nb > 0:
            rospy.loginfo("Human completed a box — play again!")
            self._publish_state()          # still "human": vision keeps watching
            return

        self.turn = "robot"
        self._publish_state()
        self._do_robot_turn()

    def spin(self):
        rospy.spin()


if __name__ == "__main__":
    GameLogicNode().spin()
