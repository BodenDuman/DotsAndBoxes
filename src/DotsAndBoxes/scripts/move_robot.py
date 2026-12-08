#!/usr/bin/env python3
"""
move_robot.py - draws the robot's Dots and Boxes moves on the paper with the pen.

Per edge:  hover above dot A -> lower onto the paper -> straight line to dot B -> lift.
If the edge completed boxes ("boxes" in the message), a circle is drawn in each one
(the robot's mark; the human draws crosses).
Moves that arrive back to back (robot completed a box and plays again) are drawn one
after another. After the last one the arm goes to the park pose (out of the camera view)
and /robot_done is published once.

Topics:
  Sub: /robot_move  std_msgs/String  JSON {"r1":0,"c1":0,"r2":0,"c2":1, "boxes":[[0,0]]}
  Pub: /robot_done  std_msgs/String  JSON {"edges": [[r1,c1,r2,c2], ...], "failed": [...]}

Usage:
  Test without the game (draws these edges, parks, exits):
    rosrun DotsAndBoxes move_robot.py _test_edges:="[[0,0,0,1],[0,0,1,0]]"
    rosrun DotsAndBoxes move_robot.py _test_edges:="[[1,0,1,1]]" _test_boxes:="[[0,0]]"
  Game mode:
    rosrun DotsAndBoxes move_robot.py

Params:
  ~hover_mm    (30)    travel height of the pen tip above the paper
  ~draw_mm     (0)     pen tip height while drawing (negative = press into the paper)
  ~speed       (0.1)   velocity/accel scaling for travel moves
  ~draw_speed  (0.05)  velocity/accel scaling for lowering, drawing and lifting
  ~circle_mm   (12)    radius of the circle drawn in a completed box
  ~park        ("ready_pen")  SRDF named pose that keeps the arm out of the camera view
  ~max_joint_deg (120) refuse any motion that turns a joint further than this
                       (stops the planner from choosing a far-away arm configuration)
  ~confirm     (true)  ask ENTER in this terminal before each edge / big move
  ~test_edges  ([])    draw these edges and exit
  ~test_boxes  ([])    e.g. "[[0,0]]": also draw circles in these boxes (after the edges)
"""

import json
import math
import os
import queue
import sys

# rosrun may start this through a catkin wrapper in devel/, so add our scripts/ folder
# to the import path to find board_frame.py and calib_common.py.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import moveit_commander
import rospy
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for tf2 transforms)
import tf2_ros
from std_msgs.msg import String

from board_frame import BoardFrame
from calib_common import DEFAULT_CONFIG


def ask(prompt):
    """True = go. Needs a terminal (rosrun); with no terminal it never says go."""
    try:
        return input(prompt + "  [ENTER=go  s=skip] > ").strip().lower() == ""
    except EOFError:
        rospy.logerr("No terminal to confirm in - NOT moving. Use rosrun, or _confirm:=false.")
        return False


class MoveRobot:
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node("move_robot")

        self.board = BoardFrame(rospy.get_param("~config_dir", DEFAULT_CONFIG))
        self.hover = rospy.get_param("~hover_mm", 30) / 1000.0
        self.draw = rospy.get_param("~draw_mm", 0) / 1000.0
        self.speed = rospy.get_param("~speed", 0.1)
        self.draw_speed = rospy.get_param("~draw_speed", 0.05)
        self.circle_r = rospy.get_param("~circle_mm", 12) / 1000.0
        self.park_name = rospy.get_param("~park", "ready_pen")
        self.confirm = rospy.get_param("~confirm", True)
        self.max_turn = math.radians(rospy.get_param("~max_joint_deg", 120))
        if self.draw > 0.005:
            rospy.logwarn("draw_mm=%.1f: the pen will not touch the paper.", self.draw * 1000)

        self.group = moveit_commander.MoveGroupCommander("arm")
        self.group.set_end_effector_link(self.board.tool_frame)
        self.group.set_max_velocity_scaling_factor(self.speed)
        self.group.set_max_acceleration_scaling_factor(self.speed)
        self.group.set_planning_time(5.0)
        self.group.set_num_planning_attempts(5)
        self.planning_frame = self.group.get_planning_frame()
        if self.park_name not in self.group.get_named_targets():
            raise ValueError("park pose '%s' is not in the SRDF. Known: %s"
                             % (self.park_name, self.group.get_named_targets()))

        self.tf_buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buf)
        self.tf_static = tf2_ros.StaticTransformBroadcaster()
        self.tf_static.sendTransform(self.board.board_transform(rospy.Time.now()))

        self.at_board = False          # True while the pen is hovering over the board
        self.jobs = queue.Queue()
        self.pub_done = rospy.Publisher("/robot_done", String, queue_size=10)
        rospy.Subscriber("/robot_move", String, self._on_move)

    # ── incoming moves ────────────────────────────────────────────────────────
    def _on_move(self, msg):
        try:
            d = json.loads(msg.data)
            edge = (int(d["r1"]), int(d["c1"]), int(d["r2"]), int(d["c2"]))
            boxes = [(int(b[0]), int(b[1])) for b in d.get("boxes", [])]
        except (KeyError, ValueError, TypeError, IndexError) as exc:
            rospy.logerr("Bad /robot_move message %r: %s", msg.data, exc)
            return
        rospy.loginfo("Queued robot move %s, circles in %s", edge, boxes)
        self.jobs.put((edge, boxes))

    def valid(self, edge):
        r1, c1, r2, c2 = edge
        if abs(r1 - r2) + abs(c1 - c2) != 1:
            rospy.logerr("Edge %s does not join two neighbouring dots.", edge)
            return False
        try:
            self.board.dot_tip(r1, c1)
            self.board.dot_tip(r2, c2)
        except ValueError as exc:
            rospy.logerr(str(exc))
            return False
        return True

    # ── motion primitives ─────────────────────────────────────────────────────
    def pose(self, row, col, height):
        ps = self.board.tool_pose(row, col, height)
        return self.tf_buf.transform(ps, self.planning_frame, rospy.Duration(1.0)).pose

    @staticmethod
    def joint_turn(traj):
        """Largest distance (rad) any joint moves away from its start during traj."""
        pts = traj.joint_trajectory.points
        if not pts:
            return 0.0
        start = pts[0].positions
        return max(abs(q - q0) for p in pts for q, q0 in zip(p.positions, start))

    def safe(self, traj, what):
        """Safety check before ANY motion: no joint may swing further than max_joint_deg."""
        turn = self.joint_turn(traj)
        if turn > self.max_turn:
            rospy.logerr("REFUSED %s: a joint would turn %.0f deg (limit %.0f). Not moving.",
                         what, math.degrees(turn), math.degrees(self.max_turn))
            return False
        return True

    def execute(self, traj):
        ok = self.group.execute(traj, wait=True)
        self.group.stop()
        return ok

    def line(self, waypoints, speed):
        """Straight-line move of the pen through the waypoints."""
        traj, fraction = self.group.compute_cartesian_path(waypoints, 0.005)
        if fraction < 0.999:
            rospy.logwarn("Straight-line path only %.0f%% feasible.", fraction * 100)
            return False
        if not self.safe(traj, "straight line"):
            return False
        traj = self.group.retime_trajectory(self.group.get_current_state(), traj,
                                            velocity_scaling_factor=speed,
                                            acceleration_scaling_factor=speed)
        return self.execute(traj)

    def plan_and_go(self, what, tries=3):
        """Plan to the joint target already set; replan if the plan swings a joint too far."""
        for i in range(tries):
            ok, traj, _, _ = self.group.plan()
            if not ok:
                rospy.logwarn("Planning to %s failed (try %d/%d).", what, i + 1, tries)
                continue
            if not self.safe(traj, "plan to %s (try %d/%d)" % (what, i + 1, tries)):
                continue
            if self.confirm and not ask("  Plan to %s shown in RViz. Execute?" % what):
                return False
            return self.execute(traj)
        rospy.logerr("No safe plan to %s.", what)
        return False

    def travel_to(self, target):
        """Go to a hover pose: straight across the board if already there, else plan.

        For planning, the target pose is first turned into joint angles with the arm's
        CURRENT joints as the starting guess, so the nearest arm configuration is used
        (not e.g. wrist 3 at -350 deg instead of +10 deg)."""
        if self.at_board and self.line([target], self.speed):
            return True
        current = self.group.get_current_joint_values()
        for i in range(3):
            self.group.set_joint_value_target(current)          # IK seed = where we are now
            try:
                self.group.set_joint_value_target(target, self.board.tool_frame, False)
            except moveit_commander.MoveItCommanderException as exc:
                rospy.logwarn("No IK solution for hover (try %d/3): %s", i + 1, exc)
                continue
            goal = self.group.get_joint_value_target()
            turn = max(abs(g - c) for g, c in zip(goal, current))
            if turn <= self.max_turn:
                return self.plan_and_go("hover")
            rospy.logwarn("IK picked a far configuration (%.0f deg away) - retrying.",
                          math.degrees(turn))
        rospy.logerr("No nearby arm configuration for the hover pose.")
        return False

    def park(self):
        self.group.set_named_target(self.park_name)
        if self.plan_and_go("park '%s'" % self.park_name):
            self.at_board = False
            return True
        rospy.logerr("Could not park - the arm may block the camera view!")
        return False

    # ── drawing ───────────────────────────────────────────────────────────────
    def draw_edge(self, edge):
        r1, c1, r2, c2 = edge
        if not self.valid(edge):
            return False
        if self.confirm and not ask("Draw edge (%d,%d)-(%d,%d)?" % edge):
            return False

        if not self.travel_to(self.pose(r1, c1, self.hover)):
            return False
        self.at_board = True

        if not self.line([self.pose(r1, c1, self.draw)], self.draw_speed):
            return False
        ok = self.line([self.pose(r2, c2, self.draw)], self.draw_speed)
        lift_at = (r2, c2) if ok else (r1, c1)
        if not self.line([self.pose(lift_at[0], lift_at[1], self.hover)], self.draw_speed):
            rospy.logerr("Lift failed - pen may still be on the paper!")
            self.at_board = False      # force a full plan next time
        return ok

    def draw_circle(self, box):
        """Circle (robot's mark) in the middle of box (row, col)."""
        r, c = box
        if not (0 <= r < self.board.rows and 0 <= c < self.board.cols):
            rospy.logerr("Box %s is outside the board.", box)
            return False
        if self.confirm and not ask("Draw a circle in box (%d,%d)?" % box):
            return False
        spacing = (abs(self.board.col_step @ self.board.col_step) ** 0.5
                   + abs(self.board.row_step @ self.board.row_step) ** 0.5) / 2
        rad = self.circle_r / spacing                  # radius in dot units
        cr, cc = r + 0.5, c + 0.5

        def at(angle, height):
            return self.pose(cr + rad * math.sin(angle), cc + rad * math.cos(angle), height)

        if not self.travel_to(at(0.0, self.hover)):
            return False
        self.at_board = True
        if not self.line([at(0.0, self.draw)], self.draw_speed):
            return False
        n = 36                                           # 10 degree steps, 20 deg overlap
        ok = self.line([at(2 * math.pi * i / n, self.draw) for i in range(1, n + 3)],
                       self.draw_speed)
        last = 2 * math.pi * (n + 2) / n if ok else 0.0
        if not self.line([at(last, self.hover)], self.draw_speed):
            rospy.logerr("Lift failed - pen may still be on the paper!")
            self.at_board = False
        return ok

    def draw_batch(self, first_job):
        done, failed, failed_boxes = [], [], []
        job = first_job
        while job is not None and not rospy.is_shutdown():
            edge, boxes = job
            (done if self.draw_edge(edge) else failed).append(edge)
            for box in boxes:
                if not self.draw_circle(box):
                    failed_boxes.append(box)
            try:                       # robot scored a box -> more moves follow at once
                job = self.jobs.get(timeout=1.0)
            except queue.Empty:
                job = None

        self.park()
        todo = (["edge (%d,%d)-(%d,%d)" % e for e in failed]
                + ["a circle in box (%d,%d)" % b for b in failed_boxes])
        for item in todo:
            rospy.logerr("%s was NOT drawn - draw it by hand.", item)
            try:
                input("  Draw %s by hand, then ENTER > " % item)
            except EOFError:
                rospy.sleep(15.0)
        self.pub_done.publish(json.dumps({"edges": [list(e) for e in done + failed],
                                          "failed": [list(e) for e in failed]}))
        rospy.loginfo("Robot done: drew %d edge(s), %d by hand.", len(done), len(failed))

    def run(self):
        print("\nPen hover %.0f mm, draw %.1f mm, speed %.0f%% / draw %.0f%%, park '%s'"
              % (self.hover * 1000, self.draw * 1000, self.speed * 100,
                 self.draw_speed * 100, self.park_name))
        print("Keep a hand on the emergency stop.\n")

        # _test_edges:=... stays on the parameter server after the node exits, so delete
        # it at once - otherwise the next (game) start would draw the old test edges.
        test = rospy.get_param("~test_edges", [])
        if rospy.has_param("~test_edges"):
            rospy.delete_param("~test_edges")
        test_boxes = [tuple(b) for b in rospy.get_param("~test_boxes", [])]
        if rospy.has_param("~test_boxes"):
            rospy.delete_param("~test_boxes")
        if test or test_boxes:
            jobs = [(tuple(e), []) for e in test]
            if test_boxes:                 # circles are drawn after the last test edge
                if jobs:
                    jobs[-1] = (jobs[-1][0], test_boxes)
                else:
                    rospy.logerr("_test_boxes needs at least one _test_edges entry.")
                    jobs = []
            for j in jobs[1:]:
                self.jobs.put(j)
            if jobs:
                self.draw_batch(jobs[0])
        else:
            rospy.loginfo("Waiting for /robot_move ...")
            while not rospy.is_shutdown():
                try:
                    edge = self.jobs.get(timeout=0.2)
                except queue.Empty:
                    continue
                self.draw_batch(edge)
        moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    MoveRobot().run()
