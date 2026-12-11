#!/usr/bin/env python3
"""
Calibration check: move the pen tip above selected dots and slowly lower it.

For every dot: plan to a hover pose (shown in RViz), ENTER to execute, then
optionally lower in a straight line to `approach_mm` above the paper and lift again.
Also publishes the TF frame 'board' so the calibrated board is visible in RViz.

Usage:
  rosrun DotsAndBoxes hover_test.py
    _dots:="[[0,0],[2,2],[4,4],[1,3]]"   dots to visit
    _hover_mm:=30      hover height above the paper
    _approach_mm:=5    lowest height when lowering (0 = touch the paper)
    _speed:=0.1        velocity/acceleration scaling
"""

import math
import sys

import moveit_commander
import rospy
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for tf2 transforms)
import tf2_ros

from board_frame import BoardFrame


def ask(prompt):
    """Return 'go', 'skip' or 'quit'."""
    answer = input(prompt + "  [ENTER=go  s=skip  q=quit] > ").strip().lower()
    return {"": "go", "s": "skip", "q": "quit"}.get(answer, "skip")


class HoverTest:
    def __init__(self):
        rospy.init_node("hover_test")

        self.board = BoardFrame(rospy.get_param("~config_dir",
                                "/home/project26-group6/ros/src/DotsAndBoxes/config"))
        self.dots = [tuple(d) for d in rospy.get_param("~dots", [[0, 0], [2, 2], [4, 4], [1, 3]])]
        self.hover = rospy.get_param("~hover_mm", 30) / 1000.0
        self.approach = rospy.get_param("~approach_mm", 5) / 1000.0
        self.speed = rospy.get_param("~speed", 0.1)
        self.max_turn = math.radians(rospy.get_param("~max_joint_deg", 120))
        if self.approach < 0:
            raise ValueError("approach_mm must be >= 0 (this test never pushes into the paper)")

        self.group = moveit_commander.MoveGroupCommander("arm")
        self.group.set_end_effector_link(self.board.tool_frame)
        self.group.set_max_velocity_scaling_factor(self.speed)
        self.group.set_max_acceleration_scaling_factor(self.speed)
        self.group.set_planning_time(5.0)
        self.planning_frame = self.group.get_planning_frame()

        self.tf_buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf_buf)
        self.tf_static = tf2_ros.StaticTransformBroadcaster()
        self.tf_static.sendTransform(self.board.board_transform(rospy.Time.now()))
        rospy.loginfo("Published TF frame 'board' - add a TF display in RViz to see it.")

    def to_planning(self, ps):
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
        """No joint may swing further than max_joint_deg (no 360 deg twists)."""
        turn = self.joint_turn(traj)
        if turn > self.max_turn:
            rospy.logerr("REFUSED %s: a joint would turn %.0f deg (limit %.0f). Not moving.",
                         what, math.degrees(turn), math.degrees(self.max_turn))
            return False
        return True

    def move_to(self, ps):
        """Plan to the hover pose using the arm configuration NEAREST to the current one."""
        target = self.to_planning(ps)
        current = self.group.get_current_joint_values()
        for i in range(3):
            self.group.set_joint_value_target(current)          # IK seed = where we are now
            try:
                self.group.set_joint_value_target(target, self.board.tool_frame, False)
            except moveit_commander.MoveItCommanderException as exc:
                rospy.logwarn("No IK solution (try %d/3): %s", i + 1, exc)
                continue
            goal = self.group.get_joint_value_target()
            far = max(abs(g - c) for g, c in zip(goal, current))
            if far > self.max_turn:
                rospy.logwarn("IK picked a far configuration (%.0f deg away) - retrying.",
                              math.degrees(far))
                continue
            ok, traj, _, _ = self.group.plan()
            if not ok:
                rospy.logwarn("Planning failed (try %d/3).", i + 1)
                continue
            if not self.safe(traj, "plan (try %d/3)" % (i + 1)):
                continue
            if ask("  Plan shown in RViz. Execute?") != "go":
                return False
            ok = self.group.execute(traj, wait=True)
            self.group.stop()
            return ok
        rospy.logerr("No safe plan to the hover pose.")
        return False

    def straight_to(self, ps):
        traj, fraction = self.group.compute_cartesian_path([self.to_planning(ps)], 0.005)
        if fraction < 0.999:
            rospy.logerr("Straight-line path only %.0f%% feasible.", fraction * 100)
            return False
        if not self.safe(traj, "straight line"):
            return False
        traj = self.group.retime_trajectory(self.group.get_current_state(), traj,
                                            velocity_scaling_factor=self.speed,
                                            acceleration_scaling_factor=self.speed)
        ok = self.group.execute(traj, wait=True)
        self.group.stop()
        return ok

    def run(self):
        print("\nPen tip offset %s m, hover %.0f mm, lowest %.0f mm, speed %.0f%%"
              % (self.board.tip_offset.round(4), self.hover * 1000,
                 self.approach * 1000, self.speed * 100))
        print("Keep a hand on the emergency stop.\n")

        for r, c in self.dots:
            choice = ask("Dot (%d,%d): move to %.0f mm above it?" % (r, c, self.hover * 1000))
            if choice == "quit":
                break
            if choice == "skip" or not self.move_to(self.board.tool_pose(r, c, self.hover)):
                continue
            print("  -> Is the pen tip directly above dot (%d,%d)? Check from the side too." % (r, c))

            choice = ask("  Lower straight down to %.0f mm above the paper?" % (self.approach * 1000))
            if choice == "quit":
                break
            if choice == "go" and self.straight_to(self.board.tool_pose(r, c, self.approach)):
                input("  -> Check the gap/alignment, then ENTER to lift ")
                self.straight_to(self.board.tool_pose(r, c, self.hover))

        print("Done.")
        moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    HoverTest().run()
