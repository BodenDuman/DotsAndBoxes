#!/usr/bin/env python3
"""
Pen tip (TCP) calibration by pivoting.

Keep the pen tip on the highlighted dot and record the arm in several clearly
different orientations. Solves the tip offset in the tool frame and saves it to
config/tool_offset.yaml (used by calibrate_board.py).

Keys (camera window):  ENTER = record   BACKSPACE = undo   s = solve & save   q = quit
Usage:  rosrun DotsAndBoxes calibrate_tcp.py   [_pivot_dot:="[2, 2]"]
"""

import time

import numpy as np
import rospy

from calib_common import (CalibUI, KEY_BACKSPACE, KEY_ENTER, GREEN, ORANGE, RED, YELLOW,
                          rotation_deg, save_yaml)

MIN_POSES = 5
MIN_SPREAD = 0.35        # smallest singular value of stacked (R_i - R_0); ~20 deg tilt in every direction
MIN_NEW_ROTATION = 10.0  # deg; poses closer than this to an existing one add little information
GOOD_ERROR_MM = 2.0


def solve(poses):
    # For every pose:  R_i @ offset + p_i = pivot   ->   [R_i  -I] [offset; pivot] = -p_i
    A = np.vstack([np.hstack([R, -np.eye(3)]) for R, _ in poses])
    b = np.concatenate([-p for _, p in poses])
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    offset, pivot = x[:3], x[3:]
    errors = np.array([np.linalg.norm(R @ offset + p - pivot) for R, p in poses])
    return offset, pivot, errors


def spread(poses):
    """How well the recorded orientations constrain the offset (0 = not at all)."""
    if len(poses) < 2:
        return 0.0
    R0 = poses[0][0]
    M = np.vstack([R - R0 for R, _ in poses[1:]])
    return float(np.linalg.svd(M, compute_uv=False).min())


def main():
    ui = CalibUI("calibrate_tcp", "TCP calibration")
    pivot_dot = tuple(rospy.get_param("~pivot_dot", [2, 2]))
    poses = []
    note = ("", GREEN)

    while not rospy.is_shutdown():
        fl = ui.flange()
        s = spread(poses)
        nearest = min((rotation_deg(R, fl[0]) for R, _ in poses), default=None) if fl else None

        lines = [
            ("TCP CALIBRATION - pen tip stays on the yellow dot the whole time", YELLOW),
            "1. Free Drive: put the pen tip on the yellow dot, press ENTER",
            "2. Keep the tip on the dot, TILT the arm ~20-30 deg in a new direction, press ENTER",
            "3. Repeat: tilt forward / back / left / right (not only twisting around the pen)",
            "4. Press S when the status below is green    BACKSPACE=undo  q=quit",
            ("Poses: %d/%d   orientation spread: %.2f (need %.2f)"
             % (len(poses), MIN_POSES, s, MIN_SPREAD),
             GREEN if len(poses) >= MIN_POSES and s >= MIN_SPREAD else ORANGE),
        ]
        if fl is None:
            lines.append(("Waiting for TF %s -> %s (is dots_hardware.launch running?)"
                          % (ui.base_frame, ui.tool_frame), RED))
        elif nearest is not None:
            lines.append(("Current pose differs %.0f deg from the closest recorded one%s"
                          % (nearest, "" if nearest >= MIN_NEW_ROTATION else "  -> tilt more"),
                          GREEN if nearest >= MIN_NEW_ROTATION else ORANGE))
        if note[0]:
            lines.append(note)

        key = ui.show({pivot_dot: "target"}, lines)

        if key in KEY_ENTER:
            if fl is None:
                note = ("No TF - cannot record", RED)
                continue
            poses.append((fl[0], fl[1]))
            note = ("Recorded pose %d" % len(poses), GREEN)
            print("Recorded pose %d: flange x=%.4f y=%.4f z=%.4f" % ((len(poses),) + tuple(fl[1])))
        elif key in KEY_BACKSPACE and poses:
            poses.pop()
            note = ("Removed last pose", ORANGE)
        elif key == ord("q"):
            print("Aborted, nothing saved.")
            break
        elif key == ord("s"):
            if len(poses) < MIN_POSES:
                note = ("Need at least %d poses" % MIN_POSES, RED)
            elif s < MIN_SPREAD:
                note = ("Orientations too similar - tilt in more directions", RED)
            else:
                finish(ui, poses, pivot_dot)
                break
    ui.close()


def finish(ui, poses, pivot_dot):
    offset, pivot, errors = solve(poses)
    worst = errors.max() * 1000
    good = worst < GOOD_ERROR_MM

    report = [
        "tip offset in %s: [%.4f %.4f %.4f] m" % ((ui.tool_frame,) + tuple(offset)),
        "offset length: %.1f mm (flange centre -> pen tip)" % (np.linalg.norm(offset) * 1000),
        "pivot point (%s): [%.4f %.4f %.4f] m" % ((ui.base_frame,) + tuple(pivot)),
        "pose errors [mm]: " + "  ".join("%.1f" % (e * 1000) for e in errors),
        "worst error: %.1f mm -> %s" % (worst, "GOOD" if good else "CHECK: tip slipped? redo"),
    ]
    print("\n============== TCP RESULT ==============")
    for r in report:
        print("  " + r)

    path = save_yaml(ui.config_dir, "tool_offset.yaml", {
        "tool_frame": ui.tool_frame,
        "tip_offset": offset.tolist(),
        "worst_error_mm": float(worst),
        "num_poses": len(poses),
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    })
    print("  saved to " + path)
    print("========================================")

    ui.wait_for_key({pivot_dot: "done"},
                    [("TCP RESULT - saved to config/tool_offset.yaml", GREEN if good else ORANGE)]
                    + report + ["Press any key to close"])


if __name__ == "__main__":
    main()
