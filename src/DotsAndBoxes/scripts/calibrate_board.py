#!/usr/bin/env python3
"""
Board frame calibration by kinematic teaching.

Touch each highlighted dot with the pen tip and press ENTER in the camera window.
The board frame is fitted from the taught points and saved to config/board_frame.yaml.

If config/tool_offset.yaml exists (calibrate_tcp.py) the pen tip is used and the arm
may rotate freely. Otherwise the flange is recorded and the orientation must not change.

Keys (camera window):  ENTER = record   BACKSPACE = undo   q = quit
Usage:  rosrun DotsAndBoxes calibrate_board.py   [_check_center:=true]
"""

import os
import time

import numpy as np
import rospy

from calib_common import (CalibUI, COLS, KEY_BACKSPACE, KEY_ENTER, ROWS, GREEN, ORANGE, RED,
                          YELLOW, load_yaml, rotation_deg, save_yaml)

GOOD_ERROR_MM = 3.0
MAX_FLANGE_ROTATION = 1.0   # deg, only matters without a tip offset


def fit(recorded):
    rc = np.array([t for t, _, _, _ in recorded], dtype=np.float64)
    P = np.array([p for _, p, _, _ in recorded])
    # p(r, c) = origin + c * col_step + r * row_step   (least squares)
    A = np.column_stack([np.ones(len(rc)), rc[:, 1], rc[:, 0]])
    X, *_ = np.linalg.lstsq(A, P, rcond=None)
    origin, col_step, row_step = X
    residuals = np.linalg.norm(A @ X - P, axis=1)
    normal = np.cross(col_step, row_step)
    normal /= np.linalg.norm(normal)
    if normal[2] < 0:                      # point away from the table
        normal = -normal
    return origin, col_step, row_step, normal, residuals


def main():
    ui = CalibUI("calibrate_board", "Board calibration")

    targets = [(0, 0), (0, COLS), (ROWS, COLS), (ROWS, 0)]
    if rospy.get_param("~check_center", True):
        targets.append((ROWS // 2, COLS // 2))

    if os.path.exists(os.path.join(ui.config_dir, "tool_offset.yaml")):
        tool_cfg = load_yaml(ui.config_dir, "tool_offset.yaml")
        if tool_cfg["tool_frame"] != ui.tool_frame:
            raise RuntimeError("tool_offset.yaml is for %s, not %s"
                               % (tool_cfg["tool_frame"], ui.tool_frame))
        tip_offset = np.array(tool_cfg["tip_offset"], dtype=np.float64)
        mode = ("Mode: PEN TIP (offset %.0f mm) - Free Drive is fine, rotation is compensated"
                % (np.linalg.norm(tip_offset) * 1000), GREEN)
    else:
        tip_offset = np.zeros(3)
        mode = ("Mode: FLANGE (no tool_offset.yaml) - jog translation-only, do NOT rotate", ORANGE)
    print(mode[0])

    recorded = []                          # (dot, tip_xyz, quat, R)
    note = ("", GREEN)

    while not rospy.is_shutdown() and len(recorded) < len(targets):
        fl = ui.flange()
        tip = None if fl is None else fl[1] + fl[0] @ tip_offset
        target = targets[len(recorded)]

        lines = [
            ("BOARD CALIBRATION - touch the yellow dot with the pen tip, then press ENTER", YELLOW),
            "Order: (0,0) -> (0,4) -> (4,4) -> (4,0) -> centre (2,2) check   BACKSPACE=undo  q=quit",
            mode,
            "Recorded %d/%d   next: dot %s" % (len(recorded), len(targets), target),
        ]
        if tip is None:
            lines.append(("Waiting for TF %s -> %s (is dots_hardware.launch running?)"
                          % (ui.base_frame, ui.tool_frame), RED))
        else:
            lines.append("pen tip [m]: x=%.4f  y=%.4f  z=%.4f" % tuple(tip))
            if not tip_offset.any() and recorded:
                rot = rotation_deg(recorded[0][3], fl[0])
                ok = rot <= MAX_FLANGE_ROTATION
                lines.append(("rotation vs first dot: %.1f deg%s"
                              % (rot, "" if ok else "  -> TOO MUCH, rotate back"),
                              GREEN if ok else RED))
        if note[0]:
            lines.append(note)

        styles = {rc: "done" for rc, _, _, _ in recorded}
        styles[target] = "target"
        key = ui.show(styles, lines)

        if key in KEY_ENTER:
            if tip is None:
                note = ("No TF - cannot record", RED)
                continue
            recorded.append((target, tip, fl[2], fl[0]))
            note = ("Recorded dot %s" % (target,), GREEN)
            print("Recorded dot %s at x=%.4f y=%.4f z=%.4f" % ((target,) + tuple(tip)))
        elif key in KEY_BACKSPACE and recorded:
            note = ("Removed dot %s" % (recorded.pop()[0],), ORANGE)
        elif key == ord("q"):
            print("Aborted, nothing saved.")
            ui.close()
            return

    if len(recorded) == len(targets):
        finish(ui, recorded, tip_offset)
    ui.close()


def finish(ui, recorded, tip_offset):
    origin, col_step, row_step, normal, residuals = fit(recorded)
    angle = np.degrees(np.arccos(np.dot(col_step, row_step) /
                                 (np.linalg.norm(col_step) * np.linalg.norm(row_step))))
    max_rot = max(rotation_deg(recorded[0][3], R) for _, _, _, R in recorded)
    worst = residuals.max() * 1000

    problems = []
    if worst >= GOOD_ERROR_MM:
        problems.append("fit error %.1f mm" % worst)
    if abs(angle - 90) > 2:
        problems.append("grid not square (%.1f deg)" % angle)
    if not tip_offset.any() and max_rot > MAX_FLANGE_ROTATION:
        problems.append("arm rotated %.0f deg without tip offset" % max_rot)

    report = ["dot %s: x=%.4f y=%.4f z=%.4f  error %.1f mm" % ((t,) + tuple(p) + (e * 1000,))
              for (t, p, _, _), e in zip(recorded, residuals)]
    report += [
        "column spacing %.1f mm   row spacing %.1f mm   (compare with a ruler)"
        % (np.linalg.norm(col_step) * 1000, np.linalg.norm(row_step) * 1000),
        "grid angle %.1f deg (ideal 90)   max rotation between dots %.1f deg" % (angle, max_rot),
        "board normal [%.3f %.3f %.3f]" % tuple(normal),
    ]
    verdict = (("RESULT: GOOD", GREEN) if not problems
               else ("RESULT: RE-TEACH - " + ", ".join(problems), RED))

    print("\n================ CALIBRATION RESULT ================")
    for r in report + [verdict[0]]:
        print("  " + r)

    path = save_yaml(ui.config_dir, "board_frame.yaml", {
        "base_frame": ui.base_frame,
        "tool_frame": ui.tool_frame,
        "tip_offset": tip_offset.tolist(),
        "rows": ROWS,
        "cols": COLS,
        "origin": origin.tolist(),
        "col_step": col_step.tolist(),
        "row_step": row_step.tolist(),
        "normal": normal.tolist(),
        "taught_points": [
            {"dot": list(t), "tip": p.tolist(), "tool_quat": list(q), "error_mm": float(e * 1000)}
            for (t, p, q, _), e in zip(recorded, residuals)
        ],
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    })
    print("  saved to " + path)
    print("====================================================")

    ui.wait_for_key({t: "done" for t, _, _, _ in recorded},
                    [verdict] + report + ["Saved to config/board_frame.yaml - press any key to close"])


if __name__ == "__main__":
    main()
