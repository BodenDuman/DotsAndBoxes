# DotsAndBoxes — UR5e plays Dots and Boxes

A human plays Dots and Boxes against a UR5e on paper:

1. The camera sees the line the human drew.
2. Minimax picks the robot's move.
3. The robot draws its line with a marker.

Board: **4×4 boxes = 5×5 dots, 40 edges**. The human always goes first.

> ⚠️ **Safety:** Only a person standing at the robot starts nodes that move it. Keep a hand on the e-stop. Never kill `rosmaster`/`roscore`, because it keeps the robot connection up.

---

## Packages

| Package | What it contains |
|---|---|
| `src/DotsAndBoxes` | Our URDF (camera rig, pen), launch files, RViz config, game, vision, robot and calibration scripts, and `config/` (calibration results) |
| `src/cu_ur5e_dots_and_boxes_moveit_config` | Our MoveIt config: SRDF with named poses (`home`, `ready`, `ready_pen`, `setup_position`) and collision exceptions for the pen |

## How the nodes talk

```
 camera ──► vision_node ──/human_move──► game_node ──/robot_move──► move_robot ──► UR5e
               ▲                          │   ▲                         │
               └──────── /game_state ─────┘   └──────── /robot_done ────┘
```

| Node | Job |
|---|---|
| `game_node.py` | Holds the board and score and decides **whose turn it is**: `/game_state` field `turn` = `human` / `robot` / `over`. Picks the robot's move with Minimax (time-limited, `~think_s` = 3 s). The turn only goes back to `human` after `/robot_done`. |
| `vision_node.py` | Looks for a new line **only while `turn == human`**. Every edge in `/game_state` counts as already drawn, so the robot's lines are never reported as the human's. A new line must stay the same for `~stable_s` (1 s). A hand over the board, which looks like several new lines, is ignored. |
| `move_robot.py` | For each `/robot_move`, it hovers above dot A, lowers the pen, draws a straight line to dot B, and lifts. If the robot completed a box, the next moves follow right away. It then parks out of the camera view and publishes `/robot_done`. |

Edge message format (JSON in `std_msgs/String`): `{"r1":0,"c1":0,"r2":0,"c2":1}`, where `(row, col)` is a dot and dot `(0,0)` is the top-left dot in the camera board view.

If the human completes a box, the turn stays `human`. If the robot completes a box, it plays again before `/robot_done`.

**Box marks:** the robot draws a **circle (O)** in each box it completes (`"boxes"` in `/robot_move`). The human draws a **cross (X)** inside their boxes; keep it inside, away from the lines. At the end, circles against crosses decides the winner.

**Speech:** `game_node` talks through the lab's `tts_piper` node (topic `/say`): a greeting, a hint when you complete a box, and the final score with "Thanks for playing!". Turn it off with `_speak:=false`.

---

## 1. Start the robot (terminal 1)

```bash
source ~/ros/devel/setup.bash
roslaunch DotsAndBoxes dots_hardware.launch
```

- Use this **instead of** the lab's `cu_ur5e_bringup hardware.launch`, never together with it. Two launches with the same node names kill each other's nodes.
- It loads our URDF (camera rig, pen holder, nib), so MoveIt avoids the camera. It also starts the UR driver, MoveIt with our SRDF, the camera (`/cam/color/image_raw`) and our RViz.
- On the teach pendant, the robot must be **running in remote control**. Otherwise you get `Controller is not running`.
- After changing the URDF or the SRDF, restart this launch so MoveIt reloads them.

## 2. Calibration (redo after moving the board, the camera, or the pen)

Run these in order. The results are saved in `src/DotsAndBoxes/config/`.

| Step | Command | What to do | Good result |
|---|---|---|---|
| Camera homography | `rosrun DotsAndBoxes homography_calibration.py` | Click the board corners | Projected dots sit on the printed dots |
| Pen tip (TCP) | `rosrun DotsAndBoxes calibrate_tcp.py` | Hold the pen tip on one dot. Record 5 or more poses, **tilting** the pen in different directions (not just twisting) | worst error < 2 mm → `tool_offset.yaml` |
| Board | `rosrun DotsAndBoxes calibrate_board.py` | Touch the pen tip to the corner dots shown in the camera window | GOOD, angle ≈ 90°, errors ≤ 1 mm → `board_frame.yaml` |
| Check | `rosrun DotsAndBoxes hover_test.py` | Pen stops above each dot. Then try `_approach_mm:=0` and check that it touches the dots | ✔ |

Keys in the calibration windows: **ENTER** records, **BACKSPACE** undoes, **s** solves, **q** quits.

If the TCP result differs from the URDF pen by more than about 5 mm, update `pen_reach` or the `0.022` holder offset in `urdf/setup.urdf.xacro`. The URDF tip is currently at about (0, −0.079, 0.045) m in `arm_tool0`.

## 3. Test each part alone

**a) Robot drawing only.** This draws two edges from dot (0,0), parks, and exits:
```bash
rosrun DotsAndBoxes move_robot.py _test_edges:="[[0,0,0,1],[0,0,1,0]]"
```

Circle test: draw one edge, then a circle in box (0,0):
```bash
rosrun DotsAndBoxes move_robot.py _test_edges:="[[1,0,1,1]]" _test_boxes:="[[0,0]]"
```

**b) Vision + game, without the robot:**
```bash
rosrun DotsAndBoxes game_node.py
rosrun DotsAndBoxes vision_node.py _debug:=true
```
Draw a line. It turns **red** in the debug window, then the log shows `Human move detected`. The game then plays a robot move, which nobody draws here.

## 4. Play a game

With the robot launch (step 1) running and **fresh paper** on the board:

```bash
roslaunch DotsAndBoxes game.launch
```

This starts `move_robot`, `game_node` and `vision_node` together. The robot greets you, and the vision window shows `your turn`.

- **New game:** Ctrl+C `game.launch`, put on fresh paper, launch it again. `dots_hardware.launch` keeps running.
- Options: `confirm:=true` (ENTER before each robot move), `debug:=false` (no vision window), `speak:=false`, `think_s:=5`, `park:=setup_position`.
- If the robot can't draw an edge or a circle, it logs `... was NOT drawn - draw it by hand`. Draw it, then press ENTER in the launch terminal; it continues by itself after 15 s.

Or start the three nodes in separate terminals (useful for debugging):

```bash
rosrun DotsAndBoxes move_robot.py          # asks ENTER before every move; _confirm:=false to skip
rosrun DotsAndBoxes game_node.py
rosrun DotsAndBoxes vision_node.py _debug:=true
```

## Parameters

| Node | Param | Default | Meaning |
|---|---|---|---|
| move_robot | `_hover_mm` | 30 | Travel height above the paper |
| | `_draw_mm` | 0 | Pen tip height while drawing (negative = press harder) |
| | `_speed` / `_draw_speed` | 0.1 / 0.05 | Speed scaling for travel / for drawing |
| | `_circle_mm` | 12 | Radius of the robot's circle in a completed box |
| | `_max_joint_deg` | 120 | Refuse any motion that turns a joint further (no 360° swings) |
| | `_park` | `ready_pen` | SRDF pose to wait in. **Must keep the arm out of the camera view** |
| | `_confirm` | true | Ask ENTER before moving |
| vision_node | `_ink_dist` | 50 | Colour difference from the paper counted as ink (any marker colour). Lower it if lines are missed, raise it if shadows count as lines |
| | `_min_fraction` | 0.7 | Share of an edge that must be inked |
| | `_stable_s` / `_settle_s` | 1.0 / 1.5 | Line must be stable this long / pause after the robot's turn |
| | `_blob_px` | 15 | Anything thicker (hand, marker, shadow) over the board pauses detection |
| | `_debug` | false | Show the board view window |
| game_node | `_think_s` | 3.0 | Thinking time per robot move |
| | `_max_depth` | 10 | Deepest Minimax search |
| | `_speak` | true | Say game events out loud (`/say`) |

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `START_STATE_IN_COLLISION` (pen parts) | A pen link overlaps the flange. Add a `disable_collisions` pair in `cu_ur5e.srdf`, then restart the launch |
| `Controller is not running` | Robot is paused, protectively stopped, or not in remote control. Fix it on the pendant |
| RViz robot doesn't match the real robot / no `/joint_states` | The driver isn't running. Start `dots_hardware.launch` |
| Nodes die with "new node registered with same name" | Two launches started at once. Run only `dots_hardware.launch` |
| `No module named 'board_frame'` | Scripts listed in `CMakeLists.txt` run through a wrapper in `devel/`. They must add their own folder to `sys.path` (see `move_robot.py`) |
| Yellow `cam_* ... not part of the same tree` warnings | The camera's TF frames aren't connected to the robot's. Harmless |
| Vision misses lines / sees lines that aren't there | Adjust `_ink_dist`, and check the homography with `_debug:=true` |

## Tips

**Save the current robot pose as a named pose** for the SRDF:
```bash
rosrun moveit_commander moveit_commander_cmdline.py
> use arm
arm> group_state        # prints <group_state ...> with the current joint values
```
Paste the output into `cu_ur5e.srdf`, rename it, and restart the launch.

## Still to do

- [x] Test `move_robot.py` on the real robot (test edges first)
- [x] Test vision + game (colour-distance ink detection)
- [x] Check that the park pose `ready_pen` keeps the camera view clear
- [x] Play a full game
- [x] One launch file for game + vision + robot (`game.launch`)
- [ ] Test `game.launch` on the robot
- [ ] Record a demo video
