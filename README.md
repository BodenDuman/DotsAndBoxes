# DotsAndBoxes

vision_node.py
  → Only watches the camera
  → Detects which line was drawn
  → Publishes /human_move
  → Knows nothing about whose turn it is

game_orchestrator.py  
  → Manages turns (human turn / robot turn)
  → Tells vision node when to watch and when to pause
  → Passes moves to game_node.py
  → Knows nothing about camera or robot arm

game_node.py
  → Runs Minimax to pick best move
  → Publishes /robot_move
  → Knows nothing about camera or arm

move_robot.py
  → Receives /robot_move
  → Controls the UR5e arm via MoveIt
  → Draws the line physically
  → Publishes /robot_done when finished

  3. Board Position Calibration via Kinematic Teaching
Yes — your idea is exactly right. This is called workpiece frame calibration (or TCP-to-workpiece). Here's how it works:

The idea:

Jog the robot arm so the tip touches each of the 4 corner dots of the paper board
At each corner, record the TCP position (x, y, z) in the robot base frame (MoveIt gives you this)
From 4 points you can compute the full board coordinate frame — origin, X-axis, Y-axis, Z-axis (the normal)
All 25 dot positions can then be computed from this frame using your known grid spacing
Why it works:
The robot's forward kinematics tell you exactly where the tip is in 3D space. 4 coplanar points define a plane + orientation. Once you have the board's frame, any point on it is board_origin + col * x_step + row * y_step.

How to do it practically:


# Jog robot to corner 1, then read the TCP pose:
rostopic echo /tf  # or use MoveIt's get_current_pose()
A script will:

Let you jog to each corner and press Enter to record
Compute the board frame from the 4 points
Save the board's origin + axes to a YAML file
move_robot.py then uses this YAML to convert grid (row, col) → robot (x, y, z)
This replaces the need for a fixed known table position — it works wherever you put the board.

ere are all practical options for your setup:

Option 1 — Kinematic Teaching (already described)
Jog robot tip to 4 corners → record TCP → compute board frame.

Pro: Very accurate, works anywhere you place the board.
Con: Needs the pen holder to be attached (tip must be at the board surface).

Option 2 — Manual Measurement (simplest)
Measure the board position with a ruler relative to the robot base. Hardcode (x, y, z) of the board origin in a YAML file.

Pro: No scripts needed, works right now.
Con: Error-prone (~1-2cm off), must redo every time the board moves.

Option 3 — ArUco Markers (most automatic)
Stick ArUco marker stickers on the 4 corners of the board. The camera detects them, computes the board's exact pose automatically every run — no robot touching needed.

Pro: Works even without the pen holder. Camera already running. Board can move freely.
Con: Need to print/buy ArUco stickers. Requires camera-to-robot transform (hand-eye calibration).

Option 4 — Hand-Eye Calibration (full solution)
Calibrate the exact transform between the camera frame and the robot base frame. Then the camera can locate anything — the board, ArUco markers, even the drawn lines — directly in robot coordinates.

Pro: Solves everything at once. Camera can guide the robot to any visible point.
Con: More setup work. Needs a checkerboard and a few minutes of robot motion.

Recommendation for your situation:
Now (no pen holder)	Later (pen holder attached)
Option 3 (ArUco) — camera finds the board automatically	Option 1 (Kinematic teaching) — most precise for drawing
ArUco is the best choice for today because you can test it right now without the pen holder, and it gives you a reusable calibration that works every session regardless of where the board is placed.

Want me to write the ArUco board detection script?