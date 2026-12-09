# First session on the real Gen3 Lite: checklist

What to do, in order, the first time `chess_brain` drives the real arm, and what counts as a pass at
each step. Stop at the first step that fails; every later step assumes the earlier ones.
Part 1 (steps 0 to 11) is the arm. Part 2 (steps 12 to 15) adds the camera.

**Status.** Nothing here has run on the real arm or with a real camera. The executor ran in Gazebo
(see `docs/evidence/`). On 2026-12-01 every command below, except the bring-up of the real arm in
step 2, was run against MoveIt on mock hardware (no physics, no gripping), the camera steps with a
stand-in camera that publishes images rendered by the MuJoCo simulation
(`docs/evidence/2026-12-01_checklist_dry_run_mock_hardware.txt`). The numbers marked *measure* are
unknown until this session.

The values in the examples are for a 320 mm board (40 mm squares) lying against the front edge of the
arm's mount plate, rank 8 towards the arm, the robot playing black. In Gazebo that placement gave all
64 squares (`docs/evidence/2026-11-26_gazebo_reach_check_40mm.txt`).

## Rules for the session

- A TA is present. One person types, one person keeps a hand on the emergency stop and watches the arm.
- **Ctrl-C does not stop a motion the arm has already been sent.** Only the emergency stop does.
  Ask the TA beforehand what the arm does when it is stopped (whether it holds its pose).
- **After an emergency stop, Ctrl-C the arm node before the stop is released.** The node tries a
  failed motion again, up to three times, and then still tries to lift or park.
- **The arm moves as soon as the arm node starts**: to its parking pose (WORK; RETRACT in Part 2),
  at 0.2 speed at most, on a path of MoveIt's own choosing that knows the table but not the pieces.
  Before every start: nobody inside the arm's reach, and the arm parked or well above the pieces.
  If it is low among the pieces, take them off the board first.
- **Nothing ends by itself.** The arm node puts a time limit on planning and on a motion only
  where pymoveit2 offers one, and the version in the course image (4.0) does not. A motion that
  never finishes, for example after a fault of the arm, leaves the node waiting for ever. If no
  `arm_done` has come three minutes after a command, treat it as stuck (last table).
- Speeds stay at the defaults (`speed` 0.2, `slow_speed` 0.1) for the whole session.
- Stop the arm node with Ctrl-C only after `arm_done`, with the arm back at WORK. It also stands
  still for a moment between the parts of a move.
- Change one thing at a time and write every measured value into the table at the end.

# Part 1: the arm

## 0. Before the lab

- Ask the TA: the arm's IP address, which computer and which image drive it, and whether our
  repository can be mounted in that container.
- Bring: the board and all pieces, tape to fix the board, a ruler and a caliper, a phone on a stand
  for video (for judging positions and for the course's video deliverable).
- In the container (repository at `/chessbot`, branch `feature/integration`):

  ```bash
  source /opt/ros/jazzy/setup.bash
  bash /chessbot/ros2_ws/src/chess_brain/scripts/setup_deps.sh
  cd /chessbot/ros2_ws && colcon build --symlink-install --packages-select chess_brain
  source install/setup.bash
  ```

  After switching branches, remove `build/chess_brain` and `install/chess_brain` first. Every
  further shell needs the two `source` lines.

## 1. Put the board down and work out its numbers

The frame is the arm's `base_link`: +x forward from the arm, +y to the arm's left, z = 0 at the
bottom of the arm's base, 62.7 mm above the tabletop. The mount plate is 304.8 mm square and centred
on the arm, so its front edge is at x = 0.1524.

1. Lay the board flat against the front edge of the plate, centred on the arm, rank 8 towards the
   arm and a1 on the arm's far right. Tape it down.
2. *Measure* with the caliper and the ruler:
   - `s`, one square (measure eight squares and divide by 8),
   - `t`, the thickness of the board,
   - `m`, from the plate's front edge to the near edge of the playing area (rank 8's outer edge),
   - `c`, how far the board's centre line is to the arm's left of the arm's centre (negative = right),
   - the widest piece head and the stem, across (for step 4).
3. Parameters, in metres:

   | Parameter | Formula | With s = 0.040, t = 0.0066, m = 0.020, c = 0 |
   |---|---|---|
   | `square_size` | s | 0.04 |
   | `board_x` | 0.1524 + m + 8 s | 0.492 |
   | `board_y` | c - 4 s | -0.16 |
   | `board_yaw_deg` | 90 | 90 |
   | `surface_z` | -0.0627 + t | -0.056 |
   | `offboard_drop` | t | 0.0066 |

4. Captured pieces are put on the table to the arm's right, beside the a-file, starting level with
   rank 4 and running back to beside the arm's base (`discard_x:=-0.05 discard_y:=0.14`). Keep the
   table clear from x = -0.05 to 0.40 and y = -0.19 to -0.40.
5. In every shell that starts a node or sends a command, with your own numbers:

   ```bash
   BOARD="-p square_size:=0.04 -p board_x:=0.492 -p board_y:=-0.16 -p board_yaw_deg:=90.0 -p offboard_drop:=0.0066 -p discard_x:=-0.05 -p discard_y:=0.14"
   Z=-0.056
   ```

## 2. Bring up the arm and check the names

Two shells, as in Lab 6 on the real arm (no simulation launch):

```bash
ros2 launch kortex_bringup gen3_lite.launch.py robot_ip:=IP gripper:=gen3_lite_2f launch_rviz:=false
ros2 launch kinova_gen3_lite_moveit_config robot.launch.py robot_ip:=IP launch_driver:=false
```

Third shell:

```bash
ros2 topic echo /joint_states --once | grep -A 9 "^name"
ros2 action list | grep gripper
```

**Pass:** the joint names include `joint_1` … `joint_6` and `right_finger_bottom_joint`; the action
list has `/gen3_lite_2f_gripper_controller/gripper_cmd`. These names are fixed in
`chess_brain/kinova_arm.py`; if the real arm uses others, stop here.

## 3. Reach check (nothing moves)

```bash
ros2 run chess_brain reach_check --ros-args $BOARD -p surface_z:=$Z -p spare_q_w_x:=0.38 -p spare_q_b_x:=0.38
```

It takes about three minutes. **Pass:** `squares fully reachable: 64 of 64`, `room for all 30
captured pieces`, and `MoveIt and the kinematics agree on every location`. If squares are missing,
move the board (step 1) before anything else.

## 4. Gripper: opening width and readings (only the fingers move)

The finger joint runs from 0 (fully open) to about 0.8 (closed). How wide each value is, and what
the joint reads when it closes on a piece, has never been measured on the real gripper.

```bash
ros2 action send_goal /gen3_lite_2f_gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.5, max_effort: 0.0}}"
```

The `position` in the result is the finger's reading. The executor reads the same joint from
`/joint_states`; compare the two once (`ros2 topic echo /joint_states --once`).

1. Send 0.0, 0.3, 0.4, 0.5, 0.6, 0.7 and *measure* the free width between the fingertips each time.
   Then go in steps of 0.02 around the value you need.
2. Choose `open_position`: the value whose width is **about 30 mm**. The fingers come down over the
   head of the piece, which is about 19 mm across on the widest pieces at this scale (*measure*
   yours), and need about 5 mm to spare on each side. Do not go above 40 mm. Step 8 decides whether
   the choice is right. Write the width down as `grip_gap` (in metres).
3. Send 0.8 with nothing between the fingers, three times: the reading is `empty`.
4. Open to `open_position`, hold a piece by its base with the stem between the fingers, send 0.8,
   *note* the reading. Three times for each of the six piece types. The smallest of all is
   `held_min`, the largest `held_max`.
5. `missed_reading` = halfway between `held_max` and `empty`.

**Pass, all four** (they are what the grasp check in `kinova_executor.py` relies on):

- the readings repeat within 0.01;
- `held_min` is at least 0.03 above `open_position` (below +0.01 the executor reports "the gripper
  did not close");
- `empty - held_max` is at least 0.06. If a reading taken while a piece is held reaches
  `missed_reading`, the executor takes the piece for lost, and the next command opens the fingers
  high above the board;
- `open_position + 0.06 < missed_reading <= 0.80`. Otherwise the arm node refuses to start:
  `executor could not prepare: ValueError: … missed_reading must be more than 0.06 above
  open_position and at most 0.8`.

If one of them fails, the grasp check cannot be trusted: run everything with `grasp_check:=false`
and `missed_reading` 0.80, and say so in the notes. Also note whether `held_max - open_position` is
0.06 or less: then the check of the release cannot tell fingers that opened from fingers that did
not, so watch every release.

In every shell, with your own numbers:

```bash
OPEN=0.62; GAP=0.030; MISSED=0.80
GRIP="-p open_position:=$OPEN -p grip_gap:=$GAP -p grip_piece_radius:=0.010 -p missed_reading:=$MISSED"
```

## 5. First motion: to WORK, then over the four corners, 50 mm too high

Board empty. The arm node goes to WORK when it starts. `surface_z` is given 50 mm too high and
`travel_clearance` 50 mm lower, so the arm carries at its normal height and stops 50 mm short of
every square.

```bash
ros2 run chess_brain arm_adapter_node --ros-args -p executor:=chess_brain.kinova_executor:pick_and_place \
    $BOARD -p surface_z:=-0.006 -p travel_clearance:=0.10 $GRIP -p grasp_check:=false
```

**Pass at start-up:** the log shows `arm_adapter ready: … a1 at (0.472, -0.140, -0.0060), h8 at
(0.192, 0.140, -0.0060)` (the centres of a1 and h8 from your numbers, and the raised height), the
line `kinova_executor: Settings(…)` has `max_speed=0.2`, then comes `executor prepared: the arm is
ready`, and the arm stands still at WORK.

In another shell. Each command needs a new id; this function counts them. Send **one line at a
time** and wait for `arm_done: id N ok`: a line pasted early starts by itself when the one before
it has finished.

```bash
ID=0
send() { ID=$((ID+1)); ros2 topic pub --once /chessbot/arm_actions std_msgs/msg/String "{data: '{\"id\": $ID, \"move\": \"test\", $1}'}" > /dev/null; echo "sent id $ID"; }
send '"actions": [{"pick": "a1", "place": "h1"}]'
send '"actions": [{"pick": "h8", "place": "a8"}]'
```

One command takes about a minute.

**Pass:** both end with `arm_done … ok`; at each of the four corners the gripper comes straight down
and stops 60 to 70 mm above the board, over the square, not over its neighbour; and on the way from
WORK and back to it the gripper never comes lower than that (later there will be pieces under it).
Film it from above if it is hard to judge. If the gripper is off by the same amount everywhere,
correct `board_x` / `board_y` by that amount (gripper too far from the arm: lower `board_x`; too far
to the arm's left: lower `board_y`). If the error differs between corners, the yaw or `square_size`
is wrong: measure again. Stop the node (see the rules), change the numbers, start again.

## 6. Lower: 20 mm too high, then the true height, board still empty

First 20 mm too high:

```bash
ros2 run chess_brain arm_adapter_node --ros-args -p executor:=chess_brain.kinova_executor:pick_and_place \
    $BOARD -p surface_z:=-0.036 -p travel_clearance:=0.13 $GRIP -p grasp_check:=false
```

```bash
send '"actions": [{"pick": "a1", "place": "h1"}]'
```

**Pass:** the fingertips stop 30 to 40 mm above the board. Stop the node, then the true height:

```bash
ros2 run chess_brain arm_adapter_node --ros-args -p executor:=chess_brain.kinova_executor:pick_and_place \
    $BOARD -p surface_z:=$Z $GRIP -p grasp_check:=false
```

```bash
send '"actions": [{"pick": "a1", "place": "h1"}]'
send '"actions": [{"pick": "d8", "place": "e8"}]'
```

**Pass:** the fingertips stop 10 to 20 mm above the board and never touch it, on the far rank and on
the rank nearest the arm. *Note* the height. The log line `a1: fingers closed at …` shows the
`empty` reading of step 4. Leave this node running for step 7.

## 7. One piece, alone on the board

A pawn on d5, nothing else.

```bash
send '"actions": [{"pick": "d5", "place": "d4"}]'
```

**Pass:** the fingers come down on both sides of the pawn without touching it, close on the stem
(above the base plate, below the head), the pawn hangs straight while it is carried and stands
upright within 3 mm of the centre of d4 after the release. `d5: fingers closed at …` is the
pawn's reading from step 4, give or take 0.01.

Repeat with a knight, a rook, a bishop, the queen and the king, and once from a1 to h1. If a piece
is gripped too low or too high, restart the node with `-p grip_height:=…` (default 0.02; higher =
the fingers close higher up the stem).

## 8. A piece between its neighbours

Pawns on d4 and on all eight squares around it; d6 empty. The same node.

```bash
send '"actions": [{"pick": "d4", "place": "d6"}], "occupied": ["d4","c3","d3","e3","c4","e4","c5","d5","e5"]'
```

**Pass:** the log says `fingers open along 45 deg` or `135 deg` at the pick, the gripper is seen
turned onto the diagonal, and no neighbour is touched on the way down, at the grip or on the way up.
The studies gave 6 to 10 mm of room on the diagonal and 3 to 6 mm along the grid. If a neighbour
is touched, go back to step 4 and choose a narrower opening. Then try it with taller pieces around
the pawn.

## 9. Grasp check on

Only if step 4 passed. Stop the node; a pawn on d5, e5 empty.

```bash
ros2 run chess_brain arm_adapter_node --ros-args -p executor:=chess_brain.kinova_executor:pick_and_place \
    $BOARD -p surface_z:=$Z $GRIP -p grasp_check:=true
```

```bash
send '"actions": [{"pick": "d5", "place": "d4"}]'
send '"actions": [{"pick": "e5", "place": "e4"}]'
```

**Pass:** the first ends `ok`; the second ends `FAILED at action 0: grasp missed at e5: the fingers
closed on nothing (reading …); no piece was moved`, and the arm lifts and parks.

## 10. A capture

The same node. Pieces on d5 and e4:

```bash
send '"actions": [{"pick": "d5", "place": "DISCARD"}, {"pick": "e4", "place": "d5"}], "occupied": ["d5","e4"]'
```

**Pass:** the piece from d5 stands upright on the table at the first place for captured pieces
(beside the a-file, level with rank 4), the piece from e4 stands on d5, `arm_done … ok`.
A capture takes about a minute and a half.

## 11. A few moves of a real game, you as the vision

Stop the arm node, the arm at WORK. All pieces in the start position. One shell, with the board
numbers as corrected in step 5 and the gripper numbers of step 4 (add `grasp_check:=false` if
step 4 or step 9 failed):

```bash
ros2 launch chess_brain robot.launch.py executor:=chess_brain.kinova_executor:pick_and_place \
    square_size:=0.04 board_x:=0.492 board_y:=-0.16 board_yaw_deg:=90 surface_z:=$Z offboard_drop:=0.0066 \
    discard_x:=-0.05 discard_y:=0.14 open_position:=$OPEN grip_gap:=$GAP grip_piece_radius:=0.010 missed_reading:=$MISSED
```

Second shell: `ros2 run chess_brain operator_node`. Type `start`. Play 1. e4 on the board by hand,
then paste the placement after that move:

```
rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR
```

**Pass:** the console shows `[brain] thinking`, then `[brain] executing - …` with a legal move, the
arm plays it on the board, and the console ends on `[brain] wait_human / waiting_human - robot move
done; …`.

In this step you are the vision: after each of your moves you paste the placement of the whole
board. Typing just the move (`e2e4`) is not built. With a camera nothing is typed: Part 2.

# Part 2: the camera

With a camera the human's moves need no typing: the detector reports which squares hold a piece and
chess_brain works out the move from that.

**Status.** This chain has run only on images rendered by the MuJoCo simulation, never on a real
camera. Three things have to hold on the real board, and none of them has been tried:

- a camera above the board whose driver publishes the image **and the camera matrix**;
- four AprilTags on the board, and a layout file that says where they are;
- the piece detector, a YOLO model trained on rendered images, recognising the printed pieces.

Steps 13 and 14 test these one at a time without the arm. Do Part 2 only after step 11 passed.

## 12. Before the lab, for the camera

- **Tags.** Family 36h11, ids 0 to 3, 40 mm, flat on the board. `chessbot_sim/tags.json` gives their
  places for the 400 mm board (60 mm outside rank 1 and outside rank 8). For the new board write a
  file in the same format with the places measured on the print, in the board frame: origin at the
  a1 corner, +x from file a to h, +y from rank 1 to 8, metres. With the board against the mount
  plate there are only `m` millimetres between the plate and rank 8: the tags on that side have to
  fit there, or lie beside the board.
- **Camera.** Ask the TA which camera (USB webcam or RealSense D435i), how it is held above the
  board and which ROS driver the lab uses; the container must be started with access to the camera.
  The whole board and all four tags must be in the picture **with the arm parked**. At WORK the
  gripper hangs over d8 and e8, about 160 mm above the board, so Part 2 uses `park:=retract`: the
  arm then waits folded, from start-up on, with the gripper over the front of the mount plate,
  about 25 mm short of rank 8 (by the kinematics; not seen on the arm). A tag between the plate and
  rank 8 would be under it.
- **Software**, once per container start (it downloads torch and ultralytics: internet, several minutes):

  ```bash
  bash /chessbot/ros2_ws/src/chessbot_sim_ros/scripts/setup_sim_deps.sh
  cd /chessbot/ros2_ws && colcon build --symlink-install --packages-select chess_brain chessbot_sim_ros
  source install/setup.bash
  ```

## 13. The camera's topics

```bash
ros2 topic list | grep -iE "image|camera_info"
ros2 topic hz IMAGE_TOPIC
ros2 topic echo INFO_TOPIC --once | grep -A 9 "^k:"
```

**Pass:** images arrive at a steady rate, and `k` holds the camera matrix: its first and fifth
numbers (the focal lengths in pixels) are several hundred, not zero. A webcam that publishes zeros
has to be calibrated first; the detector refuses to run without the camera matrix.

## 14. The detector alone (the arm is not involved)

```bash
ros2 run chess_brain vision_adapter_node --ros-args -p detector:=chessbot_sim_ros.camera_detector:detect \
    -p output:=occupancy -p image_topic:=IMAGE_TOPIC -p camera_info_topic:=INFO_TOPIC -p period:=1.0 \
    -p detector_config:="'{\"tags\": \"/chessbot/TAGS_FILE.json\", \"square_size\": 0.04}'"
```

The settings are JSON inside a YAML string, hence the two layers of quotes (with one layer
`ros2 run` refuses to start). Once a second the node logs `detected_occupancy (periodic): N
squares: a1 a2 …`, or `no detection published (periodic): …` with the reason.

Try three boards, the arm parked and hands away: the start position (32 squares: ranks 1, 2, 7 and
8), the position after 1. e4 (e2 gone, e4 there), and a handful of pieces of every type spread over
the board.

**Pass:** the list is exactly right ten times in a row for each board.

| What you see | What it means |
|---|---|
| `no detection published` | The board was not found: tags hidden or too small in the picture, wrong layout file, wrong camera matrix, glare |
| Every piece one square off in the same direction | The layout file does not match the print (or `square_size` is wrong) |
| Pieces missing or invented, differently each second | The model does not carry over to the real pieces. It needs photographs of them for training. Go on with typing as in step 11 |

## 15. A game with the camera

Stop that node. All pieces in the start position, the arm parked. One shell:

```bash
ros2 launch chess_brain robot.launch.py observation:=occupancy detector:=chessbot_sim_ros.camera_detector:detect \
    image_topic:=IMAGE_TOPIC camera_info_topic:=INFO_TOPIC period:=1.0 park:=retract \
    detector_config:='{"tags": "/chessbot/TAGS_FILE.json", "square_size": 0.04}' \
    executor:=chess_brain.kinova_executor:pick_and_place \
    square_size:=0.04 board_x:=0.492 board_y:=-0.16 board_yaw_deg:=90 surface_z:=$Z offboard_drop:=0.0066 \
    discard_x:=-0.05 discard_y:=0.14 open_position:=$OPEN grip_gap:=$GAP grip_piece_radius:=0.010 missed_reading:=$MISSED
```

Second shell: `ros2 run chess_brain operator_node`, to watch.

**Pass at start-up:** the log says `arm ready at the RETRACT pose` and the arm waits folded, clear
of the board. The game starts by itself when the camera sees the start position; if the console
stays on `[brain] setup - waiting for a stable detection of the start position`, the camera does
not see all 32 pieces (step 14).

Play 1. e4 and take your hand away.

**Pass:** without anything typed the console goes from `waiting_human` to `thinking` and
`executing - …`, and the arm plays the answer. The arm node's start-up line says `looking at the
board before moving: occupancy`: before every move it asks the camera whether the piece is there
and the target square is free, and before the second half of a capture whether the captured piece
is gone.

- From the occupied squares alone about one capture in twenty cannot be told from another one. The
  console then shows `ambiguous_move` with the candidates: type `move e4d5` (the move that was played).
- **After an arm failure the brain sends the move again by itself as soon as the camera shows the
  position from before that move. Keep hands off the board until the arm is parked.**
- From RETRACT every move starts in the arm's folded pose, and a straight-line carry sometimes
  cannot be planned (`Planning failed! Cartesian planner completed …`, three times for each of the
  two gripper turns). The arm then takes a path of MoveIt's own choosing between the two points at
  carrying height. On mock hardware that happened in one carry out of five, and never from WORK.
  Watch those carries: if one comes low over the pieces, stop and write down which move it was.

## 16. Before leaving

- Fill in the table below and photograph the board on the table with a ruler in the picture.
- Save the terminal output of every step (copy it into a text file per step).
- Keep the videos: one of them is the "robot performing the action" deliverable.

## Values measured in this session

| What | Value |
|---|---|
| Computer and image that drove the arm | |
| What the emergency stop does to the arm | |
| `s` square size (m) | |
| `t` board thickness (m) | |
| `m` plate edge to playing area (m) | |
| `c` sideways offset (m) | |
| Widest piece head, stem (mm) | |
| `board_x`, `board_y`, `board_yaw_deg`, `surface_z` after step 5 | |
| Fingertip width at 0.0 / 0.3 / 0.4 / 0.5 / 0.6 / 0.7 (mm) | |
| `open_position` and its width (`grip_gap`) | |
| Reading closed on nothing (`empty`) | |
| Readings on pawn / rook / knight / bishop / queen / king | |
| `missed_reading`; which of step 4's four conditions hold | |
| Fingertip height above the board at the grip (mm) | |
| `grip_height` if changed | |
| Seconds for one move, for one capture | |
| Camera, driver, image and camera-info topics | |
| Tag layout file; step 14 result on the three boards | |
| Steps passed / first step that failed and why | |

## If something goes wrong

| What you see | What to do |
|---|---|
| The arm heads for something it should not touch | Emergency stop, then Ctrl-C the arm node before the stop is released |
| `arm_done … FAILED … no piece was moved` | Nothing to tidy up; fix the cause and send the command again with a new id |
| No `arm_done` three minutes after a command, the arm standing still | The node may be waiting for a motion that will never finish. Look for a fault in the driver's shell. Ctrl-C the arm node; if the arm is low among the pieces, take them off before starting it again |
| The arm stops **still holding a piece** and refuses further moves | Open the fingers with the command of step 4 while holding the piece, put it back on its square, type `retry` in `operator_node` (this also works when the arm node runs alone). In step 11 then paste the placement from before the robot's move: the brain sends the move again. **Do not restart the arm node while the arm is low among the pieces**: a restart goes to WORK on a path that does not know the pieces, whereas the next command first lifts straight up |
| `executor could not prepare: … MoveIt is not ready` | The driver or MoveIt is not up, or the arm is in a fault state: check the two bring-up shells |
| `executor could not prepare: ValueError: …` | A parameter is refused; the message says which (see step 4 for `missed_reading`) |
| Planning fails on the far rank only | a1 and h1 are 0.492 m from the arm's axis and the limit is about 0.52: check `board_x` in the start-up line and run step 3 again |
| The gripper stops short of, or beyond, the squares | The board is not where the numbers say: step 5 |
| The fingers push a neighbour | The opening is too wide or the pieces stand off centre: step 4, step 8 |
