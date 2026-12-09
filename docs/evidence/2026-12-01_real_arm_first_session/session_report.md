# First session on the real Kinova Gen3 Lite, 2026-12-01: report

Branch `feature/integration` @ `c074d04`, checklist `docs/real_arm_first_session.md`, Part 1.
Lab bench PC (Ubuntu 24.04), course image `kinova-jazzy-latest` (built 2026-10-15). A TA was present.
No source file was edited, nothing was committed or pushed (`git status` clean, branch level with origin).
All corrections were command-line parameters.

## 1. Result in one paragraph

22 arm commands were sent, one at a time; every one ended with `arm_done: id N ok`. No motion failed, the
emergency stop was never used. The arm picked and placed all six piece types, picked a piece standing among
four and five neighbours without touching them, made a capture, and carried a piece along the far rank and
across the whole board. Three things did not match the checklist's expectations: the fingertips are 10.7 mm
lower than `gripper_length` 0.157 says, the finger reading cannot tell a held piece from nothing (grasp check
unusable), and a command without `"occupied"` twisted a rook. Step 9 could not be done, step 11 was not done
(only a handful of orange pieces exist, no second colour). The arm was left folded at RETRACT.

## 2. Parameters the arm node ran with at the end (steps 6c, 7, 10)

    -p executor:=chess_brain.kinova_executor:pick_and_place -p square_size:=0.04
    -p board_x:=0.4884 -p board_y:=-0.16 -p board_yaw_deg:=90.0 -p surface_z:=-0.0607 -p offboard_drop:=0.0
    -p discard_x:=-0.05 -p discard_y:=0.14
    -p open_position:=0.58 -p grip_gap:=0.029 -p grip_piece_radius:=0.010 -p missed_reading:=0.80
    -p grip_height:=0.018 -p gripper_length:=0.168 -p grasp_check:=false
    (speed 0.2, slow_speed 0.1, max_speed 0.2, travel_clearance 0.15: defaults, never changed)

Different from the checklist's numbers: `board_x` 0.4884 (not 0.492), `gripper_length` 0.168 (not 0.157),
`grip_height` 0.018 (not 0.020), `offboard_drop` 0.0 (board and arm stand on the same cutting mat; the board
is paper on a 2 mm plastic sheet, so strictly 0.002).

## 3. Values measured in this session

| What | Value |
|---|---|
| Computer and image that drove the arm | lab bench PC (Ubuntu 24.04, x86_64); kinova-jazzy-latest built 2026-10-15 |
| What the emergency stop does to the arm | not found out: the stop was never pressed, and the TA's answer was not obtained |
| `s` square size (m) | 0.040 (as told by David; the 8-square span was not reported) |
| `t` board thickness (m) | 0.002: paper on a plastic sheet "2 mm" (said by David, not measured); plate and board stand on the same cutting mat |
| `m` plate edge to playing area (m) | 0.016 (David, "about 16 mm", at step 5; webcam picture 13-17 mm). Steps 3 and 5 first ran with 0.020 |
| `c` sideways offset (m) | 0 asked for; "placed as required" (David); webcam: centred within about 2 mm, parallel within 0.2 deg |
| Widest piece head, stem (mm) | 11 mm at the widest above the base (David, caliper); pawn 37 mm tall |
| `board_x`, `board_y`, `board_yaw_deg`, `surface_z` after step 5 | 0.4884, -0.16, 90, -0.0607; plus gripper_length 0.168 |
| Fingertip width at 0.0 / 0.3 / 0.4 / 0.5 / 0.6 / 0.7 (mm) | 150 / 90-93 / 65 / 45 / 24 / 5; also 0.56: 33, 0.58: 29 |
| `open_position` and its width (`grip_gap`) | 0.58, 29 mm (0.029) |
| Reading closed on nothing (`empty`) | 0.800 (0.8000, 0.8000, 0.7999) |
| Readings on pawn / rook / knight / bishop / queen / king | step 4, held still: 0.8007 (twice) / 0.8017 / 0.8008 / not taken / not taken / not taken. During the moves the node logged 0.75 to 0.82 with a piece and 0.80-0.81 with none |
| `missed_reading`; which of step 4's four conditions hold | 0.80 with grasp_check:=false; 1, 2, 4 hold, 3 does NOT |
| Fingertip height above the board at the grip (mm) | no number: by eye "right" / "perfect" with grip_height 0.018. At the 20-mm-too-high run on the far rank "about 30" by eye where 34 was computed. At WORK (fingers 0.58), ruler: 157 mm where 167.7 was expected |
| `grip_height` if changed | 0.018 with gripper_length 0.168 (0.014 was "a little too low" on the far rank) |
| Seconds for one move, for one capture | 42-44 s for one square in the middle of the board; 53-54 s for a1 -> h1 and h1 -> a8; capture 79 s (node's own time stamps, arm_actions to arm_done) |
| Camera, driver, image and camera-info topics | Logitech C920 above the board; no camera driver in the image (no usb_cam, no v4l2_camera); container has no /dev/video0. Part 2 not done |
| Tag layout file; step 14 result on the three boards | not done |

## 4. Step by step

- **0 Before the lab / build**: passed.
- **1 Board**: placed, mostly not measured by ruler (see table). The sheet lies with rank 8 (tags 0 and 1)
  towards the arm, the a-file on the arm's right.
- **2 Bring-up**: passed, but NOT with the checklist's commands (see 6.1). One launch,
  `ros2 launch kinova_gen3_lite_moveit_config robot.launch.py robot_ip:=<arm IP>`. Joint names, gripper action,
  controllers active, one controller manager, RViz pose equal to the real pose (David).
- **3 Reach check**: passed five times (t = 0 and 0.002; grip_height 0.012 / 0.015; final numbers):
  64 of 64 squares, room for all 30 captured pieces, MoveIt and the kinematics agree.
- **4 Gripper**: done, 22 finger commands. `open_position` 0.58 / 29 mm. **Condition 3 fails**
  (`empty - held_max >= 0.06`: 0.800 - 0.802). Pawn, knight and rook held firmly when pulled by hand.
  Bishop, queen and king were not read at step 4 (David's decision), but all three were moved at step 7.
- **5 Corners, 50 mm too high**: ids 1-2 with the checklist's numbers: fingertips "about 5 cm" above the board
  where 60-70 is the pass -> not passed. After `board_x` 0.4884 and `gripper_length` 0.168: ids 3-6 (a1 -> h1)
  and 7-8 (h8 -> a8): "its motion is as expected", "all normal" (David, by eye) -> passed.
- **6 True height, empty board**: id 9 at +20 mm: "about 30" mm (pass 30-40). id 10 at the true height with
  grip_height 0.014: "accurate, but a little too low". ids 11 (a1 -> h1) and 12 (d8 -> e8) with 0.018:
  "right", "perfect" -> passed.
- **7 Single pieces, d5 -> d4** (position after the move from the webcam, about +-2 mm, see 5.7):

  | id | piece | "occupied" sent | log | where it stood on d4 (towards h, towards rank 1) |
  |---|---|---|---|---|
  | 13 | pawn | no | `d5: fingers closed at 0.82` | +1.1, +4.2 mm |
  | 14 | knight | no | `fingers closed at 0.75` | +0.8, +3.0 mm (it stood 5 mm off before; the fingers centred it) |
  | 15 | rook | no | `fingers closed at 0.79` | **+7.0, +2.0 mm, base turned about 45 deg** |
  | 16 | rook | d5, e5 | `fingers open along 0 deg at the pick, 0 deg at the place` | -2.7, +1.6 mm, square to the board |
  | 17 | bishop | d5, e5, c4 | `fingers open along 0 deg ...` | +2.4, +1.8 mm |
  | 18 | queen | d5, e5, c4, d6, d3 | `fingers open along 135 deg ...` | **+4.4, +4.4 mm**; no neighbour moved |
  | 19 | king | d5, c5, e5, d6, c4, d3 | `fingers open along 135 deg ...` | +0.2, -0.8 mm; neighbours not touched (David) |
  | 21 | a1 -> h1 | all pieces | `fingers open along 90 deg ...`, `a1: fingers closed at 0.82` | on h1 at +0.5, -1.3 mm |
  | 22 | h1 -> a8 | all pieces | `fingers open along 90 deg ...`, `h1: fingers closed at 0.81` | on a8 at +3.8, +3.7 mm (camera; David not asked to measure) |

  Against "within 3 mm", by the camera: knight, rook (id 16), bishop, king and a1 -> h1 are within; the pawn is
  4 mm off (inside the camera's own error of the limit); rook id 15 (7 mm), queen id 18 (6 mm) and the a8
  placement (5 mm) are not. Every piece ended in the right square; none fell (no fall seen in any frame).
- **8 A piece among neighbours**: not run in the checklist's form (pawn with eight neighbours). ids 18 and 19
  are picks with four and five neighbours: the node chose the diagonal (135 deg) and no neighbour was touched.
  The log line the checklist asks for (`fingers open along 45 deg` or `135 deg`) appeared.
- **9 Grasp check on**: not possible (step 4, condition 3).
- **10 Capture**: passed, as d4 x c5 instead of e4 x d5 (those squares were empty when the go came). id 20:

      action 1/2: c5 (0.308, -0.060) -> DISCARD (0.348, -0.210); fingers open along 90 deg at the pick, 90 deg at the place
      c5: fingers closed at 0.80
      action 2/2: d4 (0.348, -0.020) -> c5 (0.308, -0.060); fingers open along 135 deg at the pick, 135 deg at the place
      d4: fingers closed at 0.81
      arm_done: id 20 ok

  The captured piece stood about 6 mm from its place beside a4, the capturing piece on c5 at -1.6, -1.9 mm;
  the four other pieces did not move. Whether the captured piece stood upright was asked and not answered.
- **11 Game with the operator as vision**: not done. It needs the 32 pieces in the start position; only some
  orange pieces exist so far.
- **End**: David asked for the retract position. Node restarted with `park:=retract`:
  `arm ready at the RETRACT pose` 6.5 s after the planning scene was set; joints within 0.002 rad of RETRACT
  (joint_3 2.5917, inside MoveIt's 2.61). The node was then stopped.

## 5. Where the real arm differed from the checklist or the code

1. **Fingertips 10.7 mm lower than the model.** At WORK with the fingers at 0.58 a ruler gave 157 mm above the
   board where `gripper_length` 0.157 gives 167.7. By tf the finger is about 98 mm long on a pivot 30 mm off the
   centre line: fully open it leans 27 deg outwards, at 0.58 it leans 9 deg inwards, which accounts for about
   10 mm. So 0.157 ("Lab 6, fingers open") holds for open fingers only; at `open_position` 0.58 it is 0.168.
   Not separated by measurement: gripper length against the height of the arm's base above the mat (62.7 mm
   assumed).
2. **The finger reading does not show a held piece.** Stem 11 mm; the fingers have a flexible end segment that
   bends round the piece while the joint closes fully: 0.75-0.82 with a piece, 0.80-0.81 without.
   `grasp_check` cannot work with these pieces and this gripper as it is.
3. **Without `"occupied"` the gripper keeps the arm's own orientation**, which is not along the grid here; it
   turned the square rook 45 deg and left it 7 mm off (id 15). The same move with `"occupied"` was within 3 mm
   (id 16). The checklist's step 7 commands carry no `"occupied"`.
4. **Diagonal grip, one of two placements 6 mm off** (queen id 18: off along the direction across the fingers'
   line; king id 19 with the same 135 deg: 1 mm). Two samples only.
5. **Far rank about 4 mm lower than computed** (id 9: "about 30" by eye where 34 was computed), one reading by
   eye. grip_height 0.014 looked too low there, 0.018 right.
6. **The board moves.** Between 18:36 and 19:31 the sheet slid about 7 mm towards the arm (webcam), so m was
   16 mm, not 20; it moved again when the pieces were cleared at the end. The sheet was not fixed to the mat
   (the checklist lists tape).
7. **Webcam as a referee**: `where.py` (written during the session: tag homography + orange mask; in `webcam_scripts/`) gave piece
   positions before and after every command. Twice it stopped a command that would have gone wrong (knight
   standing on d4 instead of d5; d5 and e4 empty before the capture). Its numbers are about +-2 mm near the
   middle and worse for tall pieces near the edges (parallax, camera about 860 mm up, no lens correction).
   From above, the wrist hides the gripper: the camera cannot judge alignment during a move.
8. **Gripper facts**: `kinova_executor.py` says "0.0 = fully open (about 111 mm between the fingertips)";
   measured 150 mm. The action result's position is about 0.01 short of where `/joint_states` settles.
   `close_gripper`'s docstring says the action never reports success on a piece; it reported SUCCEEDED every time.
9. **Log lines of a working bring-up that look like errors**: `Could not enable FIFO RT scheduling policy`,
   `[ERROR] ... occupancy_map_monitor: No 3D sensor plugin(s) defined for octomap updates`,
   `Could not identify parent group for end-effector 'end_effector'`.
10. A small orange spot stayed at the edge of the parked gripper in every webcam frame, also after the sheet
    moved under it: something on the gripper or on the plate. Never identified.

## 6. Checklist instructions that were wrong, unclear or missing

1. **Step 2 is wrong for this image.** Two launches (driver, then MoveIt) start two controller managers. The
   course site and the image use one: `ros2 launch kinova_gen3_lite_moveit_config robot.launch.py robot_ip:=...`
   (driver, controllers, MoveIt, RViz). Missing before it: move the arm to Home in the Kinova web app (the
   built-in Retract has joint 3 past MoveIt's limit), close the web app, and afterwards compare RViz with the
   real arm.
2. `ros2 node list | grep -c controller_manager` gives 2 on a correct bring-up (it also matches
   `/moveit_simple_controller_manager`). Count the exact name.
3. Step 5 says how to correct a sideways error (`board_x`, `board_y`, yaw, `square_size`) but nothing for a
   height outside 60-70 mm. Here the height was the error; the 10.7 mm went into `gripper_length`.
4. Step 7's and step 5's test commands should carry `"occupied"` (see 5.3), as chess_brain does in a game.
5. Step 4 asks for six piece readings; once condition 3 fails on the first pieces the rest decide nothing
   (the checklist's answer, `grasp_check:=false`, was followed). It could say the remaining readings are optional
   then.
6. Step 16 "Before leaving" says nothing about the arm's pose, stopping the node and the launch, or power-down.
   Used: `park:=retract` at a node start, then stop the node.
7. Steps 7, 8 and 10 name fixed squares. Twice the pieces on the table did not match the command about to be
   sent; a look at the board (camera or a read-back from David) before every command is worth writing in.
8. Step 11's command has `board_x:=0.492` and `offboard_drop:=0.0066` written in (m = 20 mm and a 6.6 mm
   board); today's set-up needs 0.4884 and 0.0 to 0.002.
9. Part 2: tags on the sheet are 30 mm (black square 29.7 mm), ids 0-3 in the corner cells of the 12 x 8 sheet;
   no tag layout file exists; the sheet's capture cells and the node's discard places do not coincide; the image
   has no camera driver and the container was started without the camera device.
   A teammate's scanner (`origin/jog-branch` @ `4dd78dc`, `chess_vision_poc/`) ran on a saved frame of this
   webcam and read the orange pieces; it is not connected to chess_brain.

## 7. Not done, open

- What the emergency stop does to the arm (holds or drops): ask the TA next time.
- Step 9, step 11, all of Part 2.
- Fingertip height at the grip as a number.
- David plans a platform 17.7 mm thick under the board later. Reach check for it not run. Numbers to try (in
  simulation is enough, the reach check only asks MoveIt): `surface_z` -0.045 with `offboard_drop` 0.0177
  (platform instead of the 2 mm sheet) or -0.043 with 0.0197 (under it), `gripper_length` 0.168,
  `grip_height` 0.018.
- For the code, suggested and not verified beyond today: make `gripper_length` follow `open_position` (or
  document 0.168 at 0.58); find another grasp check than the finger reading for these pieces; give test
  commands and any caller without occupancy a grid-aligned default grip direction; fix the board to the mat.

## 8. Where the records are

This folder is a copy of `~/chess_real_arm_2026-12-01/` on the lab bench PC, put on the branch
`real-arm-session-2026-12-01` at the end of the session (no other file of the repository is touched).
`webcam_scripts/` holds the three scripts
used with the webcam. Nothing here holds the arm's address, a password or a NetID. On the lab bench PC:

- `~/chess_real_arm_2026-12-01/`: one text file per step with the commands and the output, the arm node logs
  (`step_05*_arm_node.log`, `step_06[abc]_arm_node.log`, `step_16_arm_node_retract.log`), the bring-up log
  (`step_02_bringup.log`, address masked), `values.md`, this report, and the two helper scripts
  (`grip_once.sh`, `send_once.sh`: one command per call).
- `~/chess_vision_scan_2026-12-01/results/`: webcam frames before and after each command (`frame1` ...
  `frame34`), 192 frames of the first a1 -> h1, the scanner's outputs (136 MB).

Read from logs and the webcam: log lines, joint states, parameters, webcam positions. Taken from David by
eye or by ruler: heights of the fingertips, widths between the fingers, "held firmly", "no neighbour touched",
RViz equal to the real pose.
