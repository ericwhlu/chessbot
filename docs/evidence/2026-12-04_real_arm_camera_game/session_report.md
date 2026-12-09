# Second session on the real Kinova Gen3 Lite, 2026-12-04: report

Lab bench PC, course image `kinova-jazzy-latest`. David was at the bench, a TA was present (David).
Evening session, about 18:55 to 21:25 EST.

## 1. Result in one paragraph

The arm played a game against David **with the webcam as the only input**: 11 moves each, three
captures by the arm, no typing, every `arm_done` ok, the emergency stop never used. Before that the
board's numbers were set again for the new set-up (platform under the sheet), and David chose the
grip height by eye. After the game, the arm's castling motion and the placing of captured pieces
into the sheet's capture cells were run as test commands. In all, 21 commands (28 pick-and-place
actions) were sent to the arm today; none failed. **Two things were written during the session:
the camera chain and the capture cells** (section 2). A planned grip experiment (27 commands) and the
fingertip height by ruler were not done (section 5).

## 2. Code written on this PC (branch `feature/camera-occupancy`, from `c074d04`)

Both were written at the bench, at David's request.
Nothing of `chessbot_sim/`, `chess_vision_poc/`, `models/` was touched.

**Commit `1e445fe` "Camera for the real board: webcam node and a tag-and-colour occupancy detector"** (pushed).

- `chess_brain/webcam_node.py`: publishes the USB webcam as `chessbot/camera/image` (OpenCV, V4L2;
  the image has no camera driver). Drops incomplete MJPG frames (about 3 in 100 at 1920 x 1080).
- `chess_brain/tag_color_detector.py`: `detect(image, camera=None)` for `vision_adapter_node` with
  `output:=occupancy`. The four tags (36h11, ids 0-3) give a homography onto the sheet; a square is
  occupied when 0.25 of its central 28 mm is piece-coloured (orange or purple, HSV ranges in
  `DEFAULTS`). It answers None when a tag is missing, when a coloured blob on the board is larger
  than 2500 mm2 (a hand), or when a dark square looks bright and grey (the arm over it).
- `setup.py`: the `webcam_node` entry point. `README.md`: a paragraph on both.
- `test/test_tag_color_detector.py` with four pictures of the bench (1280 x 720): 10 tests.

**Capture cells** (commit id: see section 11).

- `board_frame.capture_cells(square)`: the 28 capture cells of the 12 x 8 sheet in the board frame
  (two columns either side of the playing area, minus the four tag cells), in filling order: the
  a-file side first; on each side the outer column's ranks 3-6, the inner column's ranks 2-7, then
  the four cells beside a tag. `Locations.discard_cells` (an explicit list of slots; empty = the old
  columns) and `Locations.discard_capacity`. When all cells are used a capture is rejected
  ("no free capture cell").
- Parameter `discard_layout`: `column` (default, nothing changes) or `cells`; also a launch argument
  of `robot.launch.py`. `reach_check` checks 28 places then. `arm_adapter_node`'s ready line now
  ends with where captured pieces go.
- `test/test_capture_cells.py`: 9 tests. The whole suite: 690 pass (in the container).
- The grip-direction planning needed no change: filled discard slots were already obstacles.

**Not touched:** the default gripper values in the code, the grasp check and the checklist. David,
looking at the result, kept the filling order (the alternative was the outer columns of both sides
first, section 7.4).

## 3. Parameters the arm ran with at the end

    executor:=chess_brain.kinova_executor:pick_and_place square_size:=0.04
    board_x:=0.4774 board_y:=-0.16 board_yaw_deg:=90.0 surface_z:=-0.045 offboard_drop:=0.0
    open_position:=0.58 grip_gap:=0.029 grip_piece_radius:=0.010 missed_reading:=0.80
    grip_height:=0.010 gripper_length:=0.168 grasp_check:=false park:=retract
    (speed 0.2, slow_speed 0.1, travel_clearance 0.15: defaults, never changed)
    camera game:  observation:=occupancy detector:=chess_brain.tag_color_detector:detect period:=0.5 stable_time:=1.5
                  discard_x:=-0.05 discard_y:=0.07   (the old columns; see 7.3)   + webcam_node -p rate:=4.0
    ids 8-10:     discard_layout:=cells

Different from 2026-12-01: `board_x` 0.4774 (m = 5 mm, David), `surface_z` -0.045 (a 17.7 mm platform
under the sheet, no plastic sheet, David), `grip_height` 0.010 (was 0.018), `park` retract (was work).
`values.md` has the table; `demo_commands.md` the commands in the order to type them.

## 4. Step by step

- **Start.** The PC had been wiped (section 6.1). David logged in to GitHub; repository cloned,
  `feature/integration` @ `c074d04`; the evidence folder of `5e5fd52` extracted to
  `~/chess_real_arm_2026-12-01/`. `setup_deps.sh` exit 0, `colcon build` ok (three times in all:
  the container was restarted twice).
- **Bring-up.** Failed twice, then passed (section 6.2, 6.3). Passed again after the container was
  restarted with the camera device. Each time: `KortexMultiInterfaceHardware successfully activated`,
  `You can start planning now!`, exactly one `/controller_manager`, `joint_trajectory_controller`
  and `gen3_lite_2f_gripper_controller` active, the seven joint names, RViz equal to the arm (David,
  first bring-up).
- **Reach check** (nothing moves), with today's board numbers and `gripper_length` 0.168, at
  `grip_height` 0.018, 0.024, 0.010, and at 0.010 with `discard_layout:=cells`: every time
  `squares fully reachable: 64 of 64`, room for all places for captured pieces (30, or the 28 cells),
  `MoveIt and the kinematics agree on every location, at both heights`.
- **Raised pass** (`surface_z` 0.005 = +50 mm, `"occupied": ["a1"]`), ids 1 and 2, a1 -> h1:
  `fingers open along 90 deg at the pick, 90 deg at the place`, `a1: fingers closed at 0.80`,
  `arm_done ok` (64 s, 62 s; park WORK). David: "60-70" mm, centred ("是"), on the second run.
- **True height, one piece** (no empty-board step, no ruler): rook d5 -> d4
  and back, `"occupied"` = the pick square, 90 deg both ends, `fingers closed at 0.80`, 46-47 s each.

  | id | grip_height | move | on the target square, camera (mm towards h, towards rank 1) | David |
  |---|---|---|---|---|
  | 3 | 0.022 | d5 -> d4 | +0.9, +1.7 | did not see it clearly |
  | 4 | 0.022 | d4 -> d5 | +2.4, +1.9 | "grip 12 mm lower" |
  | 5 | 0.010 | d5 -> d4 | -1.3, +3.4 | asked for one more |
  | 6 | 0.010 | d4 -> d5 | -0.3, +0.9, square to the board | "perfect" |

- **Game with the operator as vision** (checklist step 11): launched with the bench's numbers, start-up
  lines correct; not played: the camera was connected instead. Stopped.
- **Camera, without the arm.** Arm to RETRACT (`park:=retract`, 6.5 s from WORK): all four tags and
  all 64 squares seen. In the container: `webcam_node` 4 Hz -> `vision_adapter_node` (occupancy,
  every 0.5 s): 80 of 80 detections were the start position over 40 s; 120 of 120 frames readable
  once incomplete frames are dropped. Two faults found and fixed on the way: section 7.1.
- **Camera game** (`step_14_camera_game.log`). The game started by itself on the start position
  (`status: wait_human / waiting_human`). Moves, as logged:
  e2e4 d7d6, f1b5 c8d7, d1e2 e7e5, d2d3 **d7b5**, g1f3 f8e7, f3g5 **e7g5**, c2c4 b5d7, c1g5 **d8g5**,
  h1g1 h7h6, e1d1 b8c6, g2g4 g5d8. The arm's three captures (bold) each: captured piece to the
  discard slot, park, `detected_occupancy (arm_check)` shows the square empty, then the capturing
  piece. 11 `arm_done ... ok`, none failed. One action 47-51 s, a capture 101 s. David's capture
  c1g5 went through `confirming_capture c1g5? waiting for a second frame`. Four times
  `illegal_move ... matches no legal move` while David leaned over the board (dark clothing over
  squares read as empty); each time the machine kept waiting and went on correctly.
- **Castling, the arm's motion** (id 7, arm node alone, park retract): David's position after the
  game had the king on e8, the rook on a8 and b8-d8 empty, so the queenside was run:
  `"actions": [{"pick": "e8", "place": "c8"}, {"pick": "a8", "place": "d8"}]`, `"occupied"` = the 27
  squares the camera saw. `e8 -> c8 ... 90 deg`, `a8 -> d8 ... 135 deg`, both `fingers closed at 0.80`,
  `arm_done: id 7 ok`, 97 s. Camera after: c8 and d8 occupied, a8 and e8 empty, the rest unchanged.
- **Capture cells** (ids 8-10, `discard_layout:=cells`, two pawns per command, pawns taken from where
  they stood): `arm_done ok` three times (90, 94, 97 s). The node's lines: `DISCARD (0.377, -0.220)`,
  `(0.337, -0.220)`, `(0.297, -0.220)`, `(0.257, -0.220)`, `(0.417, -0.180)`, `(0.377, -0.180)`:
  the six computed cells. Camera, pawn against cell centre (mm towards the board, towards rank 1):
  cell 1 +6.6, +3.5; cell 2 +4.9, -3.5; cell 3 +4.0, +2.8; cell 4 +1.5, -0.3; cell 5 +2.0, -4.2;
  cell 6 -2.8, +3.6. All six upright, each in its cell.
- **End.** Arm at RETRACT (joint_3 2.5909); arm node, webcam node and bring-up stopped. The arm was
  left powered and folded.

## 5. Planned tests

- **Grip experiment not done** (rook d5 -> d4 at three grip heights, in three grip directions, three
  times each). David chose the grip height by eye instead.
  What exists instead is the four-row table above (one direction, the rook, two heights) and the
  game. So "does the placement depend on height and direction" is **still open**; note that at 0.010
  the fingertips are on the square stem (by the meshes), and the game's grips were mostly diagonal
  (`135 deg`, pieces with neighbours) without a failure. Nobody measured how far the game's pieces
  stood from their square centres or whether they turned.
- **Reach of the capture cells.** All 28 capture cells are in reach by MoveIt at today's numbers. Six were
  used on the real arm (outer column ranks 3-6, inner column ranks 2-3, a-file side). The farthest
  cells (inner column, rank 1, 0.492 m from the axis) were not driven to.
- **Fingertip height by ruler** not measured. **Questions for the TA** (emergency stop, speed, date
  of the final) not asked today. **Camera**: raw frames of known positions are in `frames/` (list in
  section 9).

## 6. Notes on the bench set-up

1. **Nothing of 2026-12-01 was on the PC.** No repository, no record folders, no container: the PC is
   wiped at power-off. The webcam frames of 2026-12-01 (136 MB) were never committed and are lost;
   the text records survive on `5e5fd52`.
2. **Another container was driving the arm.** David's own container `kinova` had run the lab's
   `robot.launch.py` (driver, MoveIt, RViz) plus a RealSense for 2.5 h. Our bring-up connected and
   then died with `WRONG_SERVOING_MODE ... must be low level servoing mode`. That container was
   stopped (`docker stop kinova`). Check `docker ps` before the bring-up.
3. **`$ROBOT_IP`** is not set on the host and not in a login shell (`bash -l`) of the container;
   only an interactive shell (`bash -ic`) has it. The first launch therefore started nothing.
4. The container `chess` exited once on its own (about when the failed launch was stopped; cause not
   found; its process 1 is the `bash -l` of David's terminal). After that, stopping launches and
   nodes with SIGINT from `docker exec` never ended the container again (done about ten times).
5. Kinova's web application: the arm was first sent to its built-in **Retract**, then to Home as the
   lab's guide requires. It is easy to get wrong at the bench.
6. With `board_x` 0.4774 the arm node's start-up line reads a1 at (0.457, -0.140); with the 0.4884
   of 2026-12-01 it read (0.468, -0.140).

## 7. Observations

1. **Detector thresholds are close to the sheet's own colours.** The dark squares print bluish
   (H 92-108, S 57-123, V 44-77). The first purple range (H 108-150, S >= 60) made f6 flicker as
   occupied; now H >= 112, S >= 100 against the purple print's H 116-120, S 121-189. Measured under
   one evening's room light with the camera's automatic exposure and white balance. **Other light
   is untested.**
2. **A hand is not reliably refused.** While David moved pieces the detector reported 28, 29, 33
   squares or None; dark clothing over squares reads as empty squares. The game was right all the
   same because nothing is believed before it has stood for `stable_time` and is a legal move
   (`illegal_move` four times, all harmless). With `period` equal to `stable_time` one odd frame
   could be believed; keep `period` well below it (0.5 against 1.5 today).
3. **The old discard columns do not fit the sheet**: from (-0.05, 0.14) the fourth captured piece
   lands on tag 0 and the fifth is off the platform. The game ran with `discard_y:=0.07`, good for
   five pieces. Hence `discard_layout:=cells`.
4. **Capture cells, inner column.** By the finger model (gap 0.029, piece radius 0.010) the first
   five cells leave 18-35 mm, the others 6.3 mm on a diagonal. Between the frames before and after
   id 10 (cells 5 and 6, beside a2 / a3) three pieces that were not gripped had moved: the rook on a1
   13 mm, the pawn on a2 8.5 mm, the rook on g1 6.5 mm and turned about 15 deg. **David says he moved
   all three himself.** So there is no evidence either way that the fingers touch
   the a-file pieces when placing into the inner column; g1 could not have been reached by them.
   It has not been tried with David's hands away.
5. **Pawns in the outer capture column stood 4-7 mm towards the board** (three of four; camera,
   +-2 mm). Possible causes not separated: the sheet a few millimetres off-centre (`c` was never
   measured), yaw, the arm itself.
6. **The parked arm.** At WORK the gripper hides c8-f8 from this camera. At RETRACT the fingertips
   stand at (0.149, -0.069), 28 mm outside the rank-8 edge, and nothing is hidden. Every move of the
   game started from RETRACT (first time on the real arm): no path came near the pieces as far as
   David said, and none failed.
7. **David moved twice before the arm had parked** (d2d3 and e1d1 were in the first frame after
   `arm_done`). The machine took them correctly. It is a safety habit to mention, not a code fault.
8. Occupancy cannot say which of two pieces was captured; today no such move came up. The detector
   knows the colours, so it could; the interface passes square names only.
9. `Kortex exception while setting control mode ... srv: 10, fct: 7` appears once in every working
   bring-up (also on 2026-12-01).
10. After the driver was stopped and started with the arm at RETRACT, joint_3 read 2.5953 instead of
    2.5907 (limit 2.61). Bring-up from our RETRACT worked.

## 8. Not done, open

- The tests of section 5. The grasp check: `grasp_check` stayed false all day, so a missed
  grip would only show in the camera's look after the move (`arm_mismatch`), which never happened.
- In a game: castling by either side, en passant, promotion, an ambiguous capture, more than three
  captures, more than 11 moves. The h-file side's capture cells, the cells beside the tags.
- David's captured (purple) pieces have no assigned place: he must keep them out of the a-file
  side's cells, or the arm will put a piece onto one.
- `demo_commands.md` gives the commands for an interactive shell; they were run through `docker exec`
  with `/tmp/chess_env.sh`, not in that form.
- The launch command still carries every measured value; `robot.launch.py`'s own defaults are the
  old ones.

## 9. Where the records are

`~/chess_real_arm_2026-12-04/` on the lab bench PC (it will be wiped at power-off):

- `step_00_build.txt`, `step_02_bringup.log` (address masked), `step_02_bringup_check.txt`,
  `step_03_reach_check.txt`, `step_16_reach_check_cells.txt`;
- arm node logs and command records: `step_05_*` (raised pass), `step_06_arm_node.log` and
  `step_07_*` (ids 3-6), `step_11_game.log`, `step_12_arm_node_retract.log`,
  `step_13_webcam_node.log`, `step_13_vision_adapter.log`, `step_14_camera_game.log` (the game),
  `step_15_castling_*` (id 7), `step_17_cells_*` (ids 8-10), `step_16_end_of_session.txt`;
- `values.md`, `demo_commands.md`, this report, `send_once.sh` (copy of 2026-12-01's);
- `frames/`: raw webcam frames (1920 x 1080 PNG, 58 MB with `camera_dev/`): `frame04`-`frame13`
  (empty board, the rook on d5 / d4, the start position with the arm at WORK and at RETRACT, after
  e2e4), `topic_frame01`, `game_after_d7d6`, `game_after_d7xb5` (David over the board),
  `before_castling`, `after_castling`, `cells_before`, `cells_after_id8/9/10`;
- `camera_dev/`: board views made from them and three small scripts (`save_topic_frame.py`,
  `why_none.py`, the parameter line of the last node).

No file holds the arm's address, a password or a NetID.

## 10. Read from the records / taken from David

Read from logs and the webcam: every log line quoted, joint states, node parameters at start-up, the
webcam's positions and occupancy, the test results (690 pass in the container, OpenCV 4.6).

From David, by eye or by word: a TA present; the sheet taped; platform 17.7 mm and no plastic
sheet; m = 5 mm; the capture area on the platform; RViz equal to the arm; "60-70" mm and centred at
the raised pass; "grip 12 mm lower"; "perfect" at 0.010; that he moved a1, a2 and g1 himself; that
the arm's paths from RETRACT looked normal (he did not object; asked once, no answer).

## 11. Commits (added at the end of the session)

- `feature/camera-occupancy` on GitHub: `1e445fe` (camera), `e05a82c` (capture cells), both on top
  of `c074d04`, author David Zeng. Not merged anywhere.
- This folder (without `frames/`) is on the branch `real-arm-session-2026-12-04`, under
  `docs/evidence/2026-12-04_real_arm_camera_game/`, one commit on top of `e05a82c`.
- The raw webcam frames (`frames/`, 1920 x 1080 PNG) were not committed. They stay on the bench PC
  until it is switched off.
