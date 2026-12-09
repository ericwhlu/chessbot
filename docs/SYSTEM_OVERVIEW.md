# Chessmate: how the system fits together, and how each person's part is used

David, 2026-12-05. For the team, as material for the writeup, the paper and the slides.

What this is: a map of the system as it runs today, what I did with each of your parts, and the
numbers we have so far, with the file each number comes from. Please correct anything that is
wrong about your part; section 8 lists what I do not know.

## 1. Where we are

- **2026-12-04, real arm:** the Gen3 Lite played a game against me with the webcam as its only
  input. 11 moves each, three captures by the arm, every arm command succeeded, nothing was
  typed during the game. One move takes 47 to 51 s, a capture 101 s.
- **Simulation:** the same game logic played whole games in Hao's MuJoCo simulation (58 plies to
  checkmate) and its arm code ran in the course's Gazebo station with MoveIt.
- **Not done yet:** a game played to the end on the real arm; castling and en passant inside a
  real game; promotion (the arm cannot do it: there are no spare queens); other lighting than
  that evening's.

## 2. The system in one picture

Everything is ROS 2 Jazzy in the course Docker image. All topics carry `std_msgs/String` (JSON or
plain text) except the camera image.

```
 USB webcam above the board
      |  webcam_node
      v  chessbot/camera/image
 vision_adapter_node   (detector plug-in: tag_color_detector.detect)
      |  chessbot/detected_occupancy      list of squares that hold a piece
      v
 brain_node            rules, game state, Stockfish, turn state machine
      |  chessbot/arm_actions             {"id", "move", "actions": [{"pick", "place"}], "occupied"}
      v
 arm_adapter_node      (executor plug-in: kinova_executor.pick_and_place) --> MoveIt --> Gen3 Lite
      |  chessbot/arm_done                {"id", "status": "ok" | "failed", "reason"}
      v
 brain_node

 Side channels:
   chessbot/detect_request   brain or arm asks vision for a fresh look at the board
   chessbot/status           what the brain is doing, in words (for a person or a UI)
   chessbot/board_state      the brain's position as FEN, latched
   chessbot/cmd              operator: start | reset | retry | move <uci>
```

The two plug-ins are the seams of the design. Vision is any Python function "image in, occupied
squares (or a placement FEN) out". The arm is any Python function "pick here, place there". The
same `brain_node` therefore runs unchanged against four different worlds:

| World | Vision | Arm | Used for |
|---|---|---|---|
| `sim_world_node` | simulated in software | simulated in software | testing the game logic on ROS 2 |
| MuJoCo (Hao's `chessbot_sim`) | his AprilTag + YOLO perception on rendered images | his IK and actuator control | whole games in physics simulation |
| Gazebo (course Lab 6 station) | typed by an operator | MoveIt, simulated Gen3 Lite | reach, motion and grasp tests before the real arm |
| Lab bench | webcam + tag-and-colour detector | MoveIt, real Gen3 Lite | the real game |

## 3. One turn, step by step (real arm)

1. The person moves a piece and takes the hand away.
2. `webcam_node` publishes frames (4 Hz). The detector finds the sheet's four AprilTags, maps the
   picture onto the board, and marks a square occupied when enough of its centre is piece-coloured.
   A frame with a missing tag, a hand, or the arm over the board is refused.
3. `brain_node` waits until the same set of occupied squares has been seen for 1.5 s, then tries
   every legal move from its own position and keeps the one that explains what the camera saw.
   - Exactly one fits: that is the person's move.
   - None fits (a sleeve over the board, a piece between squares): status `illegal_move`; it
     keeps waiting. This happened four times in the game and was harmless each time.
   - A capture is accepted only after a second frame confirms it, because a piece hidden by a
     hand looks the same as a capture.
   - Several fit (one piece could capture on two squares; a promotion): status `ambiguous_move`,
     and the operator types `move <uci>`.
4. Stockfish picks the reply. `actions.py` turns it into pick-and-place actions: a normal move is
   one action, a capture is two (captured piece to a capture cell first), castling is king then rook.
5. `arm_adapter_node` converts square names into coordinates in the arm's frame, chooses which
   way to turn the gripper so the fingers pass between the neighbouring pieces, asks the camera
   whether the pick square is really occupied and the place square really empty, and runs the
   motion through MoveIt: above the piece, straight down, close, straight up, across, straight
   down, open, up, back to the parking pose.
6. It reports `arm_done`. Only then does the brain apply the robot's move to its own position, and
   it checks the next camera frame against it. If the arm failed, the brain goes to RECOVER and
   looks at the board to decide whether to send the move again.

Turn state machine (`machine.py`, pure Python, no ROS inside):

```
 SETUP --start position seen--> WAIT_HUMAN --human move inferred--> THINKING
                                    ^                                  | engine done
                                    | arm ok (move applied)            v
                                    +----------------------------- EXECUTING
                                    ^                                  | arm failed / timeout
                                    +---- board shows the move ---- RECOVER
                                          (board unchanged: send again)
 plus GAME_OVER (mate, stalemate, draw) and ERROR
```

## 4. What I did with each person's part

### Eric: board, pieces, the printed sheet (`main`: `models/`, `chessboard_v4.sdf`, `docs/Chessbot_480x320mm_True_Size.pdf`)

**How the system uses it**
- The v4 sheet is the board the real game is played on: 12 x 8 cells of 40 mm, the 8 x 8 board in
  the middle, two columns of capture cells on each side, an AprilTag (36h11, ids 0 to 3) in each
  corner cell.
- The four tags are what the camera uses to find the board. No camera calibration is needed.
- The capture cells are where the arm puts captured pieces (`board_frame.capture_cells`,
  `discard_layout:=cells`): 28 cells, the a-file side first.
- The piece meshes set the grip. From the v1 meshes I computed the room for the fingers between
  neighbouring pieces: about 4 to 5 mm with the fingers along the grid, 8 to 10 mm on a diagonal. That is
  why the arm chooses a grip direction for every move. From the v4 meshes: base plate up to 4 mm,
  a square 12 mm stem up to 20 mm, a round 12 mm shaft above.
- The 40 mm square size is what makes the board fit the arm (see Julian's section).

**Not used so far:** `chessboard_v4.sdf`, `spawn.py` and `chessbot.launch.py`. I have not run
them; the Gazebo tests used the course's Lab 6 station with its blocks standing in for pieces.

**Numbers:** the CAD gives `board_x = 0.480`, `surface_z = -0.0458`; on the bench we measured
0.4774 and -0.045 (sheet on a 17.7 mm platform).

### Julian: board frame, the first board, the question to the TA (`docs/board_setup.md`, `chessboard.sdf`, PR #2)

**How the system uses it**
- `docs/board_setup.md` defines the board frame: origin at the a1 corner, +X along the files a to
  h, +Y along the ranks 1 to 8. `board_frame.py` implements exactly that, and every conversion
  from a square name to a coordinate goes through it.
- The 400 mm board (50 mm squares) was the subject of the reach study. With the gripper pointing
  straight down the Gen3 Lite reaches about 0.15 to 0.52 m from its base axis; that board, placed
  just past the mount plate, needs 0.20 to 0.57 m. MoveIt in Gazebo confirmed it: 54 of 64
  squares, the whole far rank out of reach, and no position of a 400 mm board gives all 64. With
  40 mm squares: 64 of 64, in Gazebo and on the real arm.
- The TA's answer on arms and cameras (Gen3 Lite or UR5e; USB webcams or a shared RealSense) set
  the hardware we built for.

**Open:** PR #2 (printer compensation) is still open; the sheet we play on is the v4 print.

### Hao: MuJoCo simulation, AprilTag + YOLO perception, pick-and-place (`feature/mujoco-vision`, `chessbot_sim/`)

**How the system uses it**
- Whole games in simulation run on his code, unmodified. I added files beside his
  (`chessbot_sim/play_game.py`, `gameplay.py`, `world.py`) and a ROS 2 package
  (`ros2_ws/src/chessbot_sim_ros`) whose node owns his `Simulation`, answers the brain's requests
  with his `ChessVision` + `PieceDetector`, and executes the brain's moves with his `Arm` and
  `plan_pick_place`.
- Results in MuJoCo: a 58-ply game to checkmate with the robot as black (29 of 29 robot moves
  executed and confirmed by the camera; 28 of 29 human moves inferred, one ambiguous capture); a
  23-ply game with the robot as white (12 of 12, 11 of 11); a scripted 48-ply game in which the
  arm played both sides: 48 of 48 moves, with castling on both sides, en passant, 22 captures and
  every piece type picked up. A 12-ply game also ran in the course container over ROS 2.
- His perception shaped the brain's input. It reports which squares hold a piece and where, not
  which piece, so I wrote `occupancy.py`: infer the move from the occupied squares and the known
  position. The real camera chain uses the same input, so this design carried over to the bench.
- His tag-based board pose showed that tags are enough to locate the board; the printed sheet
  follows the same idea.

**Not in the real-arm chain**
- The YOLO detector: the real game uses the tag-and-colour detector (section on Atharva). It
  has not been tried on printed pieces.
- The arm motion: his model is the 7-joint Gen3 with a Robotiq gripper driven by his own IK; the
  lab arm is the 6-joint Gen3 Lite driven through MoveIt. The motion code for the real arm
  (`kinova_executor.py`) is separate.

### Atharva: vision (`jog-branch`, `chess_vision_poc/`)

**What he built**
- A pixel-based board detector: rectify the board, segment the pieces, classify each piece by
  matching the silhouette of its base shape, output a full placement FEN. Hosted as a web demo
  with its own renderer.
- A scanner for the printed sheet (`physical.py`, `camera.py`): four AprilTags give a homography
  (no camera calibration), an HSV mask finds the orange pieces, template matching gives the type.

**Where the system uses it**
1. Interface. `chess_brain`'s vision input (placement FEN on `chessbot/detected_fen`) was specified
   around his detector's output. Its first complete turn (2026-11-02) ran on FENs detected by his
   demo site (`docs/evidence/2026-11-02_cli_vs_detector.txt`).
2. Design decision. On Hao's MuJoCo camera frames his detector got the colour of every piece right
   in every condition tried, while piece type degraded with camera tilt and off-centre pieces.
   This is why `chess_brain` infers moves from which squares are occupied.
3. Real board. On 2026-12-01 his scanner read the real sheet through the lab webcam: board found,
   6 of 6 occupied squares right, piece type 4 of 6.
4. Runtime detector. `tag_color_detector.py`, which played the camera game on 2026-12-04, follows
   his scanner's method (tags, homography, HSV colour mask; the orange range is his). It adds the
   second colour, reports occupied squares only, refuses frames with a hand or the arm in them,
   and runs as a ROS 2 node.

**Not in the running system:** his module itself is not imported, and piece-type recognition is
not used.

The experiment of point 2 is not in the repository; I can send the numbers and the scripts.

### David: game logic, ROS 2 integration, real-arm motion (`feature/camera-occupancy`, `ros2_ws/src/chess_brain`)

- `chess_brain`: game state and rules (`game.py`), Stockfish, move to arm actions (`actions.py`),
  turn state machine (`machine.py`), move inference from occupancy (`occupancy.py`), the ROS 2
  nodes and launch files, an operator console.
- Real-arm side: pick-and-place through MoveIt (`kinova_executor.py`, `kinova_arm.py`), the arm's
  kinematics for reach checks (`gen3_lite_kinematics.py`, `reach_check.py`), grip direction per
  move (`grip_direction.py`), board frame and capture cells (`board_frame.py`).
- Camera side: `webcam_node.py`, `tag_color_detector.py`, `vision_adapter_node.py`.
- `chessbot_sim_ros`: the MuJoCo game over ROS 2.
- 690 unit tests in `chess_brain`; test logs and run logs under `docs/evidence/`.

## 5. Results, with sources

All files are under `docs/evidence/`. Where no branch is named, the file is on
`feature/camera-occupancy`.

| What | Result | File (branch) |
|---|---|---|
| Game logic on ROS 2, simulated camera and arm | full 98-ply game won by checkmate, 49 arm commands, 0 failures; recovery after an arm failure | `2026-11-17_ros2_sim_full_game.txt`, `2026-11-17_ros2_sim_arm_failure_recovery.txt` (`main`) |
| MuJoCo game over ROS 2 in the course container | 12 plies, arm 6 of 6, human moves 6 of 6 | `2026-11-25_vm_ros2_mujoco_game_12plies.txt` |
| MuJoCo whole games | 58 plies to mate; 23 plies as white; 48-ply scripted game 48 of 48 | `2026-11-26_selftest_whole_games_discard_reach.txt` |
| Reach, 50 mm squares, MoveIt in Gazebo | 54 of 64 | `2026-11-25_gazebo_reach_check_50mm.txt` |
| Reach, 40 mm squares, MoveIt in Gazebo | 64 of 64, room for 30 captured pieces | `2026-11-26_gazebo_reach_check_40mm.txt` |
| Reach tested by moving the arm in Gazebo | far corners of the 40 mm board reached; 50 mm board fails | `2026-11-27_gazebo_reach_by_moving.txt` |
| Pick-and-place in Gazebo with Lab 6 blocks | single move, missed grasp detected, two-block capture | `2026-11-26_gazebo_executor_moves.txt` |
| Grip direction in Gazebo | gripper turns 45 degrees over a crowded square | `2026-11-26_gazebo_grip_direction.txt` |
| Real arm, first session (2026-12-01) | 22 commands, all succeeded; all six piece types; picks among five neighbours; one capture | `2026-12-01_real_arm_first_session/values.md`, `step_*` (`real-arm-session-2026-12-01`) |
| Real arm, camera game (2026-12-04) | 11 moves each, three captures, 11 of 11 arm commands succeeded | `2026-12-04_real_arm_camera_game/step_14_camera_game.log`, `values.md` (`real-arm-session-2026-12-04`) |
| How to run the real game | the commands in order | `2026-12-04_real_arm_camera_game/demo_commands.md` |

## 6. Problems we hit and what we did (material for "challenges")

- **The board did not fit the arm.** 400 mm board: 54 of 64 squares. Fix: 40 mm squares.
- **Vision without piece types.** From occupied squares alone, about 5 % of legal moves cannot be
  told from another one (one piece that can capture on two squares). With the colour of each
  square's piece it would be 0.3 %, all of them promotions. Today: second-frame confirmation for
  captures, and the operator answers the rare ambiguous case.
- **Fingers between pieces.** About 4 to 10 mm of room depending on the direction. Fix: the arm picks one
  of four grip directions per move from the occupied neighbours.
- **The gripper cannot feel a piece.** The finger reading is the same holding a piece and holding
  nothing (0.75 to 0.82 against 0.80), so the grasp check is off and the camera looks at the
  board after every move instead.
- **The parked arm hides the board.** At the usual working pose the gripper covers c8 to f8 from
  the camera. Fix: the arm folds away (RETRACT) between moves.
- **Captured pieces.** With a plain column of slots beside the board the fourth captured piece
  would land on a tag. Fix: the sheet's capture cells.
- **Simulated gripper broken in the newest course image.** In the image built 2026-10-15 the
  Gazebo gripper does not move; the 2026-09-24 image works. Gazebo grasp tests used the older one.
- **Speed.** We run at 0.2 velocity scaling (the midterm's rule): about 50 s a move.
- **Detector thresholds.** The sheet's dark squares print bluish, close to the purple of the
  pieces. Thresholds were measured under one evening's light only.

## 7. Limits and future work

- Promotion; a full-length game; castling and en passant in a real game (the castling motion was
  run once as a test).
- Colour per square from the camera into the brain, which removes the ambiguous captures.
- Piece type from vision (Atharva's classifier), which would let the system start from any position.
- A faster arm, if the TA allows more than 0.2.
- A place for the human's captured pieces; today they must be kept off the arm's capture cells.
- Robustness of the detector to other light and to hands over the board.

## 8. What I do not know (please fill in)

- Who printed the pieces and the sheet, who built the platform and the camera mount, and anything
  else done outside the repository.
- Julian: what else you did on the arm side that should be credited.
- Eric: whether `chessboard_v4.sdf` / `spawn.py` have been run with the arm in Gazebo.
- Hao: whether the YOLO detector has been tried on photos of the printed pieces.
- Still to ask the TA: what the emergency stop does to the arm, whether more than 0.2 velocity
  scaling is allowed for the final, and the date of the final.

## 9. Where the code is

Everything below except `jog-branch` was merged into `main` on 2026-12-08, so the code and
the files under `docs/evidence/` can all be read on `main`. The branches are kept.

| Branch | Contents |
|---|---|
| `main` | Eric's CAD and v4 sheet; all the code and records of the rows below except `jog-branch` |
| `feature/mujoco-vision` | Hao's simulation |
| `jog-branch` | Atharva's detector and scanner |
| `feature/camera-occupancy` | the code that ran on the real arm on 2026-12-04 (everything of mine, on top of Hao's branch) |
| `real-arm-session-2026-12-01`, `real-arm-session-2026-12-04` | records of the two sessions on the real arm |
