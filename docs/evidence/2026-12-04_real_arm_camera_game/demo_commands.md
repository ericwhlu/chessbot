# Running the camera game on the lab bench: the commands, in order

Written 2026-12-04 from what was run that day. The numbers are that day's bench: sheet taped with
the playing area 5 mm from the plate edge, on the 17.7 mm platform, rank 8 towards the arm, a-file
on the arm's right. **If the sheet has moved, measure `m` again: `board_x = 0.1524 + m + 0.32`.**

That day these were typed through `docker exec` with an environment file; the interactive
form below (a shell opened with `docker exec -it chess bash`) was **not** run as written. The
shell of the course image sources ROS and sets `$ROBOT_IP` by itself.

## Before

- A TA or lab staff present, a hand on the emergency stop.
- The arm at **Home** (Kinova web application, then close it) or folded at our own RETRACT pose,
  where it was left. Not Kinova's built-in Retract.
- **No other container may be driving the arm** (`docker ps`: only `chess`). A second driver gives
  `WRONG_SERVOING_MODE` at bring-up.
- Start position on the board; nothing on the four tags; the capture cells empty.
- The lab PC is wiped at power-off: clone again and build again every time.

## 0. Repository (host shell)

    gh auth login
    gh repo clone ericwhlu/chessbot /home/labuser/chessbot
    git -C /home/labuser/chessbot switch feature/camera-occupancy

## 1. Container, with the camera (terminal 1, stays open)

    xhost +local:docker
    docker run --rm -it --name chess --net=host --gpus all --device /dev/video0 -e DISPLAY=$DISPLAY -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v /home/labuser/chessbot:/chessbot ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest

In that shell, once per container (needs the network; about two minutes):

    bash /chessbot/ros2_ws/src/chess_brain/scripts/setup_deps.sh
    cd /chessbot/ros2_ws && colcon build --symlink-install --packages-select chess_brain

## 2. The arm (terminal 2: `docker exec -it chess bash`)

    kinova-moveit

Wait for `You can start planning now!`. RViz must show the arm as it stands.

## 3. The camera (terminal 3: `docker exec -it chess bash`)

    source /chessbot/ros2_ws/install/setup.bash
    ros2 run chess_brain webcam_node --ros-args -p rate:=4.0

## 4. The game (terminal 4: `docker exec -it chess bash`). Starting it moves the arm to RETRACT.

    source /chessbot/ros2_ws/install/setup.bash
    ros2 launch chess_brain robot.launch.py executor:=chess_brain.kinova_executor:pick_and_place \
        square_size:=0.04 board_x:=0.4774 board_y:=-0.16 board_yaw_deg:=90.0 surface_z:=-0.045 offboard_drop:=0.0 \
        discard_layout:=cells \
        open_position:=0.58 grip_gap:=0.029 grip_piece_radius:=0.010 missed_reading:=0.80 \
        grip_height:=0.010 gripper_length:=0.168 grasp_check:=false \
        park:=retract observation:=occupancy detector:=chess_brain.tag_color_detector:detect period:=0.5 stable_time:=1.5

Read the start-up lines before touching the board:

- `kinova_executor: Settings(gripper_length=0.168, grip_height=0.01, ... open_position=0.58, ... grasp_check=False, ... park='retract', ...)`
- `arm_adapter ready: ... a1 at (0.457, -0.140, -0.0450), h8 at (0.177, 0.140, -0.0450); ... looking at the board before moving: occupancy; captured pieces: the sheet's 28 capture cells, the first at (0.377, -0.220, -0.0450)`
- `vision_adapter ready: detector chess_brain.tag_color_detector:detect; output occupancy; ...`
- `status: wait_human / waiting_human`: the camera has seen the start position, the game is on.

(`discard_layout:=cells` is in the capture-cell commit; on `1e445fe` alone use
`discard_x:=-0.05 discard_y:=0.07` instead, which holds five captured pieces at most.)

## 5. Playing

- You are white (orange). Make a move, take the hand away. About two seconds later the log shows
  `human played ...`, then the arm moves by itself and goes back to RETRACT (47-51 s; a capture 101 s).
- Wait until the arm is folded again before you reach in.
- Your captures: take the purple piece off the sheet (not into the a-file side's capture cells, the
  arm fills those; never onto a tag).
- `illegal_move ... matches no legal move`: the camera saw something that is no legal move (an arm
  or sleeve over squares, a piece between squares). It keeps waiting; put the board right.
- Optional terminal 5, to read the status and to answer a question:
  `source /chessbot/ros2_ws/install/setup.bash; ros2 run chess_brain operator_node`.
  `ambiguous_move`: type `move <uci>` (one piece could capture on two squares; a promotion).

## 6. End

Ctrl-C in terminal 4 while the arm is folded (it stays at RETRACT), then terminal 3, then terminal 2.

## Not covered by what was run on 2026-12-04

Promotion (the arm cannot; no spare queens), en passant, castling inside a game (the arm's castling
motion was run once as a test command), a game longer than 11 moves, other light than that evening's,
a capture cell beyond the sixth, the cells beside the h-file.
