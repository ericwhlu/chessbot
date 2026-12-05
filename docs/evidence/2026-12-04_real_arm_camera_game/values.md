# Values of the session on the real arm, 2026-12-04

"David" = said by David at the bench (by eye or by ruler). Everything else was read
from logs, joint states or the webcam.

| What | Value |
|---|---|
| Computer and image | lab bench PC `gl-6-linux` (wiped at power-off: nothing of 2026-12-01 was left), course image `kinova-jazzy-latest` |
| People | David at the bench, a TA present (David) |
| Pieces | all 32, orange (white, David) and purple (black, the arm) (David; 16 + 16 seen by the camera) |
| Sheet | taped down (David); rank 8 and tags 0 / 1 towards the arm, a-file on the arm's right (camera) |
| `s` square size (m) | 0.040 (unchanged) |
| Under the sheet | a platform 17.7 mm thick, no 2 mm plastic sheet any more (David) |
| `m` plate edge to playing area (m) | 0.005 (David) |
| `board_x`, `board_y`, `board_yaw_deg` | 0.4774 (= 0.1524 + 0.005 + 0.32), -0.16, 90 |
| `surface_z` | -0.045 (= -0.0627 + 0.0177) |
| `offboard_drop` | 0.0: the capture cells are on the platform (David) |
| Raised pass, a1 -> h1 at +50 mm (ids 1, 2) | fingertips "60-70" mm above the board (68 computed), centred over a1 and h1 (David, by eye, on the second run; he did not watch the first) |
| `gripper_length`, `open_position`, `grip_gap`, `grip_piece_radius`, `missed_reading` | 0.168, 0.58, 0.029, 0.010, 0.80: the values of 2026-12-01, not measured again |
| `grasp_check` | false (as on 2026-12-01) |
| `grip_height` | **0.010**. 0.022 was tried first (ids 3, 4); David: "grip 12 mm lower"; at 0.010 (ids 5, 6): "perfect" (David, by eye). No ruler reading of the fingertip height |
| Rook d5 <-> d4 on d4 / d5 (camera, mm towards h, towards rank 1) | 0.022: +0.9, +1.7 and +2.4, +1.9. 0.010: -1.3, +3.4 and -0.3, +0.9 |
| Parking pose for the camera game | RETRACT (`park:=retract`): the whole board and the four tags are seen. At WORK the gripper hides c8-f8 |
| Camera | Logitech C920 above the board, 1920 x 1080 MJPG, `/dev/video0` passed to the container (`--device /dev/video0`); about 1.6 px per mm |
| Incomplete camera frames | about 3 in 100 (3472 dropped by `webcam_node` in about 55 minutes) |
| Detector thresholds (OpenCV HSV) | orange H 3-32, S >= 100, V >= 90; purple H 112-140, S >= 100, V >= 60; a square is occupied from 0.25 of its central 28 mm. Measured: pieces fill 0.41-0.85, empty squares 0.00-0.01; dark squares are H 92-108 |
| Vision timing | `webcam_node` 4 Hz, detection every 0.5 s (`period`), `stable_time` 1.5 s |
| Seconds for one move in the camera game | 47-51 s (8 moves, from `arm_actions` to `arm_done`, start and end at RETRACT); a capture 101 s (3 captures, with the look at the board in between) |
| Castling (test command, king then rook) | 97 s |
| Captured pieces | `discard_layout:=cells`: cells 1-6 tried (ids 8-10); pawns stood 1.5-7 mm from the cell centres (camera) |
| What the emergency stop does; speed allowed for the final; date of the final | not asked today |
