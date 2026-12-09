# Values measured in this session (2026-12-01)

| What | Value |
|---|---|
| Computer and image that drove the arm | lab bench PC (Ubuntu 24.04, x86_64); kinova-jazzy-latest built 2026-10-15 |
| What the emergency stop does to the arm | not found out: the stop was never pressed, and the TA's answer was not obtained |
| `s` square size (m) | 0.040 (as told by David; the 8-square span was not reported) |
| `t` board thickness (m) | 0.002: paper (about 0) on a plastic sheet "2 mm" (said by David, not measured); robot plate and board both stand on the same cutting mat |
| `m` plate edge to playing area (m) | 0.016 (David, "about 16 mm", at step 5; webcam picture: 13-17 mm). Steps 3 and 5 ran with 0.020 |
| `c` sideways offset (m) | 0 asked for; "placed as required" (David), no measured number |
| Widest piece head, stem (mm) | 11 mm at the widest above the base (David, caliper); pawn 37 mm tall |
| `board_x`, `board_y`, `board_yaw_deg`, `surface_z` after step 5 | 0.4884, -0.16, 90, -0.0607; plus gripper_length 0.168 (default 0.157) |
| Fingertip width at 0.0 / 0.3 / 0.4 / 0.5 / 0.6 / 0.7 (mm) | 150 / 90-93 / 65 / 45 / 24 / 5; also 0.56: 33, 0.58: 29 |
| `open_position` and its width (`grip_gap`) | 0.58, 29 mm (0.029) |
| Reading closed on nothing (`empty`) | 0.800 (0.8000, 0.8000, 0.7999) |
| Readings on pawn / rook / knight / bishop / queen / king | 0.8007 (twice) / 0.8017 / 0.8008 / not taken / not taken / not taken; pawn, rook, knight held firmly when pulled |
| `missed_reading`; which of step 4's four conditions hold | 0.80 with grasp_check:=false; 1, 2, 4 hold, 3 does NOT (a held piece reads the same as nothing) |
| Fingertip height above the board at the grip (mm) | no number: by eye "right" / "perfect" with grip_height 0.018 (nominal 18 mm). At the 20-mm-too-high run on the far rank: "about 30" by eye where 34 was computed. At WORK (fingers 0.58), ruler: 157 mm, 167.7 expected -> fingertips 10.7 mm lower than the model; gripper_length 0.168 used from step 5 on (default 0.157) |
| `grip_height` if changed | 0.018 with gripper_length 0.168 (0.014 was "a little too low" on the far rank at step 6) |
| Seconds for one move, for one capture | 40-43 s (near and middle squares), 49-54 s (a1 -> h1), 53 s (h1 -> a8); capture 79 s (command to arm_done) |
| Camera, driver, image and camera-info topics | Logitech C920; no driver in the image (no usb_cam, no v4l2_camera); Part 2 not for today |
| Tag layout file; step 14 result on the three boards | not done |
| Steps passed / first step that failed and why | 0 passed; 1 placed, not measured (see rows above); 2 passed (single launch); 3 passed at surface_z -0.0627 and -0.0607, also at grip_height 0.012 and 0.015; 4 done: condition 3 fails -> grasp_check off, step 9 not possible; 5 passed after correcting board_x and gripper_length; 6 passed (grip_height 0.018); 7 done for six piece types (rook and queen up to 7 mm off, see step_07); 8 not in its own form, picks with 4-5 neighbours ok; 9 not possible; 10 passed (d4 x c5); also a1 -> h1 and h1 -> a8 with a piece: ok; 11 not done (needs the 32 pieces, only some orange ones exist); no motion command failed (22 commands, every arm_done ok); arm left folded at RETRACT |
