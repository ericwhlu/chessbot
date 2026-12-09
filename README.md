# Chessbot CAD v4
Board and 32 loose pieces in the Fusion assembly frame. Origin is at the arm mounting face, +X toward the board. CAD slab spans X 160–480, Y −240 to +240, Z −50.8 to −45.8 mm. The board is static. Its visual geometry reproduces the true-size board with 36h11 IDs 0–3. Physics uses one box for the board and the supplied upright mesh for each piece. Piece mass (32 g each) and box-approximated inertia are simulation estimates. White is assigned to the far side. In CAD the near king occupies d8 and queen e8.

## Preview on the course VM
Unzip and enter this directory:
```bash
export GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sdf -k chessboard_v4.sdf
gz sim -r chessboard_v4.sdf
```

## Add to the running Lab 6 Gen3 Lite station
Start the normal arm station with a clear board area. In a ROS-sourced terminal, run from this directory:
```bash
gz service -l | grep '/create$'
python3 spawn.py --world YOUR_WORLD --base 0 0 0 0
```
Use the world name printed between /world/ and /create. Replace the four base values with the Gazebo-world X, Y, Z and yaw of the simulated arm mounting frame (meters, radians). Z points upward. Zero values apply only if the world origin coincides with the CAD arm base. Each piece is a separate dynamic entity. For consistent MoveIt and game coordinates, set square_size=0.040, board_x=0.480, board_y=-0.160, board_yaw_deg=90, surface_z=-0.0458 in base_link when it coincides with the CAD arm frame. Gazebo spawning alone does not register objects in MoveIt's planning scene.

## Physical board printing

The current v4 layout uses 40 mm squares. Use the [v4 true-size sheet](docs/Chessbot_480x320mm_True_Size.pdf) for this layout.

For the historical 400 mm board with 50 mm squares, see [board setup and printer calibration](docs/board_setup.md#printing). Its original PDF is for true 100% printing. A printer-specific V2 compensation PDF is also available; print and measure its test page before assembling that board.

[MuJoCo vision and contact-only pick-and-place demo](chessbot_sim/README.md)
