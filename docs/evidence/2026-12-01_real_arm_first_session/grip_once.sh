#!/bin/bash
# Sends ONE gripper goal (only the fingers move) and appends the command and its output to step_04_gripper.txt.
# Usage: grip_once.sh <position 0.0..0.8> "<note>"      One call = one command; a go from David before every call.
D="$(dirname "$0")"; O="$D/step_04_gripper.txt"; P="$1"; NOTE="$2"
read_finger() { docker exec chess bash -c 'source /tmp/chess_env.sh; timeout 15 ros2 topic echo /joint_states --once 2>/dev/null | grep -A 7 "^position" | tail -1'; }
{
  echo; echo "---- $(date '+%T')  $NOTE"
  echo "finger reading before (/joint_states):$(read_finger)"
  echo "\$ ros2 action send_goal /gen3_lite_2f_gripper_controller/gripper_cmd control_msgs/action/GripperCommand \"{command: {position: $P, max_effort: 0.0}}\""
  docker exec chess bash -c "source /tmp/chess_env.sh; timeout 30 ros2 action send_goal /gen3_lite_2f_gripper_controller/gripper_cmd control_msgs/action/GripperCommand '{command: {position: $P, max_effort: 0.0}}'; echo \"exit code: \$?\""
  echo "finger reading after  (/joint_states):$(read_finger)   at $(date '+%T')"
} 2>&1 | tee -a "$O" | tail -22
