#!/bin/bash
# Sends ONE command to the arm node on /chessbot/arm_actions (the checklist's send()), then waits for its arm_done.
# Usage: send_once.sh <id> '<"actions": [...]>' <arm node log> <record file> "<note>"   One call = one command, after a go from David.
ID="$1"; ACTIONS="$2"; LOG="$3"; REC="$4"; NOTE="$5"
BEFORE=$(wc -l < "$LOG")
{ echo; echo "---- $(date '+%T')  id $ID  $NOTE"; echo "\$ send '$ACTIONS'    (id $ID)"; } >> "$REC"
T0=$(date +%s)
docker exec -i -e CMD_ID="$ID" -e CMD_ACTIONS="$ACTIONS" chess bash -s >> "$REC" 2>&1 <<'INNER'
source /tmp/chess_env.sh
ros2 topic pub --once /chessbot/arm_actions std_msgs/msg/String "{data: '{\"id\": $CMD_ID, \"move\": \"test\", $CMD_ACTIONS}'}" > /dev/null; echo "sent id $CMD_ID (ros2 topic pub exit $?)"
INNER
# wait for the answer, three minutes at most ("nothing ends by itself")
timeout 180 bash -c 'tail -n +"$2" -F "$1" 2>/dev/null | { grep -m1 -E "arm_done.*id $3[^0-9]|arm_done.*\"id\": $3[^0-9]" >/dev/null; pkill -P $$ tail; }' _ "$LOG" "$((BEFORE+1))" "$ID"
RC=$?; T1=$(date +%s)
{ echo "waited $((T1-T0)) s; $( [ $RC -eq 0 ] && echo 'arm_done seen' || echo 'NO arm_done within 3 minutes: treat as stuck, send nothing else' )"; echo "arm node log since the command:"; tail -n +"$((BEFORE+1))" "$LOG" | cut -c1-400; } >> "$REC"
tail -n +"$((BEFORE+1))" "$LOG" | cut -c1-400; echo "== waited $((T1-T0)) s, wait exit $RC"
