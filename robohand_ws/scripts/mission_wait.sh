#!/bin/bash
# Poll /api/state until the demo mission finishes (max 16 min).
for i in $(seq 1 96); do
  S=$(curl -s -m 5 http://localhost:8080/api/state)
  ST=$(echo "$S" | grep -oE '"status": *"[a-z]+"' | head -1 | grep -oE '[a-z]+"$' | tr -d '"')
  if [ "$ST" != "running" ]; then
    echo "FINISHED after ~$((i * 10))s"
    echo "$S"
    echo "--- mission log tail ---"
    tail -25 /tmp/rc_mission.log
    exit 0
  fi
  sleep 10
done
echo "STILL RUNNING after 16 min"
curl -s -m 5 http://localhost:8080/api/state
tail -10 /tmp/rc_mission.log
exit 1
