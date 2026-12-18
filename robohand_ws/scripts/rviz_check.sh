#!/bin/bash
A=$(grep -c 'Message Filter dropping' /tmp/rviz.log)
sleep 12
B=$(grep -c 'Message Filter dropping' /tmp/rviz.log)
echo "drops: $A -> $B (stable = startup transients only)"
tail -2 /tmp/rviz.log
