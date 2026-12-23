#!/bin/bash
PIDS=$(ps -eo pid,args | grep -E "ros2 launch s1_stack|lib/(lane_trace|obs_evade|sign_detect|s1_stack)/|ros2 run (obs_evade|lane_trace|sign_detect)|from (lane_trace|obs_evade)\.|ros2 bag record|frame_saver|usb_cam|sllidar|joy_node" | grep -v grep | awk '{print $1}')
kill -INT $PIDS 2>/dev/null; sleep 4; kill -TERM $PIDS 2>/dev/null; sleep 2; kill -KILL $PIDS 2>/dev/null
echo "정리 끝, 남은: $(ps -eo args | grep -cE '[l]ane_trace|[o]bs_evade|[s]1_stack')"
