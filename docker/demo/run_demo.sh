#!/bin/bash
# Headless, self-terminating LI-Init demo.
#  1. fetch one of the authors' test bags (Google Drive, ~210 MB) into $DEMO_DATA (cached if mounted),
#  2. `rosbag reindex` it (the published bags are unindexed),
#  3. start roscore on $ROS_MASTER_PORT, launch li_init headless, play the bag,
#  4. parse the [Final Result] block and compare the estimated IMU-LiDAR time lag with the
#     artificial delay injected in the bag (bag name: avia_<N>ms_indoor).
# Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
set -u
source /opt/ros/melodic/setup.bash
source /home/catkin_ws/devel/setup.bash

DEMO_BAG=${DEMO_BAG:-avia_500ms_indoor}
DEMO_DATA=${DEMO_DATA:-/data}
DEMO_RATE=${DEMO_RATE:-1.0}
DEMO_LAG_TOL=${DEMO_LAG_TOL:-0.05}     # s, tolerance on the time lag estimate
DEMO_ROT_TOL=${DEMO_ROT_TOL:-3.0}      # deg, initial rotation vs. identity (Livox built-in IMU is aligned with the LiDAR)
ROS_MASTER_PORT=${ROS_MASTER_PORT:-11355}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT}
export ROS_HOSTNAME=localhost

declare -A IDS=(
  [avia_50ms_indoor]=1u0AiZmQG5_tKZxOAI-DguyBjHRfaG0g7
  [avia_100ms_indoor]=1HySjZIpt5Xdw9LKyO1FcP_uc_1Mu-_r2
  [avia_500ms_indoor]=1ZeuSIpWd86Q8NVRIMAVxI6zdKaWPDgUS
  [mid360_50ms_delay]=1pyBlQcK9OVEaJs-NQMlextnb5TDIFs1P
  [mid360_100ms_delay]=1As9h6fYExmIBJIgFDbRHppRTfeW4tj71
  [mid360_500ms_delay]=11a-UZRpomzzDahZU2U_dRRYu614KPvPd
)

mkdir -p "$DEMO_DATA/reindexed"
RAW="$DEMO_DATA/$DEMO_BAG.bag"
BAG="$DEMO_DATA/reindexed/$DEMO_BAG.bag"
if [ ! -s "$BAG" ]; then
  if [ ! -s "$RAW" ]; then
    id=${IDS[$DEMO_BAG]:-}
    [ -z "$id" ] && { echo "[demo] unknown bag $DEMO_BAG"; echo "[demo] RESULT: FAIL"; exit 1; }
    echo "[demo] downloading $DEMO_BAG.bag from the authors' Google Drive folder ..."
    wget -q -O "$RAW" "https://drive.usercontent.google.com/download?id=$id&export=download&confirm=t" \
      || { rm -f "$RAW"; echo "[demo] download failed"; echo "[demo] RESULT: FAIL"; exit 1; }
  fi
  echo "[demo] reindexing $RAW (published bags have no index) ..."
  rosbag reindex --output-dir="$DEMO_DATA/reindexed" "$RAW" > /dev/null 2>&1
fi
rosbag info "$BAG" | sed -n '1,4p;/topics/,$p'

# expected delay from bag name (e.g. avia_500ms_indoor -> 0.5 s)
EXPECTED=$(echo "$DEMO_BAG" | sed -n 's/.*_\([0-9]\+\)ms.*/\1/p')

roscore -p "$ROS_MASTER_PORT" > /tmp/roscore.log 2>&1 &
until rostopic list > /dev/null 2>&1; do sleep 0.5; done

RESULT_FILE=/home/catkin_ws/src/LiDAR_IMU_Init/result/Initialization_result.txt
rm -f "$RESULT_FILE"   # drop the copy shipped in the repo, so only this run counts
LOG=/tmp/li_init.log
roslaunch --wait /home/catkin_ws/src/LiDAR_IMU_Init/docker/demo/li_init_demo.launch "$@" > "$LOG" 2>&1 &
LAUNCH_PID=$!
sleep 3
echo "[demo] playing bag at rate $DEMO_RATE ..."
rosbag play -q -r "$DEMO_RATE" "$BAG"
sleep 3
echo "[demo] bag finished, stopping li_init"
kill -INT $LAUNCH_PID; wait $LAUNCH_PID 2>/dev/null
kill %1 2>/dev/null

# strip ANSI escapes for readability
sed -r 's/\x1B\[[0-9;]*[A-Za-z]//g' "$LOG" > /tmp/li_init.clean.log
echo "================ li_init output (excerpt) ================"
grep -E "Initialization\]|Final Result|Refinement|written to|WARN|Exit|Time Lag|Rotation|Translation|Bias|Gravity" /tmp/li_init.clean.log | grep -v "Online Refinement:" | tail -40
echo "================ $RESULT_FILE ================"
cat "$RESULT_FILE" 2>/dev/null

LAG=$(grep "Time Lag IMU to LiDAR" /tmp/li_init.clean.log | tail -1 | sed -n 's/.*= *\([-0-9.e]\+\) s.*/\1/p')
INIT_OK=$(grep -c "^Initialization result" "$RESULT_FILE" 2>/dev/null); INIT_OK=${INIT_OK:-0}
REFINE_OK=$(grep -c "^Refinement result" "$RESULT_FILE" 2>/dev/null); REFINE_OK=${REFINE_OK:-0}
echo "[demo] bag=$DEMO_BAG injected_delay=${EXPECTED:-?}ms estimated_time_lag=${LAG:-none}s init_written=$INIT_OK refinement_written=$REFINE_OK"

# initialization rotation (deg, Euler) from the result file
ROT=$(grep -m1 "^Rotation LiDAR to IMU" "$RESULT_FILE" 2>/dev/null | sed 's/.*= *//')
echo "[demo] initialization rotation LiDAR->IMU (deg) = ${ROT:-none} (tolerance ${DEMO_ROT_TOL} deg vs identity)"

PASS=0
if [ "$INIT_OK" -ge 1 ] && [ -n "$LAG" ] && [ -n "$ROT" ]; then
  PASS=$(python -c "
lag=$LAG; exp='${EXPECTED}'; rot=[float(x) for x in '$ROT'.split()]
ok_lag = (abs(abs(lag) - int(exp)/1000.0) <= $DEMO_LAG_TOL) if exp else True
ok_rot = max(abs(r) for r in rot) <= $DEMO_ROT_TOL
print(1 if ok_lag and ok_rot else 0)")
fi
if [ "$PASS" = 1 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
