#!/bin/bash
# Jeden test misji odstawienia platformy w symulacji headless (osobna instancja).
#
#   scripts/sim_dropoff_test.sh [-i ID] [-r RTF] [-s KROK_FIZYKI] [-m MISJE] [-o KATALOG_LOGOW] [-t TIMEOUT_S]
#
# -m MISJE: kilka misji w jednej instancji (start Gazebo + Nav2 ok. 40 s robi sie raz). Miedzy
# misjami robot i platforma sa przestawiane na start (gz set_pose) i AMCL dostaje initialpose.
#
# Instancja ID dostaje wlasne ROS_DOMAIN_ID (50+ID) i GZ_PARTITION (my_bot_ID), wiec kilka
# testow moze isc rownolegle (scripts/sim_dropoff_parallel.sh) i nie widzi sie nawzajem
# ani symulacji uzytkownika. Na koncu wypisuje jedna linie WYNIK i sprzata swoje procesy.
#
# Sukces = misja zakonczona i platforma lezy na stacji: <= 2 cm od pozycji z CAD
# (x 1.756, y 2.034 w swiecie obstacles), z 0.146 +- 5 mm.

ID=0; RTF=1.0; STEP=0.001; M=1; OUT=""; TMO=300
while getopts "i:r:s:m:o:t:" o; do
  case $o in i) ID=$OPTARG;; r) RTF=$OPTARG;; s) STEP=$OPTARG;; m) M=$OPTARG;; o) OUT=$OPTARG;; t) TMO=$OPTARG;; *) exit 2;; esac
done
OUT=${OUT:-/tmp/my_bot_test_$ID}
mkdir -p "$OUT"

source /opt/ros/jazzy/setup.bash
source ~/dev_ws/install/setup.bash
export ROS_DOMAIN_ID=$((50 + ID))
export GZ_PARTITION=my_bot_$ID
export ROS_LOG_DIR=$OUT/roslog

PGIDS=()
cleanup() {
  for g in "${PGIDS[@]}"; do kill -INT -- -"$g" 2>/dev/null; done
  sleep 8
  for g in "${PGIDS[@]}"; do kill -KILL -- -"$g" 2>/dev/null; done
}
trap cleanup EXIT

start() {  # start <log> <polecenie...> - w nowej grupie procesow
  local log=$1; shift
  setsid "$@" > "$OUT/$log" 2>&1 &
  PGIDS+=($!)
}

result() {  # blad startu - jedna linia za wszystkie misje
  echo "WYNIK id=$ID rtf=$RTF step=$STEP ZLE $*" | tee "$OUT/wynik.txt"
  exit 0
}

T0=$(date +%s)
start sim.log ros2 launch my_bot launch_sim.launch.py headless:=true rtf:=$RTF step:=$STEP
until grep -a -q "activated joint_broad" "$OUT/sim.log" || (( $(date +%s) - T0 > 120 )); do sleep 1; done
grep -a -q "activated joint_broad" "$OUT/sim.log" || result "BLAD start symulacji"
sleep 3

start nav.log ros2 launch my_bot nav_sim.launch.py rviz:=false
for i in $(seq 1 60); do
  ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}, covariance: [0.05,0,0,0,0,0, 0,0.05,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}" >/dev/null 2>&1
  grep -a -q "Setting pose" "$OUT/nav.log" && break
  sleep 1
done
until [ "$(grep -a -c 'Managed nodes are active' "$OUT/nav.log")" -ge 2 ] || grep -a -q "Aborting bringup" "$OUT/nav.log" \
      || (( $(date +%s) - T0 > 240 )); do sleep 1; done
[ "$(grep -a -c 'Managed nodes are active' "$OUT/nav.log")" -ge 2 ] || result "BLAD start Nav2"

initpose() {
  ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}, covariance: [0.05,0,0,0,0,0, 0,0.05,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}" >/dev/null 2>&1
}

setpose() {  # setpose <model> <x> <y> <z> - yaw 0
  gz service -s /world/empty/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\", position: {x: $2, y: $3, z: $4}, orientation: {w: 1.0}" >/dev/null
}

RTF_REAL=$(timeout 6 gz topic -e -t /stats -n 3 | grep real_time_factor | tail -1 | awk '{printf "%.2f", $2}')
: > "$OUT/wynik.txt"
for ((k = 1; k <= M; k++)); do
  if (( k > 1 )); then
    # reset sceny: robot na start, platforma na szynach opuszczonej windy (jak spawn w launch_sim)
    setpose robot 0 0 0
    sleep 1
    setpose platforma 0 0 0.128
    sleep 2
    initpose; sleep 1; initpose
    sleep 1
    # odometria nie wie o teleportacji - przeszkody z poprzedniej misji zostaja w costmapach
    # ("Start occupied" w planerze), wiec czyscimy obie
    for c in global_costmap/clear_entirely_global_costmap local_costmap/clear_entirely_local_costmap; do
      ros2 service call /$c nav2_msgs/srv/ClearEntireCostmap "{}" >/dev/null 2>&1
    done
    sleep 2
  fi
  T1=$(date +%s.%N)
  timeout "$TMO" ros2 run my_bot platform_dropoff.py --ros-args -p use_sim_time:=true > "$OUT/mission_$k.log" 2>&1
  MRC=$?
  T2=$(date +%s.%N)
  DT=$(echo "$T2 - $T1" | bc | xargs printf "%.0f")

  POSE=""
  for try in 1 2 3 4 5; do  # pod obciazeniem gz model potrafi nie odpowiedziec
    POSE=$(gz model -m platforma -p 2>/dev/null | grep -A1 'Pose' | tail -1 | tr -d '[]')
    [ -n "$POSE" ] && break
    sleep 2
  done
  read -r PX PY PZ <<< "$POSE"
  EVAL=$(python3 -c "
import math
x,y,z=$PX,$PY,$PZ
d=math.hypot(x-1.756,y-2.034)
ok=d<=0.02 and abs(z-0.146)<=0.005
print(('OK' if ok else 'ZLE')+f' platforma_odchylka={d*100:.1f}cm z={z:.3f}')" 2>/dev/null || echo "ZLE brak_pozy_platformy")

  if [ $MRC -eq 0 ]; then
    LINE="$EVAL misja=ok czas=${DT}s"
  else
    ERR=$(grep -a -o "kod [0-9?]*" "$OUT/mission_$k.log" | tail -1)
    LINE="ZLE misja=blad(${ERR:-rc $MRC}) $EVAL czas=${DT}s"
  fi
  echo "WYNIK id=$ID misja=$k/$M rtf=$RTF step=$STEP $LINE rtf_real=$RTF_REAL" | tee -a "$OUT/wynik.txt"
done
echo "instancja $ID gotowa po $(( $(date +%s) - T0 )) s"
