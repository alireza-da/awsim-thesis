#!/usr/bin/env bash
# Seeded closed-loop runs in AWSIM: traffic seed x attack x attacker fraction, one recorded bag each.
# Needs Unity open on the project with the ClaudeBridge server (port 17932, tools/unity_bridge.py).
# For each run: set the Dense scene's TrafficSimulator _seed, Play, launch the testbed with
# record:=true for DUR s, then rename the bag to bags/${PREFIX}_seed${N}_${TAG or attack_fraction}.
# Stops below 3 GB free; skips bags that exist; resets the scene seed to 0 at the end.
#
#   5C honest (c5w_*):  PREFIX=c5w ATTACKS=none FRACS=0.0 TAG=intent tools/run_experiment.sh
#                       PREFIX=c5w ATTACKS=none FRACS=0.0 TAG=status CFG=/ws/src/cav_v2x/config/experiments/status_only.yaml tools/run_experiment.sh
#   5D attacked (d5_*): PREFIX=d5 tools/run_experiment.sh
#   5D lures (l5_*):    PREFIX=l5 ATTACKS="intent_shift const_speed_offset" FRACS=1.0 CFG=/ws/src/cav_v2x/config/experiments/lure_speed.yaml tools/run_experiment.sh
#
# Then: ./dev.sh python3 tools/check_closed_loop.py bags/${PREFIX}_*
#
# Bags are archived zstd-compressed (about 15x, lossless). To read one: zstd -d -k bags/<bag>/*.db3.zst,
# then rm bags/<bag>/*.db3 when done. Archive new ones with: zstd -T0 -10 --rm bags/<bag>/*.db3
set -u
W=$(cd "$(dirname "$0")/.." && pwd); B="python3 $W/tools/unity_bridge.py"
IMG=ghcr.io/autowarefoundation/autoware:latest-humble-runtime-cuda
SCENE=Assets/Awsim/Scenes/AutowareSimulationURPDense.unity; DUR=${DUR:-300}
SEED_LINE=$(grep -n "^  _seed: " "$W/../$SCENE" | cut -d: -f1)        # TrafficSimulator seed
cd "$W/.."
set_seed() {    # edit the scene file while another scene is open, so Unity reloads it
  $B stop >/dev/null; sleep 2
  $B open_scene '{"path":"Assets/Awsim/Scenes/AutowareSimulationURPDemo.unity"}' >/dev/null
  sed -i "${SEED_LINE}s/  _seed: .*/  _seed: $1/" $SCENE
  $B open_scene "{\"path\":\"$SCENE\"}" >/dev/null
}
for seed in ${SEEDS:-1 2 3 4}; do
  for atk in ${ATTACKS:-intent_shift const_pos_offset ghost_sybil}; do
    for frac in ${FRACS:-0.1 0.3}; do
      free=$(df --output=avail -BG $W | tail -1 | tr -dc 0-9)
      [ "$free" -lt 3 ] && { echo "STOP: only ${free} GB free"; break 3; }
      name=${PREFIX:-run}_seed${seed}_${TAG:-${atk}_${frac}}
      [ -d $W/bags/$name ] && { echo "skip $name (exists)"; continue; }
      set_seed $seed
      $B play >/dev/null; for i in $(seq 1 60); do $B status 2>/dev/null | grep -q '"is_playing": true' && break; sleep 1; done; sleep 3
      before=$(ls $W/bags)
      ( sleep $DUR; docker ps -q --filter ancestor=$IMG | xargs -r docker stop >/dev/null ) &
      (cd $W && ./dev.sh "ros2 launch cav_v2x testbed.launch.py record:=true attack:=$atk attacker_fraction:=$frac ${CFG:+config:=$CFG}" > /tmp/$name.log 2>&1)
      wait
      new=$(comm -13 <(echo "$before") <(ls $W/bags) | head -1)
      [ -n "$new" ] && mv $W/bags/$new $W/bags/$name
      echo "$(date +%H:%M) $name ($(du -sh $W/bags/$name 2>/dev/null | cut -f1)) $(grep -o 'attackers active: \[[^]]*\]' /tmp/$name.log | tail -1 | cut -c1-80)"
    done
  done
done
set_seed 0
echo "DONE; scene seed reset: $(sed -n ${SEED_LINE}p $SCENE)"
