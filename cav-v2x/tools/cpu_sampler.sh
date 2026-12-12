#!/usr/bin/env bash
# Sample per-process CPU (lifetime average, %) of the testbed nodes every 20 s while a testbed container runs.
# Usage (5E): tools/cpu_sampler.sh /tmp/cpu.log & DUR=120 SEEDS=1 PREFIX=e5 ... tools/run_experiment.sh; wait
# ps %cpu is the lifetime average of each process; the last sample of a run is its figure.
IMG=ghcr.io/autowarefoundation/autoware:latest-humble-runtime-cuda; out=$1
until docker ps -q --filter ancestor=$IMG | grep -q .; do sleep 1; done
while c=$(docker ps -q --filter ancestor=$IMG | head -1); [ -n "$c" ]; do
  sleep 20; docker exec $c ps -eo pcpu,rss,etimes,args 2>/dev/null | grep -E "obu_emulator|attack_injector|channel_emulator|ego_app|bag record" | grep -v grep | awk -v t=$(date +%T) '{print t, $1, int($2/1024)"MB", $3"s", $5, $6, $7}' >> $out
done
