#!/bin/bash
# Training waves: up to 20 waves, each at most 20 real trips driven by the real robot code in the simulator,
# a few JVMs at once. After each wave the trips are criticised and the next wave tries another curve setting.
# Stop early with: touch training/batch/STOP     (the path page's Run simulator button does this)
cd "$(dirname "$0")/../.." || exit 1
mkdir -p training/batch
rm -f training/batch/STOP training/batch/paths.jsonl
MAX_WAVES=${MAX_WAVES:-20}
VARIANTS=6
echo running > training/batch/RUNNING
trap 'rm -f training/batch/RUNNING' EXIT
for ((w = 1; w <= MAX_WAVES; w++)); do
  [ -e training/batch/STOP ] && break
  params='{"handle":0.3333,"maxLeg":2.0}'
  [ -e training/batch/next-params.json ] && params=$(cat training/batch/next-params.json)
  handle=$(python3 -I -c "import json,sys;print(json.loads(sys.argv[1])['handle'])" "$params")
  maxleg=$(python3 -I -c "import json,sys;print(json.loads(sys.argv[1])['maxLeg'])" "$params")
  seed=$((1 + (w - 1) / VARIANTS))   # every setting of a round drives the same trips
  echo "wave $w: handle $handle, long-leg $maxleg, trips seed $seed"
  TRAINING=1 TRAINING_RUN=$(date +%s)$w TRAINING_WAVE=$w TRAINING_TRIPS=20 TRAINING_SEED=$seed BEZIER_HANDLE=$handle BEZIER_MAXLEG=$maxleg TRAIN_SHARDS=${TRAIN_SHARDS:-3} \
    nice -n 10 ./gradlew test -q --max-workers=${TRAIN_SHARDS:-3} > training/batch/gradle.log 2>&1
  python3 -I tools/training/analyze.py
done
