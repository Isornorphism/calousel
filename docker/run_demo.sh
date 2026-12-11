#!/usr/bin/env bash
# Headless Calousel demo (OSRR replication).
#   1. DiscoCal mono intrinsic calibration on the bundled calibration images (cam0, cam1),
#      compared against the shipped intrinsic_parameters.yaml.
#   2. "Fast smoke test": Calousel extrinsic optimisation from the shipped keyframes
#      (testbed_A, testbed_B) + upstream evaluate_testbed_results.py (GT: yaw 180 deg,
#      10 mm z displacement between A and B; paper Table II/III last rows).
#   3. If the rosbags are mounted at examples/data/rosbag/testbed_{A,B}.bag: full
#      keyframe extraction + optimisation (one-shot pipeline) and the same evaluation.
# Prints "[demo] RESULT: PASS|FAIL".
set -uo pipefail
cd /workspace
OUT=/tmp/calousel_demo
mkdir -p "$OUT"
RRE_MAX=${RRE_MAX:-3.0}     # deg
RTE_MAX=${RTE_MAX:-5.0}     # mm
STATUS=0

check_eval () {  # $1 = evaluation log
  python3 - "$1" "$RRE_MAX" "$RTE_MAX" <<'EOF'
import re, sys
txt = open(sys.argv[1]).read()
rre = [float(x) for x in re.findall(r"RRE:\s+([-\d.]+)", txt)]
rte = [float(x) for x in re.findall(r"error norm:\s+([-\d.]+)", txt)]
ok = len(rre) == 2 and len(rte) == 1 and max(rre) < float(sys.argv[2]) and rte[0] < float(sys.argv[3])
print(f"[demo] check: RRE={rre} deg (<{sys.argv[2]}), translation displacement error={rte} mm (<{sys.argv[3]}) -> {'ok' if ok else 'FAIL'}")
sys.exit(0 if ok else 1)
EOF
}

echo "[demo] ===== Stage 1: DiscoCal intrinsic calibration (bundled images) ====="
t0=$(date +%s)
for cam in cam0 cam1; do
  sed "s#results_path: .*#results_path: \"$OUT/intrinsic/$cam\"#" \
    examples/configs/discocal/discocal_$cam.yaml > "$OUT/discocal_$cam.yaml"
  sed -i 's#evaluation: true#evaluation: false#' "$OUT/discocal_$cam.yaml"
  ros2 run discocal run_mono.py "$OUT/discocal_$cam.yaml" > "$OUT/discocal_$cam.log" 2>&1 \
    || { echo "[demo] DiscoCal $cam failed"; tail -20 "$OUT/discocal_$cam.log"; STATUS=1; }
  tail -5 "$OUT/discocal_$cam.log"
done
python3 - "$OUT" <<'EOF' || STATUS=1
import sys, yaml
out = sys.argv[1]
bad = False
for cam in ("cam0", "cam1"):
    ref = yaml.safe_load(open(f"examples/output/intrinsic_results/{cam}/intrinsic_parameters.yaml"))["intrinsic_calibration"]
    new = yaml.safe_load(open(f"{out}/intrinsic/{cam}/intrinsic_parameters.yaml"))["intrinsic_calibration"]
    keys = ["fx", "fy", "cx", "cy", "skew", "d1", "d2", "d3"]
    print(f"[demo] {cam} intrinsics (new vs shipped): " + ", ".join(f"{k}={new[k]:.4g}/{ref[k]:.4g}" for k in keys))
    if max(abs(new[k] - ref[k]) for k in ["fx", "fy", "cx", "cy"]) > 5.0:
        bad = True
print("[demo] intrinsics match shipped values (|d f,c| <= 5 px)" if not bad else "[demo] intrinsics differ from shipped values")
sys.exit(1 if bad else 0)
EOF
echo "[demo] stage 1 time: $(( $(date +%s) - t0 )) s"

echo "[demo] ===== Stage 3: extrinsic optimisation from shipped keyframes (fast smoke test) ====="
t0=$(date +%s)
examples/scripts/run_optimize_extrinsics_examples.sh > "$OUT/optimize.log" 2>&1 \
  || { echo "[demo] optimisation failed"; tail -30 "$OUT/optimize.log"; STATUS=1; }
grep -iE "cost|summary|termination|iterations|reprojection|rmse" "$OUT/optimize.log" | head -40
python3 examples/scripts/evaluate_testbed_results.py | tee "$OUT/eval_fast.log"
check_eval "$OUT/eval_fast.log" || STATUS=1
echo "[demo] stage 3 time: $(( $(date +%s) - t0 )) s"
for c in testbed_A testbed_B; do
  echo "--- $c extrinsic_calibration_data.yaml (head)"; head -40 examples/output/extrinsic_results/$c/extrinsic_calibration_data.yaml; echo
done

if [ -f examples/data/rosbag/testbed_A.bag/metadata.yaml ] && [ -f examples/data/rosbag/testbed_B.bag/metadata.yaml ]; then
  echo "[demo] ===== Stages 2+3: one-shot pipeline from rosbags ====="
  t0=$(date +%s)
  for c in a b; do
    C=$(echo $c | tr a-z A-Z)
    sed -e "s#keyframe_result_dir: .*#keyframe_result_dir: \"$OUT/keyframes/testbed_$C\"#" \
        -e "s#extrinsic_result_dir: .*#extrinsic_result_dir: \"$OUT/extrinsic_full/testbed_$C\"#" \
        examples/configs/calousel/calousel_testbed_$c.yaml > "$OUT/calousel_testbed_$c.yaml"
    ros2 run calousel calousel_pipeline --config "$OUT/calousel_testbed_$c.yaml" > "$OUT/pipeline_$c.log" 2>&1 \
      || { echo "[demo] pipeline testbed_$C failed"; tail -30 "$OUT/pipeline_$c.log"; STATUS=1; }
    tail -15 "$OUT/pipeline_$c.log"
    for cam in cam0 cam1; do
      n_new=$(grep -m1 -o "num_keyframes: [0-9]*" "$OUT/keyframes/testbed_$C/$cam/keyframe_data.yaml" 2>/dev/null | grep -o "[0-9]*$")
      n_ref=$(grep -m1 -o "num_keyframes: [0-9]*" "examples/output/keyframe_results/testbed_$C/$cam/keyframe_data.yaml" | grep -o "[0-9]*$")
      echo "[demo] testbed_$C $cam keyframe entries: extracted=$n_new shipped=$n_ref"
    done
  done
  python3 examples/scripts/evaluate_testbed_results.py --results-dir "$OUT/extrinsic_full" | tee "$OUT/eval_full.log"
  check_eval "$OUT/eval_full.log" || STATUS=1
  echo "[demo] stages 2+3 time: $(( $(date +%s) - t0 )) s"
else
  echo "[demo] rosbags not mounted at examples/data/rosbag/testbed_{A,B}.bag: skipping keyframe extraction"
fi

if [ $STATUS -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $STATUS
