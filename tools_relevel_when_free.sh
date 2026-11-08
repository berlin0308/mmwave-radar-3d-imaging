#!/bin/bash
# Wait for a GPU that nobody else is on, then re-run DA3 for all four captures with the frame
# levelled onto gravity. Checks every 5 minutes, gives up after 12 hours. Re-checks the guard
# before every job, so a colleague who starts training mid-run is not crowded by the next one.
cd /home/christineh/Desktop/radar-camera-3d
LOG=out/da3_relevel.log
: > "$LOG"
exec >> "$LOG" 2>&1
NEED=16
DEADLINE=$(( $(date +%s) + 12*3600 ))

wait_for_gpu() {
  while :; do
    G=$(./tools_gpu_free.sh $NEED)
    if [ -n "$G" ]; then echo "$G"; return 0; fi
    [ "$(date +%s)" -ge "$DEADLINE" ] && return 1
    sleep 300
  done
}

echo "=== $(date '+%F %T') waiting for a free GPU (need ${NEED} GiB, nobody else on it) ==="
for JOB in "out/da3_scotty/poses96.npz out/da3_posed_n96_r504 1.2" \
           "out/da3_s1105/poses.npz out/da3_s1105 1.2" \
           "out/da3_plaza/poses.npz out/da3_plaza 35" \
           "out/da3_cut/poses.npz out/da3_cut 35"; do
  set -- $JOB
  G=$(wait_for_gpu) || { echo "gave up waiting at $(date '+%F %T')"; echo RELEVEL_TIMEOUT; exit 1; }
  echo "--- $(date '+%F %T') GPU $G: $2"
  CUDA_VISIBLE_DEVICES=$G nice -n 10 ~/miniconda3/envs/da3/bin/python \
      src/ext/obj_rgb/run_da3_posed.py "$1" --out-dir "$2" --radius "$3" 2>&1 \
    | grep -E "levelled|object.ply|OutOfMemory|Error"
done
echo "=== $(date '+%F %T') all four done ==="
echo RELEVEL_DONE
