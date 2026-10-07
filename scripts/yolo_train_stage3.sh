#!/bin/bash
# Stage 3: trains the three models one after another (batch 8: batch 16 runs out of memory at imgsz 1280 on
# the 8 GB RTX 4060), stopping at the first failure. Logs to ~/thesis_data/yolo_train/runs_<name>.log and
# ~/thesis_data/yolo_train/stage3_train.log.
#   main_seedA          datasets/main          seed 0
#   main_seedB          datasets/main          seed 1
#   slivers_kept_seedA  datasets/slivers_kept  seed 0
# Usage: yolo_train_stage3.sh
HERE=$(dirname "$(readlink -f "$0")")
cd ~/thesis_data/yolo_train || exit 1
source ~/venvs/yolo_eval/bin/activate
LOG=stage3_train.log
for spec in "datasets/main main_seedA 0" "datasets/main main_seedB 1" "datasets/slivers_kept slivers_kept_seedA 0"; do
  set -- $spec
  [ -e "runs/$2" ] && { echo "$(date +%T) runs/$2 exists: STOP (move it aside first)" | tee -a $LOG; exit 1; }
  echo "$(date +%T) start $2" | tee -a $LOG
  python "$HERE/yolo_train.py" "$1" "$2" "$3" 8 > "runs_$2.log" 2>&1 || { echo "$(date +%T) $2 FAILED" | tee -a $LOG; tail -5 "runs_$2.log"; exit 1; }
  echo "$(date +%T) done $2: $(grep TRAIN_INFO "runs_$2.log" | grep -oE '"(wall_s|epochs_trained|effective_batch)": [0-9.]+' | tr '\n' ' ')" | tee -a $LOG
done
echo "$(date +%T) all three runs finished" | tee -a $LOG
