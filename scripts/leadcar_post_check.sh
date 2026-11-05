#!/bin/bash
# POST_CHECK of the lead-car study (2026-11-05; paired_record.sh calls it with <run_dir> <suv|nosuv>):
#   suv_presence_check.py (SUV on the whole SUV drive; removal confirmed and no SUV odometry on the NO-SUV drive), and on SUV
#   drives samedir_check.py with the SUV spawn -6.556 -0.8 0: fails on any true-pose sample with the 2-D footprint gap <= 0
#   (contact) or a car not at rest at the end. Output kept in <run_dir>/drive_check.txt. Exit 1 = drive unusable.
HERE=$(dirname "$(readlink -f "$0")")
D=$1; M=$2
python3 "$HERE/suv_presence_check.py" "$D" "$M" 2>&1 | grep -v rosbag2_storage | tee "$D/drive_check.txt"
[ "${PIPESTATUS[0]}" -eq 0 ] || exit 1
[ "$M" = suv ] || exit 0
python3 "$HERE/samedir_check.py" "$D" -6.556 -0.8 0 2>&1 | grep -v rosbag2_storage >> "$D/drive_check.txt"
grep -q "samples with gap <= 0: 0;\?$\|samples with gap <= 0: 0$" "$D/drive_check.txt" || { echo "contact or no gap line"; exit 1; }
grep -q "rest at the end: ego True, SUV True" "$D/drive_check.txt" || { echo "not at rest at the end"; exit 1; }
echo "drive check ok: $(grep -o 'min [0-9.-]* m at t [0-9.]* s' "$D/drive_check.txt" | head -1)"
