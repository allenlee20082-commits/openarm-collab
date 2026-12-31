#!/bin/bash
# Offline only. Pass exact run path (absolute or from sim_reference).
set -eo pipefail
[[ "$#" == 1 ]] || { echo 'Pass exact run directory';exit 2; }
folder=$(realpath -e "$1")
cd "$(dirname "$0")/.."
[[ "$folder" == "$PWD/diagnostics/field/"* ]] || exit 2
sessions=("$folder"/ros/*_real)
[[ ${#sessions[@]} == 1 && -f "${sessions[0]}/controller.csv" ]] || exit 2
ros="${sessions[0]}"
flag=0
python3 diagnostics/decode_mit.py "$folder/wire" | tee "$folder/decode.log" || flag=1
python3 diagnostics/review_run.py "$ros" --wire "$folder/wire" | tee "$folder/review.log"
if [[ "$flag" == 0 ]]; then
    python3 diagnostics/wire_overlay.py "$ros" "$folder/wire" | tee "$folder/overlay.log"
fi
python3 motion_analysis.py "$ros" --side right
python3 motion_analysis.py "$ros" --side left
echo "Files: $folder. Examine flags and physical observations before interpreting."
exit "$flag"
