#!/bin/bash
# 2026-12-07: instrument classes at 1280x960 (same steps per class as the
# 2026-12-02 session: empty table -> Enter, put the part -> Enter, SPACE per
# shot). q = skip to the next class. Arm at park, vision nodes stopped.
# Usage: capture_tools7_hd.sh [shots, default 25] [label[:shots] ...]
#   no labels = all 7 + none.   e.g.  capture_tools7_hd.sh 25 hex_key scissors:17
N=${1:-25}; shift
cd "$(dirname "$0")"
declare -A MAXOBJ=([scissors]=2 [pen]=3 [needle_file]=2 [modeling_tool]=2 [hex_key]=1 [tweezers]=1 [spatula]=2)
# hex_key: the shiny short leg blends into the plate and the outline splits
# in two -> more sensitive threshold + join pieces further apart ([ ] keys live)
declare -A CLOSE=([hex_key]=33)
declare -A THRESH=([hex_key]=9)
[ $# -eq 0 ] && set -- scissors pen needle_file modeling_tool hex_key tweezers spatula none:10
for item in "$@"; do
  label=${item%%:*}; n=$N; [[ $item == *:* ]] && n=${item##*:}
  echo; echo "=================  $label  ($n shots)  ================="
  if [ "$label" = none ]; then
    ~/yolo-env/bin/python -u capture_autolabel.py --label none --count "$n" 2> >(grep -v 'Corrupt JPEG\|QFont\|Qt no longer' >&2)
  else
    ~/yolo-env/bin/python -u capture_autolabel.py --label "$label" --count "$n" --diff-thresh "${THRESH[$label]:-15}" \
        --close "${CLOSE[$label]:-25}" --frag-ratio 0 --max-objects "${MAXOBJ[$label]}" \
        2> >(grep -v 'Corrupt JPEG\|QFont\|Qt no longer' >&2)
  fi
done
echo "ALL DONE -> ~/kuka_dataset/tools7_hd"
