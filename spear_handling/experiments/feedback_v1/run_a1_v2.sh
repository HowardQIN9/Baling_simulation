#!/usr/bin/env bash
# A1 v2 unattended run: E1 (80 runs) -> choose level -> E2 (300 runs) -> summary.md
set -u
cd "$(dirname "$0")/../../.."
OUT=results/exp_a1_v2
PY=.venv/bin/python
HERE=spear_handling/experiments/feedback_v1
echo "[$(date)] E1 start"
$PY -B $HERE/batch.py --output $OUT --a1-e1 --workers 6
LEVEL=$(cd $HERE && ../../../$PY -B a1_v2.py ../../../$OUT --choose)
echo "[$(date)] E1 done, E2 level = $LEVEL"
$PY -B $HERE/a1_v2.py $OUT
$PY -B $HERE/batch.py --output $OUT --a1-e2-level "$LEVEL" --workers 6
echo "[$(date)] E2 done"
$PY -B $HERE/a1_v2.py $OUT
echo "[$(date)] summary written to $OUT/summary.md"
