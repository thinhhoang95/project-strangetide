#!/bin/bash
# Runs the NLP (sgn-han command, generic over --scenario) on every scenario file.
B="$1"; cd /c/Users/hoang/stwt/integ
export STRANGETIDE_AIRAC_DIR=D:/project-strangetide/airac/airac
export PATH="/d/opt/strangetide-nlp/Lib/site-packages/casadi:/c/Strawberry/c/bin:$PATH"
EXE=build/windows-mingw-nlp/strangetide_nlp_experiments.exe
for f in data/scenarios/*.json; do
  n=$(basename $f .json); mkdir -p "$B/$n"; t0=$(date +%s)
  timeout 900 $EXE sgn-han --scenario $f --refine 1 --out "$B/$n" > "$B/$n/stdout.txt" 2>&1; rc=$?
  t1=$(date +%s); echo "$n: exit $rc, $((t1-t0)) s" >> "$B/batch.log"
done
echo DONE >> "$B/batch.log"
