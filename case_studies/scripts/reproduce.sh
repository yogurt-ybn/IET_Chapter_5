#!/usr/bin/env bash
# Use a fresh clone and an exclusive Blocks instance, after the read-only RPC checks.
set -euo pipefail
: "${TRAIN_PY:?Specify Python with torch, numpy and scipy}"
: "${OUT:?Choose a new directory below results/runs}"
if [[ "$OUT" != results/runs/* || -e "$OUT" ]]; then
    echo "Choose an unused results/runs directory" >&2
    exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ACADOS_SOURCE_DIR="$PWD/.local/acados" PYTHONPATH="$PWD/src:$PWD"
S=case_studies/scripts
mkdir -p "$OUT/data"
run_stage() {
    .venv/bin/python "$S/run_experiments.py" "$1" --exclusive-simulator --output "$OUT/$2"
}
run_stage collect data
run_stage wind data
.venv/bin/python "$S/prepare.py" "$OUT/data/episodes.npz"
"$TRAIN_PY" "$S/run_experiments.py" train --output "$OUT/data"
for stage in rl classic matched repeat_archive; do
    run_stage "$stage" data
done
run_stage full full
mkdir -p "$OUT/export/data"
mkdir -p "$OUT/export/models"
cp -r case_studies/models/predictors "$OUT/export/models/"
cp -r "$S" "$OUT/export/scripts"
.venv/bin/python "$OUT/export/scripts/pack.py" "$OUT/data" "$OUT/full"
.venv/bin/python "$OUT/export/scripts/summarize.py"
.venv/bin/python "$OUT/export/scripts/plot_all_case_figures.py"
.venv/bin/python "$OUT/export/scripts/provenance.py"
.venv/bin/python "$OUT/export/scripts/verify.py"
