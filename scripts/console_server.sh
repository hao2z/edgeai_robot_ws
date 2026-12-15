#!/usr/bin/env bash
# R1 session owner. Do not stop a pre-existing LLM or touch the other coordinator.
set -e
cd "$(dirname "$0")/.."
umask 077
exec 8>console.lock
flock -n 8 || { echo "A console session is already running." >&2; exit 1; }
export PATH="$PWD:$PATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
eval "$(pixi shell-hook --locked)"
source install/setup.bash
llama="$HOME/edgeai-inference/r1-llama.sh"
started=0
cleanup() {
    if [[ $started == 1 ]]; then bash "$llama" stop; fi
    rm -f console.pid
}
trap cleanup EXIT
echo "$$" >console.pid
if [[ -f "$llama" ]] && [[ "${R1_LLM:-1}" == 1 ]]; then
    if bash "$llama" status | grep -q 'inference stopped'; then
        bash "$llama" start 8B
        started=1
    fi
else
    echo "Stage 3 requires a running R1 model service."
fi
python -m edgeai_autonomy.console "$@"
