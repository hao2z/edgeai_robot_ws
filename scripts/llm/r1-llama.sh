#!/usr/bin/env bash
set -euo pipefail

state="$HOME/edgeai-inference"
install="$HOME/.local/opt/edgeai-llama/b12619"
port=18080
listen_address=${EDGEAI_R1_LISTEN_ADDRESS:-127.0.0.1}
health_address=$listen_address
[[ $health_address != 0.0.0.0 ]] || health_address=127.0.0.1
url="http://$health_address:$port"
pid_file="$state/server.pid"
log="$state/server.log"
key_file="$state/api.key"

active() {
    [[ -f "$pid_file" ]] || return 1
    read -r pid ticks model < "$pid_file"
    [[ $pid =~ ^[0-9]+$ && $ticks =~ ^[0-9]+$ && -r /proc/$pid/stat ]] || return 1
    [[ $(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null) == "$ticks" ]] || return 1
    local exe
    exe=$(readlink "/proc/$pid/exe" 2>/dev/null) || return 1
    [[ $exe == "$install/"* && ${exe##*/} == llama-server ]]
}

wait_ready() {
    for ((attempt=0; attempt<60; attempt++)); do
        active || break
        if curl -fsS --max-time 2 "$url/health" >/dev/null 2>&1; then
            printf 'R1 inference ready (%s) at %s/v1\n' "$model" "$url"
            return
        fi
        sleep 1
    done
    tail -n 16 "$log" >&2
    printf 'R1 inference did not become ready.\n' >&2
    return 1
}

case "${1:-status}" in
    start)
        requested=${2:-14B}
        case "$requested" in 8B|14B) ;; *) echo 'Choose 8B or 14B.' >&2; exit 2 ;; esac
        exec 9>"$state/control.lock"
        flock -x 9
        if active; then
            [[ $model == "$requested" ]] || { printf 'Stop the %s server before switching models.\n' "$model" >&2; exit 1; }
            wait_ready
            exit
        fi
        server=$(find "$install" -type f -name llama-server -print -quit)
        if [[ -z $server ]]; then echo 'CUDA llama-server is unavailable.' >&2; exit 1; fi
        runtime=$(find "$install" -name 'libcudart.so.12' -print -quit)
        if [[ -z $runtime ]]; then echo 'CUDA 12.8 runtime is unavailable.' >&2; exit 1; fi
        export LD_LIBRARY_PATH="$(dirname "$server"):$(dirname "$runtime")${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        weights="$HOME/models/qwen3/Qwen3-$requested-Q4_K_M.gguf"
        test -r "$weights"
        auth=()
        if [[ -s $key_file ]]; then
            auth=(--api-key-file "$key_file")
        elif [[ $listen_address != 127.0.0.1 ]]; then
            echo 'Configure ~/edgeai-inference/api.key before binding a network address.' >&2
            exit 1
        fi
        # One low-latency slot on the shared L4, with model and KV cache on GPU.
        nohup "$server" --model "$weights" --alias edgeai-qwen3 \
            --host "$listen_address" --port "$port" --ctx-size 16384 --parallel 1 "${auth[@]}" \
            --n-gpu-layers 99 --flash-attn on --threads 4 --reasoning-budget -1 \
            --temp 0.6 --top-p 0.95 --top-k 20 --min-p 0 \
            </dev/null >"$log" 2>&1 9>&- &
        pid=$!
        ticks=$(awk '{print $22}' "/proc/$pid/stat")
        printf '%s %s %s\n' "$pid" "$ticks" "$requested" >"$pid_file"
        # Allow nohup to exec the server before checking its executable.
        sleep 1
        wait_ready
        ;;
    stop)
        exec 9>"$state/control.lock"
        flock -x 9
        if active; then
            kill -TERM "$pid"
            for ((attempt=0; attempt<50; attempt++)); do
                active || break
                sleep .2
            done
            if active; then echo 'Server is still stopping.' >&2; exit 1; fi
        fi
        rm -f -- "$pid_file"
        echo 'R1 inference stopped.'
        ;;
    status)
        if active; then
            printf 'R1 inference running (%s, PID %s).\n' "$model" "$pid"
            curl -fsS --max-time 2 "$url/health"; echo
        else
            echo 'R1 inference stopped.'
        fi
        ;;
    reply)
        curl -fsS --max-time 480 -H 'Content-Type: application/json' \
            --data-binary @- "$url/v1/chat/completions"
        ;;
    *) echo 'Use start [8B|14B], stop, status or reply.' >&2; exit 2 ;;
esac
