#!/usr/bin/env bash
# Foreground service: keep the terminal session alive; no boot-time service.
set -e
profile=$(cd "$(dirname "$0")/.." && pwd)
runtime="$HOME/.local/share/indoor_patrol/laya"
device="${LAYA_DEVICE:-cuda}"
venv="$runtime/venv"
if [[ "$device" == cuda ]]; then venv="$runtime/venv_cuda"; fi
test -x "$venv/bin/laya-serve" || { echo 'Run setup_laya.py for this device first.'; exit 1; }
test -r "$runtime/model_manifest.json" || { echo 'Run fetch_laya_model.py first.'; exit 1; }
if ss -ltnH 'sport = :8766' | grep -q .; then
 echo 'Port 8766 is already occupied; do not start a second Laya instance.'; exit 1
fi
model_dir=$(python3 -c 'import json,sys; m=json.load(open(sys.argv[1])); print(m.get("serving_directory",m["directory"]))' "$runtime/model_manifest.json")
export TZ=Asia/Shanghai
export USE_TF=0 USE_TORCH=1 TOKENIZERS_PARALLELISM=false
export HF_HOME="$runtime/cache/huggingface"
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
export HF_HUB_DISABLE_TELEMETRY=1 DO_NOT_TRACK=1
export LAYA_HOST=127.0.0.1 LAYA_PORT=8766
export LAYA_DEVICE="$device"
export LAYA_CUDA_AMP="${LAYA_CUDA_AMP:-fp16}"
export LAYA_THREADS="${LAYA_THREADS:-4}"
export OMP_NUM_THREADS="$LAYA_THREADS" MKL_NUM_THREADS="$LAYA_THREADS"
export LAYA_PRELOAD=1 LAYA_MODELS=multilingual LAYA_DEFAULT_MODEL=multilingual
export LAYA_MAX_LOADED=1 LAYA_AUTO_TASK=0 LAYA_MAX_CONCURRENT=2
export LAYA_MAX_TOKEN_BUDGET=1024 LAYA_IDLE_UNLOAD_SECONDS=0
export LAYA_EXTRA_MODELS
LAYA_EXTRA_MODELS=$(python3 -c 'import json,sys; print(json.dumps({"multilingual":sys.argv[1]}))' "$model_dir")
echo $$ > "$profile/logs/current_laya.pid"
stamp=$(date +%Y%m%d_%H%M%S)
python3 - "$profile/logs/laya_server_${stamp}.config.json" "$model_dir" <<'PY'
import json, os, sys
from datetime import datetime
keys = ('LAYA_DEVICE', 'LAYA_CUDA_AMP', 'LAYA_THREADS', 'LAYA_HOST', 'LAYA_PORT',
        'HF_HUB_OFFLINE', 'TRANSFORMERS_OFFLINE', 'LAYA_MAX_LOADED')
record = {'timestamp': datetime.now().astimezone().isoformat(), 'model_directory': sys.argv[2],
          'environment': {key: os.environ.get(key) for key in keys}}
open(sys.argv[1], 'w').write(json.dumps(record, indent=2))
PY
echo "Laya $LAYA_DEVICE, loopback port 8766; logs/laya_server_${stamp}.log"
exec "$venv/bin/laya-serve" > "$profile/logs/laya_server_${stamp}.log" 2>&1
