#!/usr/bin/env bash
# Step 5: local LLM through Ollama (every result of the fork used qwen3:8b).
#
# Ollama itself is installed system-wide (https://ollama.com/download). This
# script checks it is there, pulls the model and prints the optional speed-up.
# For OpenAI models instead, export OPENAI_API_KEY and skip this step.
set -euo pipefail
MODEL="${MODEL:-qwen3:8b}"

if ! command -v ollama >/dev/null; then
    cat >&2 <<'EOF'
Ollama is not installed. Install it from https://ollama.com/download
(on Linux: the official install script on that page), then run this script again.
EOF
    exit 1
fi

if ! ollama list >/dev/null 2>&1; then
    echo "The Ollama server is not running. Start it with 'ollama serve' (or 'sudo systemctl start ollama')." >&2
    exit 1
fi

ollama pull "$MODEL"

cat <<EOF

Model $MODEL is ready.

Settings used for every result (see sandra/config.py and the tools' CLI flags):
  use_ollama = True, model_name = "$MODEL", ollama_think = False, llm_timeout = 90
  (CLI: --ollama $MODEL --no-think --timeout 90)

Optional speed-up for batch runs: let Ollama serve two requests at once.
  sudo mkdir -p /etc/systemd/system/ollama.service.d
  printf '[Service]\nEnvironment="OLLAMA_NUM_PARALLEL=2"\n' | \\
      sudo tee /etc/systemd/system/ollama.service.d/parallel.conf
  sudo systemctl daemon-reload && sudo systemctl restart ollama

Free the GPU/RAM after a batch with:  ollama stop $MODEL
EOF
