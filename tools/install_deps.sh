#!/bin/bash
set -e
V=/home/yang/drone/.venv/bin
$V/pip install -q --index-url https://download.pytorch.org/whl/cu124 torch
$V/pip install -q numpy pyyaml tqdm matplotlib
$V/python - <<'PY'
import torch
print("torch", torch.__version__, "cuda", torch.cuda.is_available())
if torch.cuda.is_available():
    print(torch.cuda.get_device_name(0), torch.cuda.get_device_properties(0).total_memory/1e9, "GB")
PY
