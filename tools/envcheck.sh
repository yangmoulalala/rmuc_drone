#!/bin/bash
python3 -V
python3 - <<'PY'
mods = ["numpy","torch","jax","scipy","onnxruntime"]
for m in mods:
    try:
        mod = __import__(m)
        print(m, getattr(mod,"__version__","?"))
    except Exception as e:
        print(m, "MISSING", type(e).__name__)
try:
    import torch
    print("cuda:", torch.cuda.is_available(), torch.cuda.device_count())
except Exception:
    pass
PY
nproc
free -g | head -2
