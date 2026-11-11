"""Assemble the single-file 3D replay page.

    python tools/build_replay.py                       # uses runs/replay.json
    python tools/build_replay.py --data runs/replay.json --out runs/replay.html

three.js is inlined from tools/vendor/three.min.js so the page opens straight
from disk (file://) with no server, no CDN, no network.
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

ap = argparse.ArgumentParser()
ap.add_argument("--data", default=os.path.join(ROOT, "runs/replay.json"))
ap.add_argument("--tpl", default=os.path.join(HERE, "replay_template.html"))
ap.add_argument("--three", default=os.path.join(HERE, "vendor/three.min.js"))
ap.add_argument("--out", default=os.path.join(ROOT, "runs/replay.html"))
args = ap.parse_args()

for path in (args.data, args.tpl, args.three):
    if not os.path.exists(path):
        sys.exit(f"missing {path}")

three = open(args.three, encoding="utf-8").read()
if "</script" in three.lower():
    sys.exit("three.min.js contains a closing script tag; cannot inline")
data = json.load(open(args.data, encoding="utf-8"))
tpl = open(args.tpl, encoding="utf-8").read()

payload = json.dumps(data, separators=(",", ":"))
if "</script" in payload.lower():
    sys.exit("data contains a closing script tag")

html = tpl.replace("/*__THREE__*/", three).replace("__DATA__", payload)

with open(args.out, "w", encoding="utf-8") as f:
    f.write(html)

n_ep = len(data["episodes"])
n_fr = sum(e["n"] for e in data["episodes"])
occ = {}
for e in data["episodes"]:
    occ[e["outcome"]] = occ.get(e["outcome"], 0) + 1
print(f"wrote {args.out}  ({os.path.getsize(args.out)/1e6:.1f} MB)")
print(f"  {n_ep} episodes, {n_fr} frames, {occ}")
print(f"  ckpt = {data['meta']['ckpt']}, seed = {data['meta']['seed']}")
print("  open it directly: no server needed")
