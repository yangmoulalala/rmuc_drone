"""Build the latest hardware-camera dashboard from saved evaluation results.

    python -m tools.build_report [--out runs/report.html]
    python -m tools.build_report --legacy --out runs/report-legacy-20261111.html

The historical --legacy path injects viz_data.json and report_evals.json.
report_evals.json (optional) holds historical held-out results added after the fact,
e.g. the 3-seed reproduction:  {"rows":[{"name":..,"v":[tot,b1,b2,b3,b4],"margin":".."}],
"seed_mean": 0.96, "seed_std": 0.01, "seed_n": 3}
"""
import argparse
import json
import os
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="runs/viz_data.json")
ap.add_argument("--evals", default="runs/report_evals.json")
ap.add_argument("--tpl", default="tools/report_template.html")
ap.add_argument("--out", default="runs/report.html")
ap.add_argument("--latest-results", help="Defaults to the evaluation in cfg/current-policy.json")
ap.add_argument("--legacy", action="store_true", help="Build the historical 60 g report with the old template")
args = ap.parse_args()

if not args.legacy:
    results = Path(args.latest_results or json.loads(Path("cfg/current-policy.json").read_text())["evaluation"])
    if not results.exists():
        ap.error(f"Latest results are missing: {results}; use --legacy for the historical report")
    payload = json.loads(results.read_text(encoding="utf-8"))
    audit_path = results.parent / "domain-audit.json"
    if audit_path.exists():
        payload["audit"] = json.loads(audit_path.read_text(encoding="utf-8"))
    payload["source_path"] = str(results)
    payload["report_path"] = str(results.parent / "report.md")
    template_path = ('tools/hardware_report_template.html' if isinstance(payload['configs'], list)
                     else 'tools/camera_report_template.html')
    template = Path(template_path).read_text(encoding="utf-8")
    embedded = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    html = template.replace("__LATEST_DATA__", embedded)
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(html, encoding="utf-8")
    print(f"wrote {dest}: latest 640x480 / 70 FPS report, {len(html)/1024:.0f} kB")
    raise SystemExit(0)

data = json.load(open(args.data, encoding="utf-8"))
extra = json.load(open(args.evals, encoding="utf-8")) if os.path.exists(args.evals) else {}

bands = [
    dict(name="特权专家", note="读真值状态，推力用 k_hat 修正", v=[1.000, 1.000, 1.000, 1.000, 1.000],
         margin="+22.8 mm", ref=True),
    dict(name="宽 192 · 近距×3 · 第 23 轮", note="runs/h192near_r22.pt · n=2048",
         v=[0.970, 0.947, 0.988, 0.988, 0.987], margin="+19.2 mm", best=True),
    dict(name="宽 192 · 近门×4 · 第 18 轮", note="runs/h192ft_r18.pt · n=1024",
         v=[0.955, 0.873, 0.977, 0.990, 0.982], margin="+18.1 mm"),
    dict(name="宽 256 加大 · 第 8 轮", note="不加近门权重 · n=1024",
         v=[0.955, 0.875, 0.959, 0.953, 0.971], margin="+16.7 mm"),
    dict(name="宽 192 · 第 13 轮", note="DAgger 基础配方 · n=1024",
         v=[0.904, 0.822, 0.928, 0.953, 0.928], margin="+16.4 mm"),
    dict(name="宽 96 · 41 维 · DAgger v3", note="推力估计加入之前 · n=1024",
         v=[0.747, 0.680, 0.836, 0.818, 0.848], margin="+16.2 mm"),
]
for r in extra.get("rows", []):
    bands.insert(2, r)

seed_line = ""
if "seed_mean" in extra:
    seed_line = (f"{extra['seed_n']} 个种子留出评估 {extra['seed_mean']*100:.1f}% ± "
                 f"{extra['seed_std']*100:.1f}%")

figures = [
    dict(v="97.0", u="%", k="留出成功率（1.5–15 m）"),
    dict(v="94.7", u="%", k="最难的 1.5–3 m 起点"),
    dict(v="+19.2", u="mm", k="成功穿越的平均余量"),
    dict(v="1.79", u="m/s", k="过门速度"),
    dict(v="46", u="k 参数", k="宽 192 MLP，INT8 约 46 kB"),
]
if seed_line:
    figures[4] = dict(v=f"{extra['seed_mean']*100:.1f}", u="%",
                      k=f"{extra['seed_n']} 种子复现均值（±{extra['seed_std']*100:.1f}）")

steps = [
    dict(t="修掉让训练学会撞框的代价 bug", d="0 → 23%",
         p="穿越项从未进入损失、速度噪声没进观测、远距起点在 20 步窗口里必然超时。修完后 BPTT 仍学不会，因为碰撞罚项是布尔量，梯度为 0。"),
    dict(t="改用 DAgger，向特权专家学", d="0 → 75%",
         p="行为克隆的动作误差只有 0.025，闭环却 9 m/s 撞框。DAgger 让学生在自己飞到的状态上被专家标注，5+10 轮到 74.7%。"),
    dict(t="给专家和学生加推力估计 k_hat", d="上限 80 → 100%",
         p="专家剩下 20% 的失败全部来自 ±10% 质量/推力失配。用 IMU 比力对比已执行推力，在线估计推力效率，专家到 100%，同一个估计值作为第 42 维观测给学生。"),
    dict(t="把网络从 96 加宽到 192", d="第 6 轮 35 → 78%",
         p="关掉全部感知噪声，学生反而略差，说明瓶颈在模仿能力而不在观测。加宽后同轮成功率翻倍。"),
    dict(t="门前 1.5 m 内样本加权 ×4", d="第 4 轮 26 → 74%",
         p="成败在最后一米决定，但这些帧只占数据的 7%。按距离加权采样后收敛快得多。"),
    dict(t="近距起点学生采样 ×3", d="1.5–3 m: 87 → 95%",
         p="剩下的失败集中在起点近、开局偏航大的情形。把 1.5–3 m 起点的 DAgger 采样加到三倍，留出成功率 95.5% → 97.0%。"),
]

notes = [
    dict(t="仿真参数还是占位值", p="质量 60 g、推力 2.8 N、延迟 55 ms、阻力系数都没有实测。M0 测完之前，仿真成功率不能换算成真机成功率。"),
    dict(t="k_hat 依赖推力和阻力模型", p="估计器假设一阶推力滞后和阻力系数已知。真机上需要台架推力曲线和阻力辨识，否则估计会偏。"),
    dict(t="远距仍由传统视觉接管", p="15 m 处门只有约 10 个处理像素。仿真里策略全程飞，但部署架构仍按 2–3 m 交接设计。"),
    dict(t="复现状态", p=seed_line or "配方的种子 1 和 2 正在复现，结果出来后更新。当前 97.0% 是单种子数字。"),
]

report = dict(
    conditions="留出测试种子 98765 · 从远处新起点起飞 · 完整 360 步 · ±10% 质量/推力随机化 · 55 ms 延迟 · 感知与速度噪声",
    figures=figures,
    bands=bands,
    steps=steps,
    notes=notes,
    mainCurve="宽 192 续训（近门×4 → 近距×3）",
    curveColors={
        "宽 96（41 维，旧专家）": "--expert",
        "宽 96（42 维 k_hat）": "--muted",
        "宽 96 + 近门×4": "--warn",
        "宽 192": "--ok",
        "宽 192 续训（近门×4 → 近距×3）": "--accent",
        "宽 256 加大": "--gate",
        "宽 384 + 近门×4": "--bad",
        "复现 种子 1（配方）": "--accent",
        "复现 种子 2（配方）": "--ok",
    },
    footer="数据来源：runs/*.log（每轮选模评估）、tools/eval_seeds.py（留出评估）、tools/collect_viz.py（轨迹与穿越点，测试种子）。cfg/tuned.json，42 维观测。",
)
data["report"] = report
tpl = open(args.tpl, encoding="utf-8").read()
html = tpl.replace("__DATA__", json.dumps(data, ensure_ascii=False, separators=(",", ":")))
open(args.out, "w", encoding="utf-8").write(html)
print("wrote", args.out, f"{len(html)/1024:.0f} kB")
