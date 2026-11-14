# 开发工具

从项目根目录运行。训练/仿真工具使用`.venv/bin/python`；预览和SSH工具使用已安装Paramiko等依赖的Python。

| 用途 | 入口 |
|---|---|
| 实时识别预览 | `live_preview.py` |
| 板端SSH命令 | `board_ssh.py` |
| RV1103 CPU/内存/帧率实测 | `benchmark_board.py --seconds 60` |
| 当前110 g／14°策略受保护台架更新/自动回滚 | `deploy_onboard.py`（先`make -C onboard arm`） |
| 板端退出/卡死及预览恢复验收 | `test_board_runtime.py --out artifacts/new-recovery`；仅限未ARM/FAILSAFE台架 |
| 当前640模式棋盘内参采集/求解 | `calibrate_camera.py`；使用`.venv`及`requirements-calibration.txt`，详见硬件标定说明 |
| 几何回归（合成+固定真实样本） | `test_rotated_geometry.py` |
| 后台训练/恢复 | `launch.sh` → `dg_variant.sh`；已有BC模型用`dg_from_bc.sh` |
| 留出评估 | `eval_seeds.py`、`eval.py` |
| 640×480／70 FPS硬件同步复测 | `eval_camera_cadence.py --out artifacts/new-camera-eval --n 2048` |
| 70 Hz时序、完整延迟及机载C一致性回归 | `test_camera_cadence.py` |
| 最新相机同步成果网页 | `build_report.py` → `runs/report.html`；模板`camera_report_template.html`，直接读取保存的640/70评估 |
| 历史60 g结果报告 | `build_report.py --legacy --out runs/report-legacy-20261111.html`；`collect_viz.py`、`report_template.html` |
| 最新640/70时序候选轨迹回放 | `replay.py` → `replay.json`，`check_replay.py`核对计数/几何，再用`build_replay.py`生成`runs/replay.html` |
| 代价与环境诊断 | `costcheck.py`、`costorder.py`、`costterms.py`、`costbreak.py`、`determinism.py` |
| 穿门误差与失败画像 | `crosserr.py`、`failstart.py`、`bias.py`、`outcome.py` |
| 142维时序策略的当前配置诊断 | `diagnose_current_policy.py`（SEL1234；`--checkpoint`指定候选，`--failures-only`只统计失败） |
| 起步搜索/射线教师验证对照 | `research_acquisition.py`（固定s55；仅用SEL1234，不进行测试选模） |
| 射线教师隔离与输入归一化回归 | `test_approach_teacher.py` |
| 梯度诊断 | `gradcheck.py`、`gradhorizon.py`、`gradsplit.py`、`gradterms.py`、`gradtimeline.py`、`dircheck.py` |
| 观测与模仿诊断 | `obsstats.py`、`infocheck.py`、`noiseabl.py`、`imitfloor.py`、`percept_limit.py` |
| 几何研究 | `tiltcheck.py`、`margin_attitude.py` |
| 论文辅助 | `pdfhead.py`、`pdf2txt.sh`；论文原件及唯一文本副本在`refer/` |

其余Python脚本为已有研究诊断，保留供复现实验；这些脚本可能按各自实验固定模型或参数，运行前先读文件头。当前训练操作见[训练说明](../docs/training.md)。

旧41维种子链、备份对照脚本、临时相机/ISP探测及重复SSH入口已移到项目外归档。它们不再是受维护的操作入口。
