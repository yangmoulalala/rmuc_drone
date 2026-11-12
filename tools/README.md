# 开发工具

从项目根目录运行。训练/仿真工具使用`.venv/bin/python`；预览和SSH工具使用已安装Paramiko等依赖的Python。

| 用途 | 入口 |
|---|---|
| 实时识别预览 | `live_preview.py` |
| 板端SSH命令 | `board_ssh.py` |
| RV1103 CPU/内存/帧率实测 | `benchmark_board.py --seconds 60` |
| 几何回归（合成+固定真实样本） | `test_rotated_geometry.py` |
| 后台训练/恢复 | `launch.sh` → `dg_variant.sh`；已有BC模型用`dg_from_bc.sh` |
| 留出评估 | `eval_seeds.py`、`eval.py` |
| 结果报告 | `collect_viz.py`、`build_report.py`、`report_template.html` |
| 轨迹回放 | `replay.py`、`build_replay.py`、`check_replay.py`、`replay_template.html` |
| 代价与环境诊断 | `costcheck.py`、`costorder.py`、`costterms.py`、`costbreak.py`、`determinism.py` |
| 穿门误差与失败画像 | `crosserr.py`、`failstart.py`、`bias.py`、`outcome.py` |
| 梯度诊断 | `gradcheck.py`、`gradhorizon.py`、`gradsplit.py`、`gradterms.py`、`gradtimeline.py`、`dircheck.py` |
| 观测与模仿诊断 | `obsstats.py`、`infocheck.py`、`noiseabl.py`、`imitfloor.py`、`percept_limit.py` |
| 几何研究 | `tiltcheck.py`、`margin_attitude.py` |
| 论文辅助 | `pdfhead.py`、`pdf2txt.sh`；论文原件及唯一文本副本在`refer/` |

其余Python脚本为已有研究诊断，保留供复现实验；这些脚本可能按各自实验固定模型或参数，运行前先读文件头。当前训练操作见[训练说明](../docs/training.md)。

旧41维种子链、备份对照脚本、临时相机/ISP探测及重复SSH入口已移到项目外归档。它们不再是受维护的操作入口。
