# 协作约定与当前事实

更新：2026-11-12。先读根目录 [README.md](README.md)，按工作范围阅读相应文档。

## 目录职责

- `sim/`、`train/`：训练与仿真；`cfg/tuned.json` 为正式实验配置。
- `onboard/`：实际部署源码、权重、服务脚本、回归样本；`onboard/build/` 为可重建产物。
- `tools/`：开发机工具；保留用户入口 `tools/live_preview.py`、`tools/board_ssh.py`。
- `docs/`：每个主题只有一份当前说明。研究结论见 `docs/research-notes.md`。
- `runs/`：历史模型和实验记录，不能按“旧文件”批量删除。
- `.venv/`、`.toolchains/`：本地依赖，忽略版本管理。

旧 `deploy/` 已由用户删除，不要恢复。旧调试脚本、备份与临时采样已移到项目外归档，位置记录在 `docs/cleanup.md`；不得在运行路径引用归档材料。

## 机载部署事实

- Luckfox Pico Mini RV1103，ARMv7/uClibc，约33.6 MB RAM；板端路径 `/oem/drone`。
- iNAV 10.0.0 / MSP API 2.6 / BFG4；UART `/dev/ttyS4`，115200 8N1。
- 相机 SC3336，`/dev/video12`，320×240 NV12、两个缓冲；启动前停 rkipc 并复位缓冲。
- 目标宽135 mm、高125 mm；左右灯条各56 mm、竖直居中。轮廓随roll旋转；灯条推算的外框保持 `quad_ok=0`。
- AUX4 1800≤PWM<2100 接管并退出ANGLE；900≤PWM<1800为ANGLE。AUX2旧接管绑定已移除，ARM及其他配置保留；Override掩码15仅覆盖四个主通道。
- 已验证：EEPROM重启保存、RV1103开机自启、异常退出/卡死恢复、预览暂停/退出恢复。
- 实测约25 FPS、RC发送与确认约50 Hz。每帧2次RC刷新，轮流查询姿态/真实gyro/模式，避免挤占遥测。
- 目标连续5帧有效、姿态/gyro≤250 ms、模式≤750 ms、Override开启、无FAILSAFE及ANGLE/HORIZON冲突，才允许策略输出。
- 保护输出为中立方向和最低油门，不是悬停/降落。没有发送ARM命令。遥控器切换实测按用户要求跳过。
- 飞行缺口集中在 `onboard/README.md` 与 `docs/hardware-calibration.md`，不能把台架成功称为飞行验证。

## 训练契约

- 任务：70 mm轴距、40 mm桨四旋翼穿过140×140 mm门，速度范围1–4 m/s；实心黑板只用于台架识别。
- 主路线 BC→DAgger，2×192 tanh MLP，42维输入；BPTT保留作诊断。
- 观测必须偏航无关，不使用全局位置或磁航向。`o_b`由单位相机射线转机体系后乘距离，不能简化为`uv*range`。
- 仿真中的推力效率 `k_hat` 与部署端固定为1有区别，不能混称已实现在线估计。
- 留出评估：TEST_SEED=98765、fresh start (`informed_p=0`)、完整horizon、显式cfg。3种子n=2048结果0.973±0.002，来源 `runs/eval_rec192.txt`；这是仿真结果。
- 恢复DAgger必须用`--resume`保留dataset，不能用`--init`冒充续训。模型41维与42维不兼容。

## 修改与验证

- 保留无关工作树修改，不自动提交或恢复用户删除。
- 禁止新增`.bak_*`代码副本；用Git记录修改。临时文件用系统临时目录，编译产物进`onboard/build/`。
- 机载修改后运行`make -C onboard all test`；涉及视觉几何时再运行`python3 tools/test_rotated_geometry.py`。
- `sim/`或`train/`行为变更后清项目`__pycache__`，运行`.venv/bin/python -m tools.costcheck`及`-m tools.costorder`，确认成功/碰撞/超时代价排序。
- 性能断言须注明cfg、种子、horizon、reset协议和测试种子。小于10个百分点的提升用多种子验证。
- Linux源码保持LF；可执行shell脚本755，源码、权重与文档644。多行操作先保存脚本，避免PowerShell/WSL嵌套转义。
