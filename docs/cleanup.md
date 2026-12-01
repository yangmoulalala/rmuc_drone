# 项目整理记录

## 2026-11-19 定点整理

当前只维护定点v9/初始化v2，唯一结论见[定点状态](../onboard/POSITION_HOLD.md)。WSL删除110项、7210个旧文件，约591.4 MiB，不另打包备份。当前源码、ARM主程序、必要回归和最近一次试飞集中保留；未连接飞机或改变控制行为。删除清单与检查结果见`work/position-hold-current/`。Windows tmp中的8个展示副本目录因自动审批拒绝删除而仍在，未计入已删除数量。

## 此前其他研究内容整理

2026-11-17，项目原有两个研究分支加main方案共三种控制方法，按方案分目录保留唯一最佳记录：主分支时序DAgger s55/round5、非对称PPO seed61/iter50、视觉惯性固定27姿态控制器及s56/round7网络回退。每种保留配置、训练清单/指标、冻结选择、必要导出和正式评估；PPO不按测试改选seed62。

当前分支已包含PPO分支历史；main仍保留其s55主方案的Git历史。分支指针及本地未提交飞控修改未重置或自动提交。`onboard/policy.h`继续表示实际部署权重；主策略推理checkpoint只保留在`strategies/temporal_dagger/best/`，不再在onboard另存一份副本。

项目外归档为`/home/yang/drone-cleanup-archive-20261117-0600`。retired/runs保存原31 GB训练树及全部数据/中间权重，retired/tools/train/cfg/docs保存旧实现和过期记录，retired/artifacts保存不再作为活动入口的历史评估；verification/cleanup-20261117保存本次回归日志、帮助输出和回放报告；before-edit保存原跟踪文件，initial-diff.patch和initial-staged.patch保存清理前的本地差异，branches.txt记录分支。当前批准、标定、部署及飞行故障证据留在artifacts。归档移动不代表磁盘空间已释放。

训练入口、方案README及当前身份文件均指向目录内的冻结最佳记录。原正式报告作为历史证据保留原有文本和哈希；迁移映射单独记录。共享时序网络、DAgger数据采集/拟合和物理仿真留在train/与sim/；一次性debug/扫描、旧BPTT训练CLI、BC入口及旧报告模板移出项目。控制器和机载源文件保持原字节，回归入口随当前Makefile模块表更新。

恢复旧单个实验时复制`retired/runs/<原run>`到`work/recovered/<原run>`并显式使用原配置，不覆盖当前项目。精确续训还需匹配原源码、dataset、优化器/采样器状态；缺少这些材料的best checkpoint不能冒充可续训记录。2026-11-12旧deploy删除不恢复。
