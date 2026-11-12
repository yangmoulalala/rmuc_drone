# 训练与评估

当前训练路线为 BC → DAgger，宽192、42维输入。`train/bptt.py`用于诊断和对照；根目录原有的`run_train.*`、`run_validate.sh`为旧BPTT配方，已经退役。

## 环境

在项目根目录使用`.venv/bin/python`，后台任务使用tmux。正式实验显式指定`cfg/tuned.json`，不要混用`Params()`默认值。

```sh
.venv/bin/python -c 'import torch; print(torch.__version__, torch.cuda.is_available())'
```

预览另需Paramiko、NumPy、Pillow；不需要在RV1103上安装Python。

## 训练与恢复

```sh
bash tools/launch.sh rec192 0 "--hidden 192" \
  "--hidden 192 --rounds 20 --envs 1024 --iters 3000 --max-data 8000000 --near-weight 4 --band-mult 3 1 1 1"
```

日志为`runs/dg_rec192_s0.log`，BC输出`runs/bc_rec192_s0`，DAgger输出`runs/dg_rec192_s0`。中断后重新运行同一命令；检测到`dataset.pt`时会使用`--resume`保留聚合数据。

独立入口为`train/bc.py`、`train/dagger.py`；用各自`--help`查看参数。`--init`表示新任务的初始化，不能替代`--resume`续训。不要加载41维旧checkpoint到42维网络。

## 留出评估

```sh
.venv/bin/python tools/eval_seeds.py runs/dg_rec192_s0 \
  --which best --cfg cfg/tuned.json --n 2048
```

该命令在前述训练完成后使用；`eval_seeds.py`接收训练目录而不是单个`.pt`文件，可传入多个目录比较种子。评估使用TEST_SEED=98765、fresh start、完整horizon；选模使用SEL_SEED=1234。已保存的结果见`runs/eval_rec192.txt`：三种子总成功率0.973±0.002。这是仿真结果，不能推算真机成功率。

## 可视化与诊断

```sh
.venv/bin/python tools/collect_viz.py --ckpt runs/h192near_r22.pt --cfg cfg/tuned.json
.venv/bin/python tools/build_report.py
# 输出 runs/report.html

.venv/bin/python tools/replay.py --ckpt runs/h192near_r22.pt --n 24
.venv/bin/python tools/build_replay.py
# 输出 runs/replay.html

.venv/bin/python -m tools.costcheck
.venv/bin/python -m tools.costorder
```

`runs/`保留了跨代码版本的历史实验，旧日志不能直接与当前配置比较。关键模型与结果未在结构清理中移动或删除。
