"""Build the research report from frozen, held-out measurements."""
import json
from pathlib import Path
import shutil
import statistics

OUT=Path('artifacts/policy-research-20261113')


def main():
    data=json.loads((OUT/'held-out-results.json').read_text())
    frozen=data['freeze'];selected=frozen['selected'];base=frozen['baseline']['path']
    def rate(x):return f'{100*x:.2f}%'
    rows=[]
    for row in data['results']:
        rows.append(f"| {Path(row['path']).parent.name} | {row['seed']} | {row['success_count']}/2048 | {rate(row['success'])} | {rate(row['wilson_95'][0])}–{rate(row['wilson_95'][1])} |")
    sensitivity=[]
    for row in data['sensitivity']:
        sensitivity.append(f"| {Path(row['path']).parent.name} | {row['scenario']} | {rate(row['success'])} |")
    chosen=[r['success'] for r in data['results'] if r['path']==selected]
    old=[r['success'] for r in data['results'] if r['path']==base]
    diff=statistics.mean(chosen)-statistics.mean(old)
    diag=json.loads((OUT/'failures.json').read_text())
    report=f'''# 109 g策略研究与留出验证（2026-11-13）

正式比较保持原日志动力学、110 mm保守方形包围盒、140×140 mm门洞、原感知随机化。新策略三个留出种子的平均成功率 **{rate(statistics.mean(chosen))}**，同条件旧策略为 **{rate(statistics.mean(old))}**，平均变化 **{100*diff:+.2f}个百分点**。这次没有在正式协议下证明90%，也没有进行自主飞行验收。

候选：`{selected}`。只按SEL_SEED=1234、n512选轮次和候选，之后生成`frozen-selection.json`锁定路径和SHA-256，再运行测试。详细统计`held-out-results.json`，包含配对提升的近似95%区间、碰撞、余量、速度、局部油门覆盖和配置。所有测试fresh start/informed_p=0、完整360步、距离1.5–15 m；每模型每种子2048回合。98765/98766/98767是评估种子，43/44才是不同数据/训练种子，二者共享旧模型初始化。

## 正式留出结果

| 模型 | 测试种子 | 成功次数 | 成功率 | Wilson 95%区间 |
|---|---:|---:|---:|---:|
{chr(10).join(rows)}

置信区间是给定模型和仿真假设下的抽样不确定度，不覆盖模型失配、未测硬件参数或实飞风险。两个训练种子的结果分别保留，不把三个评估种子当作三次独立训练。原模型在98765上精确复现1350/2048。

## 实际实现

`train/temporal_policy.py`在42维现有观测之外，拼接t−2/4/8/16/32个训练周期的20项观测，形成142维输入；覆盖约1.07秒。新版本历史包含aspect，用来保留随姿态变化的平面投影线索。没有恢复不可用的门法向或读取全局位置/磁航向。当前相机流程把aspect固定为1，所以这些线索在真实灯条流程中尚不完整：本表仍是原仿真观测条件。

`train/temporal_dagger.py`在新轨迹上重新采集专家标签，排除所有终止后状态，聚合数据后迭代拟合。每个种子BC第0轮加12轮DAgger，384基础环境，近距3倍，近门采样权重4，最多220万条数据，每轮3000更新。初始化保留当前42维模型函数，新历史通道权重置零。两层192 tanh不变，参数65284，较旧46084增加19200；计算量约增加42%，板端运行时间还没有测。

`onboard/temporal_obs.c`提供带时间戳的C历史适配器，按30 Hz的物理时间采样，不把32帧120 Hz历史错当成1秒。缓冲约22 KiB。导出包包含142维权重、历史适配器、golden、推力转换和契约说明；不能只替换现有42维`policy.h`。板端服务和权重没有替换。

另实现了`sim/adaptation.py`：用已发送牛顿指令、名义执行器滞后和模拟加速度计比力估计总推力增益，不把真实执行推力、质量随机量、真值速度或门状态输入估计器。观测41可选择这种实验估计，旧估计路径默认保留。加速度计噪声0.15 m/s²和偏置±0.15 m/s²为假设。直接重训两组6轮的验证集最佳为约46%/57%，未胜过旧模型，因此不作为交付候选；小幅结构推力残差验证最好约75%，也没有当成90%方案。不得将该实验称为已部署在线适应。

## 失败归因与硬件判断

验证种子1234、n2048的旧模型分解：横向余量不足{diag['horizontal_fail']}次，竖向余量不足{diag['vertical_fail']}次，两者可重叠；其中{diag['yaw_shape_impossible']}次在当前姿态下即使完全居中，保守横向包围盒也大于门宽。不能只把问题归为推力不足。几何真值专家100%；把专家推力效率固定为1时约71%，说明适应也有价值，但专家使用了学生不可得状态，不能部署。

110 mm方形外廓在偏航45°时宽155.6 mm，大于140 mm门洞；而真实四桨盘的方形包围盒角落可能为空。若90 mm是对角电机间距，110 mm是沿机体轴的含桨宽度，则可推导一种桨径46.36 mm的四桨盘轮廓，其45°宽136.36 mm。这只是尺寸解释下的假设，不是实测桨径。因此仅做敏感性分析，正式配置仍保留110 mm方形。

## 独立敏感性分析（不可用于正式提分）

| 模型 | 条件 | 成功率 |
|---|---|---:|
{chr(10).join(sensitivity)}

RAW敏感性将图像改为320×240、处理宽320，aspect固定1，且首次不可见的目标不再用真值初始化保持器。保持81°水平视场等未测假设；这仍不是已验证的真实灯条噪声模型，也未完整模拟接管保护、地面和碰撞动力学，不能把结果称为预测的实飞成功率。

在81°假设下，320像素水平焦距约187.3 px；140 mm目标在15 m仅约1.75 px宽，56 mm灯条仅约0.70 px长。现有任务的15 m远起点需要额外的目标获取能力、较高分辨率或不同任务启动条件。不能通过缩短距离、放大门洞、移除随机化或更换碰撞外廓来声称同任务达到90%。

## 论文依据与本项目的改动边界

- [DAgger，Ross等，2011](https://arxiv.org/abs/1011.0686)：在学生自己访问的状态上增加专家标签，处理闭环分布偏移。本项目沿用这一训练框架。
- [Deep Drone Acrobatics，Kaufmann等，2020](https://arxiv.org/abs/2006.05768)：仿真中的特权专家监督视觉惯性学生。本次继续严格区分教师真值与部署可用输入。
- [RMA，Kumar等，2021](https://roboticsproceedings.org/rss17/p011.html)：用历史传感与动作适应隐藏动力学。本次借鉴历史提供辨识信息的思想，采用便于小内存CPU导出的稀疏多尺度历史；不是复现其完整算法，也不是已经证明的学术新算法。
- [Learning High-Speed Flight in the Wild，Loquercio等，2021](https://rpg.ifi.uzh.ch/docs/Loquercio21_Science.pdf)：强调感知噪声与训练部署一致性，支持单独审查当前1280像素训练和320像素部署差异。
- [IPPE，Collins与Bartoli，2014，作者实现](https://github.com/tobycollins/IPPE)：四个已知共面点可估计平面位姿，但可能有双解。左右灯条的四个真实端点有潜力提供门姿态；需要标定内参、灯间距、端点系统误差，并处理双解与时序置信度。本次没有把推算红框伪装为已测四边，也未把PnP法向放开到机载。

## 走向实机90%的优先级

1. 确认真实门洞净尺寸、开始引导距离，测桨径、对角电机间距和含电池厚度，记录多个偏航/俯仰姿态轮廓。先消除保守碰撞模型的不确定性。
2. 标定当前RAW模式内参及灯条端点误差；验证更高分辨率/帧率组合的目标获取距离和延迟。基于实测端点做有置信度的平面位姿，不用虚构外框法向。
3. 核对牛顿→RC电压补偿、rates/expo、加速度单位/方向与实际时间戳；补充独立最大推力/执行器与端到端延迟测量。当前局部推力日志不足以给出完整极限。
4. 在这些实测条件冻结后重训、按同一留出协议评估，再安排由操作者控制的分阶段实机验收。仿真90%不能代替实机90%。

## 验证与复现

候选C前向和推力转换检查见候选目录的manifest；30/120 Hz历史对照、无未来观测、精确初始化、终止后数据排除、适应器独立性、RAW不可见初始化隔离、原碰撞轮廓与推力回归均有对应测试。`make -C onboard all test`、`tools.costcheck`、`tools.costorder`输出保存于本目录。

```sh
.venv/bin/python -m train.temporal_dagger --out runs/new_temporal_s43 --seed 43 --rounds 12 --iters 3000
# 恢复同一数据集，不能用 --init 冒充续训：
.venv/bin/python -m train.temporal_dagger --out runs/new_temporal_s43 --seed 43 --resume --rounds 4
.venv/bin/python -m tools.research_finalize
.venv/bin/python -m tools.research_report
```

试验42使用第一版历史索引，仅作探索；43/44为包含aspect的相同第二版。试验41的初始采集实现曾错误地纳入终止后状态，已中断并排除；修复后新增回归，不把其模型纳入比较。历史文件保留，未覆盖用户之前的实验。原动力学配置下旧模型仍精确复现1350/2048，证明默认路径没有被本轮实验悄悄改变。

![训练与留出证据](evidence.png)
'''
    (OUT/'report.md').write_text(report)
    # Keep a reviewable snapshot of the final implementation, in addition to
    # the training and freeze manifests' actual source hashes.
    snapshot=OUT/'final-source'
    for directory in ('sim','train','tools','onboard'):
        files=[]
        if directory=='sim':files=['env.py','params.py','camera.py','adaptation.py','quad.py']
        if directory=='train':files=['temporal_policy.py','temporal_dagger.py']
        if directory=='tools':files=['research_finalize.py','research_report.py','export_candidate.py','test_temporal_policy.py','test_adaptation.py']
        if directory=='onboard':files=['temporal_obs.c','temporal_obs.h','policy_runtime.c','policy_runtime.h']
        dest=snapshot/directory;dest.mkdir(parents=True,exist_ok=True)
        for file in files:shutil.copyfile(Path(directory)/file,dest/file)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for s in (43,44):
        metrics=[json.loads(line) for line in Path(f'runs/hw109_temporal_20261113_s{s}/metrics.jsonl').read_text().splitlines()]
        ax[0,0].plot([m['round'] for m in metrics],[100*m['success'] for m in metrics],label=f'seed {s}')
    ax[0,0].axhline(90,color='gray',linestyle='--');ax[0,0].set(title='Validation only',xlabel='DAgger round',ylabel='Success (%)');ax[0,0].legend()
    first=[r for r in data['results'] if r['seed']==98765]
    y=[r['success']*100 for r in first]
    err=[[v-r['wilson_95'][0]*100 for v,r in zip(y,first)],[r['wilson_95'][1]*100-v for v,r in zip(y,first)]]
    ax[0,1].bar(['Baseline','Temporal 43','Temporal 44'],y,yerr=err,capsize=4,color=['#777','#2468a2','#42978b'])
    ax[0,1].axhline(90,color='gray',linestyle='--');ax[0,1].set(title='Held-out seed 98765, n=2048',ylabel='Success (%)',ylim=(0,100))
    sens=data['sensitivity'];labels=[];values=[]
    for scenario in ('raw320','inferred-four-discs'):
        for path in (base,selected):
            row=next(r for r in sens if r['path']==path and r['scenario']==scenario)
            labels.append(('Baseline' if path==base else 'Temporal')+'\n'+scenario)
            values.append(100*row['success'])
    ax[1,0].bar(labels,values,color=['#777','#2468a2']*2);ax[1,0].set(title='Sensitivity only: changed assumptions',ylabel='Success (%)',ylim=(0,100));ax[1,0].tick_params(axis='x',labelsize=8)
    distance=[.5+i*.1 for i in range(146)];f=320/(2*__import__('math').tan(__import__('math').radians(81/2)))
    ax[1,1].plot(distance,[f*.14/d for d in distance],label='140 mm aperture width')
    ax[1,1].plot(distance,[f*.056/d for d in distance],label='56 mm lamp length')
    ax[1,1].axhline(2,color='gray',linestyle=':');ax[1,1].set(title='320 px camera, assumed HFOV 81 deg',xlabel='Distance (m)',ylabel='Projected size (px)',ylim=(0,30));ax[1,1].legend(fontsize=8)
    fig.savefig(OUT/'evidence.png',dpi=160)
    print(f'Report: {OUT}/report.md')

if __name__=='__main__':main()
