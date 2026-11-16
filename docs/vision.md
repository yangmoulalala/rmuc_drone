# 黑板与紫白灯条识别

目标宽135 mm、高125 mm；左右边缘各安装一根长56 mm的紫白灯条，竖直且上下居中。黄色纸可保留，但不是检测条件。

检测要求亮白核心、紫蓝边缘、细长形状、近似平行和相近长度，两灯之间应有黑色区域。亮度不足的倒影、单灯、无紫色边缘和无黑板灯对会被拒绝。一根灯条消失时立即报无目标。

预览中的青色四边形跟随灯条轴向，红框由灯条端点及安装尺寸按平面投影推算黑板边界，绿点表示中心。红框可随roll旋转和透视变形；它不是逐边测量结果，因此机载`quad_ok`保持0。

距离代理使用56 mm灯长。2026-11-14已接受51张棋盘bench模型，并完成棋盘三距离和灯条0.5/1 m静态粗筛；曝光、光晕、遮挡和误差仍会影响距离，法向未标定。

## RAW10高速输入

默认从CIF `/dev/video0`取得640×480 RAW10，使用协商的行stride，按Rockchip DDR连续小端10位打包解码（并非MIPI线上RAW10排列）。传感器为BGGR；CIF fourcc虽为RG10，也不能据此互换红蓝。

每个2×2 Bayer单元做快速颜色重建，固定黑电平/平方根显示曲线后转全幅NV12。输出为640×480，颜色细节为2×2单元分辨率；预览和检测共用同一转换结果，未改原灯条阈值。三个DMA缓冲避免已观察到的双缓冲偶发半速问题；转换完成即归还DMA缓冲。

识别约70 FPS；当前观测与策略推理约69 Hz，历史观测/动作仍按33.3 ms间隔取样，RC约70 Hz。当前已加载RAW640畸变模型；bench模型的`camera_calibrated=0`表示策略输出未批准，加载状态看`camera_model_loaded=1`，几何有效性看`camera_geometry_valid`。当前相机上仰14°，机载观测与新策略已同步，仍不能用于自主飞行验收。详见[高速模式记录](camera-120fps.md)。

## 预览

```sh
python3 tools/live_preview.py --port 8765 --every 4
```

默认显示方向为0°，保持当前RAW图像正向；已移除原先固定180°旋转造成的倒置。网页`Rotate 180°`按钮可切换0°/180°，启动时也可用`--rotation 180`。图像、检测框/灯条四边形和中心点同步旋转，文字保持正向。`/status`及`/frame.json`提供`display_rotation_deg`；原始NV12和检测坐标保持传感器方向。显示设置独立于策略观测，不修改相机内参、机体坐标变换或飞控配置。

默认每4帧发一次预览，理论约17.5 FPS，实际受SSH/编码负载影响。收到首帧后终端打印访问地址，保持该终端运行：Windows 浏览器优先打开 `Preview (Windows / WSL)` 后的地址，WSL 内使用 `http://127.0.0.1:8765/`。端口已占用时先检查已有页面；换端口不能让第二个进程同时占用相机。

若已显示 `First frame received`，但 Windows 无法访问 `127.0.0.1`，可能是 WSL NAT 模式的 localhost 转发失效。脚本已监听 `0.0.0.0`，可直接通过 WSL IPv4 地址访问。旧版脚本未打印此地址时，在 Windows PowerShell 执行 `wsl -d ubuntu24 -- hostname -I`，选取 WSL 网卡的 IPv4 地址，在浏览器打开 `http://<WSL-IP>:8765/`。WSL 重启后地址可能改变，以本次启动输出为准。

可在 Windows PowerShell 执行 `curl.exe --noproxy "*" --max-time 5 http://<WSL-IP>:8765/status` 验证直连；返回含 `frames` 的 JSON 表示网页服务可达。页面可打开但没有画面时，再检查 `/status` 的 `error`、`frames` 和 `age`。若 curl 成功而浏览器失败，检查浏览器代理是否绕过该 WSL 地址。

| 接口 | 内容 |
|---|---|
| `/mjpeg` | 带框视频流 |
| `/snapshot.jpg` | 当前JPEG |
| `/status` | 帧数、帧龄和错误状态 |
| `/raw.nv12` | 当前640×480 NV12帧（460800字节） |
| `/frame.json` | 当前检测几何 |

开发机将低分辨率原始帧转成JPEG，板端不分配高分辨率预览缓冲。服务暂停/恢复及相机锁由`live_preview.py`和`onboard/run_preview.sh`管理。

## 回归检查

```sh
make -C onboard all test
python3 tools/test_rotated_geometry.py
# 需要保留渲染图时指定项目外目录：
python3 tools/test_rotated_geometry.py --output-dir /tmp/drone-geometry
```

合成测试覆盖-180°到180°每5°及±89°/±91°，结合透视和剪切，共308组。历史验收最大角点误差2.255像素。`onboard/fixtures/`保留实际大roll失效帧和普通/倾斜代表帧。

大roll修复将两灯中心偏斜容差从按灯长计算改为按中心间距计算，仍保留平行度、长度、核心/光晕及黑色区域检查。两灯出画、遮挡、曝光不足或偏斜超出匹配范围仍可能失效；测试不覆盖所有照明与距离。
