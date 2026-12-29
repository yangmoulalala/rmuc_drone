# 配置文件说明

`cfg/` 保存当前无人机硬件标定、3D 仿真参数与真机/仿真统一运行参数：

| 文件 | 用途 |
|---|---|
| `hardware-v2.json` | **V2 硬件参数**（108 g、120×120 mm、2S 520 mAh、LYIF722DUAL STM32F722 + ICM42688P + DPS310 气压计、SC3336 `1152×320 @ 92.6 FPS` 上仰 12° 前置 50 mm、MTF02P 居中、基于实飞黑匣子拟合的 2S 推力曲线与角速度延迟） |
| `hardware-current.json` | V1 硬件参数（110 g、90 mm 轴距、1S 550 mAh、SC3336 `800×424 @ 75 FPS` 标定内参/畸变） |
| `drone-sim-profile.json` | 基于实飞黑匣子与日志标定的 3D 仿真动力学、电池、MTF02P/IMU/相机噪声与域随机化配置 |
| `runtime-params.json` | WebUI「程序参数」页持久化文件，真机（`/oem/drone/runtime_params`）与 3D 仿真共用同一套参数 |

## 关键硬件参数（V2 默认 / `DRONE_HW_VERSION=2`）

| 参数 | V2 当前值 (`hardware-v2.json`) | V1 基准 (`hardware-current.json`) |
|---|---|---|
| 起飞质量 / 外廓 | 108 g / 120×120 mm | 110 g / 90 mm 轴距（110 mm 外廓） |
| 动力电池 | 2S 520 mAh（标称 7.6 V，悬停油门 ~46–50%，最大推力 ~2.92 N / 推重比 ~2.76:1） | 1S 550 mAh LiHV（标称 3.5 V，最大推力 2.05 N / 1.90:1） |
| 飞控与传感器 | `LYIF722DUAL`（STM32F722 + ICM42688P + DPS310 气压计），UART4↔UART2（默认 2000000 MSP），MTF02P 接 UART3（居中安装） | `BETAFPVG473`（STM32G474 + BMI270），UART4 921600 |
| 相机模式 | SC3336 RAW10 `1152×320 @ 92.6 FPS`（2×H / 4×V，`VISION_Y_SCALE=2.0`，正装 0°、上仰 12°、光心前 50 / 上 20 mm） | SC3336 RAW10 `800×424 @ 75 FPS`（2×H / 3×V，`VISION_Y_SCALE=1.5`，HFOV 50.4°） |
| 目标装甲板 | 135×125 mm，两侧 56 mm 竖直红/蓝灯条，基地中心高度约 1.05–1.06 m | 同左 |

标定步骤与实机参数更新见 [硬件标定文档](../docs/hardware-calibration.md)。
