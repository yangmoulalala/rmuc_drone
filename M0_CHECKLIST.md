# M0 里程碑：硬件可行性验证

**目标**: 测量所有影响任务可行性的物理参数  
**判据**: 如果 `横向余量 < 10mm`，必须更换硬件或放大门尺寸  
**时间**: 1-2 天

---

## ✅ 必测参数（5 项）

### 1. 机体几何

#### 1.1 轴距与桨径
```
[ ] 对角轴距 (wheelbase)    _______mm  (卡尺量电机中心对角距)
[ ] 桨径 (prop_dia)          _______mm  (桨叶总直径)
[ ] 机身厚度 (thickness)     _______mm  (最低点到最高点，含电池)
```

**计算**:
```
arm = wheelbase / (2 * sqrt(2))           = _______mm
half_span = arm + prop_dia/2              = _______mm
横向余量 = (140 - 2*half_span) / 2        = _______mm
```

**判据**:
- ✅ 横向余量 ≥ 15mm → 继续
- ⚠️ 10-15mm → 可行但紧，考虑换小桨
- ❌ < 10mm → **任务不可行**，必须换硬件

#### 1.2 测量方法
1. 把飞机放平，俯视拍照（带比例尺）
2. 标记 4 个电机中心，测对角线
3. 转 45° 再测（验证 X 型）
4. 桨叶平放测直径
5. 侧视测厚度（电池装好）

**照片存档**: 
```
[ ] figs/m0_top_view.jpg
[ ] figs/m0_side_view.jpg
[ ] figs/m0_prop_measurement.jpg
```

---

### 2. 质量与推力

#### 2.1 质量
```
[ ] 裸机质量 (无电池)        _______g
[ ] 电池质量                 _______g
[ ] 总起飞质量 (mass)        _______g  (= _______kg)
```

#### 2.2 推力曲线
**目标**: 标定 `T = λ1 · V^λ2 · (λ3·T̂ + (1-λ3)·T̂²)`

**方法A** (悬停测试):
```bash
# 挂载递增负载，记录悬停油门
满电电压: _______V
空载悬停: _______% 油门
+10g:     _______% 油门
+20g:     _______% 油门
+30g:     _______% 油门
亏电(3.3V): 悬停 _______% 油门
```

**方法B** (测力计):
```
[ ] 最大推力 (max_thrust)    _______N  (4 电机全速)
[ ] 推重比 T/W               _______   (应 > 3.5)
```

**判据**:
- T/W > 4.0 → 余量充足
- T/W 3.5-4.0 → 可行
- T/W < 3.5 → 机动性不足，考虑换电机/桨/减重

---

### 3. 相机参数

#### 3.1 型号与快门
```
[ ] 相机型号/传感器         _______________
[ ] 快门类型                [ ] 全局快门  [ ] 卷帘快门
[ ] 最大帧率 (@哪个分辨率)  _______fps @ _______×_______
[ ] 读出时间 (卷帘)         _______ms  (从第一行到最后一行)
```

**卷帘快门风险**:
```
运动模糊 = 速度 × 读出时间
4 m/s × 8 ms = 32 mm  (门的 23%，会严重畸变)
```

**判据**:
- ✅ 全局快门 → 完美
- ⚠️ 卷帘 + 读出 < 5ms → 可用（需补偿）
- ❌ 卷帘 + 读出 > 8ms → 必须换相机或降速到 2 m/s

#### 3.2 内参标定
```bash
# 用 OpenCV 棋盘格标定
python tools/calibrate_camera.py --images calib/*.jpg --out calib/intrinsics.json
```

```
[ ] 分辨率 (width × height)  _______×_______
[ ] 水平视场角 (hfov_deg)    _______°  (测量值，不是规格书)
[ ] 焦距 (f)                 _______px (= width/2 / tan(hfov/2))
[ ] 相机上仰角 (tilt_deg)    _______°  (光轴相对机体 x 轴)
[ ] 畸变系数 k1, k2          _______, _______
```

**验证方法**:
1. 飞机悬停，门在 5m 处
2. 拍照，测门宽在图像上的像素
3. 反算焦距: `f = (门像素宽度 × 距离) / 门实际宽度`
4. 与标定值对比（误差应 < 2%）

#### 3.3 最小可检测距离
```
门宽 140mm 在不同距离的像素宽度:
距离   像素宽度 (f=_______px)   判定
15m    _______px               [ ] ≥6px (可检测色斑)
10m    _______px               [ ] ≥13px (可拟合边线)
5m     _______px               [ ] ≥26px (稳定 PnP)
```

---

### 4. Betaflight 配置

#### 4.1 固件信息
```
[ ] BF 版本                  _______________
[ ] 飞控型号                 _______________
[ ] 陀螺仪采样率             _______Hz
[ ] PID 循环率               _______Hz
[ ] 允许 ACRO 模式           [ ] 是  [ ] 否
```

#### 4.2 通信接口
```
[ ] MSP 串口                 _______  (UART1/2/3...)
[ ] 波特率                   _______
[ ] companion 接法           [ ] USB  [ ] UART  [ ] 其他: _______
```

#### 4.3 必改配置
```bash
# 在 BF CLI 里运行
set rc_smoothing = OFF              # 减少 5-15ms 延迟
set rc_smoothing_auto_factor = 0
set rc_smoothing_setpoint_cutoff = 0
set rc_smoothing_feedforward_cutoff = 0

# 读取 RC→角速率映射
get rc_rate
get super_rate  
get rc_expo

# 记录
[ ] rc_rate        = _______
[ ] super_rate     = _______
[ ] rc_expo        = _______
```

**标定 RC→deg/s**:
1. 发送 MSP_SET_RAW_RC (roll=1000, others=1500)
2. 读 Blackbox，记录实际角速率峰值
3. 重复 roll=1200, 1500, 1800, 2000
4. 拟合曲线存入 `firmware/bf/rate_map.json`

---

### 5. 端到端延迟

#### 5.1 链路延迟测试
**方法**: LED 闪烁测试
1. companion 点亮 LED
2. 相机拍到
3. companion 检测到 → 发 MSP 指令
4. BF 执行 → 电机转速变化
5. IMU 测到加速度

**工具**:
```bash
python tools/measure_latency.py --camera /dev/video0 --msp /dev/ttyUSB0
```

**记录**:
```
[ ] 相机曝光时长            _______ms  (期望 ≤ 1ms)
[ ] 相机→companion 传输     _______ms
[ ] 感知处理 (色斑)         _______ms  (期望 < 10ms)
[ ] MSP 指令传输            _______ms
[ ] BF rate PID 响应        _______ms  (τ_rate)
[ ] 电机响应                _______ms  (τ_thrust)
[ ] 总延迟 (τ_loop)         _______ms  (期望 < 60ms)
```

**判据**:
- τ_loop < 50ms → 优秀
- 50-70ms → 可用
- > 70ms → 瓶颈，需优化（降分辨率/换相机/优化代码）

#### 5.2 IMU 时间同步
```
[ ] companion 与 BF 时钟差  _______ms  (MSP 往返 / 2)
[ ] 相机时间戳来源          [ ] 曝光中点  [ ] 接收时刻  [ ] 其他: _______
```

**验证**:
1. 录一段快速机动（摇杆最大）
2. 对比 MSP IMU 时间戳 vs companion 系统时钟
3. 误差应 < 2ms（否则 8 m/s 下 = 16mm 位置误差）

---

## 📊 计算结果汇总

完成上述测量后运行：
```bash
python sim/preflight_check.py --measured-params M0_measured.json
```

**输出示例**:
```
============================================
   PREFLIGHT CHECK
============================================
footprint span (yaw 0°)    : 121.5 mm
footprint span (yaw 45°)   : 141.4 mm   <-- CANNOT FIT
lateral margin (yaw 0°)    : ±9.25 mm   <-- THE number
max yaw misalignment       : ±8.3 deg

verdict: MARGINAL
  - lateral margin is below 15 mm
  - consider 40mm props or 160×160mm gate

At 4 m/s, error budget:
  position   : 4 mm
  velocity   : 3.3 mm  (σ_v=0.03, t_open=110ms)
  attitude   : 1.8 mm  (σ_ψ=0.3°)
  total σ_y  : 9.1 mm  → 50% collision risk

recommendation: operate at 2-3 m/s
============================================
```

---

## ✅ 完成标准

- [ ] 所有 5 项参数已测量
- [ ] 照片已存档 `figs/m0_*.jpg`
- [ ] 参数已写入 `M0_measured.json`
- [ ] `python sim/preflight_check.py` 运行通过
- [ ] 判据：**横向余量 ≥ 10mm** 或已决定更换硬件
- [ ] `sim/params.py` 已更新为实测值（移除所有 `TODO`）

**签字**: _____________  日期: _____________

---

## 如果判定不可行

### 选项 A: 更换硬件
```
换 40mm 桨（从 50.8mm）   → 余量 +5.4mm
换 60mm 轴距（从 70mm）   → 余量 +3.5mm
两者都换                  → 余量 +8.9mm  (达到 18mm，安全)
```

### 选项B: 放大门框
```
改用 160×160mm 门         → 余量 +10mm 单边
改用 180×180mm 门         → 余量 +20mm 单边  (降低挑战性)
```

### 选项C: 降速到 1.5-2.5 m/s
```
降速到 2 m/s:
  - 盲区停留时间 110ms (vs 85ms @4m/s)
  - 但相对速度更易估准（σ_v 从 0.05 降到 0.03）
  - 净效果：误差预算从 9mm 降到 7mm
```

**决策**: 记录在 `docs/00_decision_log.md`
