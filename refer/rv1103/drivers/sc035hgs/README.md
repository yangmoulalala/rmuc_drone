# SC035HGS 内核驱动候选

来源：[Rockchip 驱动固定版本](https://github.com/BPI-SINOVOIP/BPI-R2PRO-BSP/blob/938b4b14d8ee8e332a6cf04111a11d9a95156a6d/kernel/drivers/media/i2c/sc035hgs.c)，原文件 GPL-2.0，保留其版权声明和许可证标记。针对本机 SDK 的 V4L2 API 调整了 PAD 枚举和总线配置回调；寄存器表和上游 Bayer 媒体格式未变。

候选模式为 640×480 RAW10、单 lane、24 MHz MCLK，驱动声明 120 fps。源码帧时序与像素时钟注释有冲突，尚未实测帧率。不能仅凭驱动声明推断传感器颜色版本。详细边界、转接板引脚和验收要求见 [`docs/SC035HGS选型与接线分析_20261110.md`](../../../SC035HGS选型与接线分析_20261110.md)。

在工作区根目录执行：

```sh
make -C "$PWD/luckfox-pico/sysdrv/source/kernel" \
  O="$PWD/luckfox-pico/sysdrv/source/objs_kernel" \
  M="$PWD/docs/RV1103通用资料/drivers/sc035hgs" ARCH=arm \
  CROSS_COMPILE="$PWD/luckfox-pico/tools/linux/toolchain/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-" modules
```

2026-11-10 在本机编译通过，当前 Mini 空载注册、卸载成功；未在 SC035HGS 实物上探测、出图或测帧率。模块没有安装为板上自启，设备树和应用需另行适配。构建产物不提交仓库。
