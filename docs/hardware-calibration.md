# 硬件与相机标定

SC3336 默认使用 800×424 RAW10。机载采集参数见[机载说明](../onboard/README.md)，仿真和离线工具的相机几何配置见 [`cfg/hardware-current.json`](../cfg/hardware-current.json)。

从项目根目录启动 WebUI：

```sh
.venv/bin/python -m tools.webui --port 8770
```

打开 `http://127.0.0.1:8770/`，在「真机操作台」连接 RV1103 后展开视频下方的「模块任务测试」。相机组提供曝光、增益及帧间隔读取、棋盘格采样与求解。光流组提供原始传感器波形和静态校验。界面会分别显示已采集的样本与求解结果。详见[工具说明](../tools/README.md)。

历史 640×480 棋盘及测距记录、原始标定与飞行日志按原路径保存。相机占用与维护要求见[机载说明](../onboard/README.md)。
