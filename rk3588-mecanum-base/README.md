# RK3588 麦轮底盘与雷达观察

本目录是 C26 的 RK3588 端程序。底盘固件以 [stm32f407-mecanum-base](../stm32f407-mecanum-base) 为准。当前可在车体静止时查看雷达回波与各方向净距，也可以单独读取 STM32 回传。**当前配套固件没有手柄雷达拦截功能。** RViz 中的 STOP、HOLD 和侧向提示只供观察，不能代替急停。

## 静止观察

板端使用 Ubuntu、ROS 2 Jazzy 和 Python 3。请先确认已安装 `rviz2`、`robot_state_publisher`、`tf2_ros`、`visualization_msgs`、`sensor_msgs`、PyYAML、NumPy 及 `flock`。现有 `~/Desktop/lidar_ws` 工作区需要能提供 `lslidar_driver` 和 `ares_description`，后者包含车体 URDF 和网格。驱动、网格与厂商二进制由该工作区提供。

在桌面终端进入本目录，保持底盘断电，仅给 RK3588 和网口 N10P 供电。

```bash
bash passive/observe.sh --decision --view --seconds 120
```

无图形桌面时去掉 `--view`。启动脚本限定本机 ROS 域 96，运行时间为 5～120 秒，记录写入 `.run/`。程序核对温度，达到 75 °C 时退出，退出时会清理本次启动的雷达、车体显示及 RViz 进程。不要并行运行另一份雷达驱动或重复发布相同的 TF。

- 雷达使用 [N10P 参数](config/lsn10p_net.yaml)，请按实际网络设置传感器及目的地址。UDP 端口为 2368 和 2369。当前使用全周扫描，`/scan` 的坐标系为 `laser`。
- [雷达外参](hardware/laser_extrinsics.yaml)记录了离地高度约 190 mm，其中 `base_link` 离地 60.36 mm。此高度根据外壳接缝估测，光学中心尚未精测。
- 静态显示采用 37 cm × 29 cm 的预留车体轮廓。距离按回波到轮廓的最近水平距离计算。15 cm 和 30 cm 是显示分区，不能作为实车停车距离。盲区、扫描平面外及回波不足的区域都不能视为畅通。

## 程序入口

| 路径 | 用途 |
| --- | --- |
| [hardware/rf4_ros_bridge.py](hardware/rf4_ros_bridge.py) | ROS 2 串口桥。默认只读，使用 115200 8N1。发布 `/odom_raw` 和有效样本对应的 `/imu/data_raw`。 |
| [hardware/rf4_uart.py](hardware/rf4_uart.py) | 36 字节反馈帧解析、串口独占、指令封装与急停确认。保留板端通信逻辑，移除了手动试车命令行。 |
| [passive/observe.py](passive/observe.py) | 驱动管理、静态 TF、雷达、近距判断与 RViz 显示。该入口不打开底盘串口。 |
| [hardware/camera.launch.py](hardware/camera.launch.py) | 默认关闭。支持普通 USB 免驱相机及 Astra Pro，分别依赖 OpenCV 与 cv_bridge，或 astra_camera。 |
| [hardware/laser_tf.launch.py](hardware/laser_tf.launch.py) | 在没有车体模型发布 TF 时，单独发布雷达静态变换。 |
| [scripts/run_yolo.sh](scripts/run_yolo.sh) | 调用已有 `lidar_ws` 中的 `yoyo` 检测节点，依赖对应 RKNN 权重、运行库和 RGA。 |
| [direction_permit/](direction_permit/) | 方向许可计算和协议编解码，仅处理内存数据，尚未接入实车串口。 |

串口桥的 `enable_motion` 默认值为 `false`。保留了原板端显式开启控制时的速度通道。这个通道与方向许可模块相互独立，当前不会经过雷达判断。请保持默认只读设置。

## 与板端工作目录的对应关系

仓库从 `ikun_gogogo` 中提取主程序。雷达公共函数从检查入口拆到 `passive/lidar_runtime.py`，驱动读取本目录的配置副本。串口公共函数从旧命令行入口拆到 `hardware/rf4_uart.py`。YOLO 启动入口只保留板端模式。仿真、测试脚本、生成文件、采集记录、备份和模型权重不随源码发布。
