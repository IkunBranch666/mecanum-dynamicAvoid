# STM32F407 麦轮底盘控制固件

基于 STM32F407VE、STM32 HAL 和 FreeRTOS 的四轮麦克纳姆底盘固件，默认适配 F4C26 控制板。底盘可由 USB HID 手柄操控，也可通过 USART2 接收上位机的平面速度指令，并回传底盘速度、IMU 和电池状态。

## 功能

- **四轮控制**　将前进、横移和旋转速度换算为四轮目标。使用编码器测速、PID 调节和 PWM 驱动。
- **手柄与上位机通信**　支持 USB HID 手柄优先接管，以及 USART2 串口运动使能、指令超时停车和急停锁定。
- **传感器与显示**　默认配置读取 MPU6050 六轴数据和电池电压，并支持板载 OLED 和语音触发。

## 编译

1. 在 Keil µVision 5 中安装 Arm Compiler 5（工程配置使用 5.06 update 7），以及 `Keil::STM32F4xx_DFP@2.5.0` 和 `ARM::CMSIS@5.7.0`。
2. 打开 [Keil 工程](MDK-ARM/stm32f407_mecanum_base.uvprojx)，选择 `stm32f407_mecanum_base` 目标后执行 **Rebuild**。HEX 输出路径为 `MDK-ARM/build/stm32f407_mecanum_base.hex`。
3. 在 Keil 中按实际连接选择 SWD 调试器，再下载到板子。[CubeMX 工程](stm32f407_mecanum_base.ioc) 可用于查看外设与引脚分配，对应 STM32CubeMX 6.12.1 和 STM32CubeF4 1.28.1。

## USART2 接口

| 项目 | 约定 |
| --- | --- |
| 串口 | 115200 baud，8N1 |
| 速度指令 | `AA 55 0B 50`，随后依次是 `vx`、`vy`、`wz` 三个大端有符号 16 位值，末尾为一字节累加校验。速度单位为 mm/s、mm/s、mrad/s。 |
| 状态反馈 | 每 20 ms 调度一次，36 字节，以 `AA 55` 开头、`7D` 结尾。包含六轴 IMU、底盘速度、电量及状态位。 |
| 串口急停 | `AA 55 05 51 55`，可请求锁定底盘。 |

F4C26 上电后默认锁定。要恢复手柄控制，将摇杆和方向键回中，同时按住 Select/Back 和 Start 超过 1 秒，然后松开两键。串口运动须经手柄授权，有效指令中断 300 ms 后底盘清零目标。协议字段和授权条件见 [串口实现](app/src/chassis_uart.c)、[手柄处理](app/src/gamepad.c) 和 [底盘控制](app/src/chassis.c)。

## 目录

| 目录 | 内容 |
| --- | --- |
| [`app/`](app/) | 底盘、轮速控制、手柄、串口、IMU、电量、OLED 和语音模块 |
| [`Core/`](Core/) | STM32 入口、外设初始化、中断及 FreeRTOS 任务 |
| [`USB_HOST/`](USB_HOST/) | USB Host 和 HID 适配层 |
| [`Drivers/`](Drivers/) 与 [`Middlewares/`](Middlewares/) | HAL、CMSIS、USB Host 库和 FreeRTOS |
| [`MDK-ARM/`](MDK-ARM/) | Keil 工程、启动汇编和调试配置 |

## 来源与许可

本工程整理自 [Yeahbot RF4 固件](https://gitee.com/Wang-Hong-Wei/rf4)。2026-12-12 对工程名、文件命名和本说明做了整理。

根目录保留上游的 [GNU GPL v3 许可证](LICENSE)。第三方代码保留各自的版权及许可声明，包括 [STM32 USB Host 的 SLA0044](Middlewares/ST/STM32_USB_Host_Library/LICENSE.txt)。再分发时请核对相应组件的授权范围。
