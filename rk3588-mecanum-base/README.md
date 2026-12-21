# RK3588 与 C26 手柄辅助避障

本分支对应 [HA v2 可驱动固件](../stm32f407-mecanum-base/README.md)。手柄接收器接 STM32，N10P 雷达通过网口接 RK3588。每次启动默认只读。RK3588 仅计算并在明确启用后回传方向许可，无法远程解锁或指定车速。与 [NP v1 静止台架](direction_permit/README.md) 使用不同的协议标识和入口。

## 初次检查

整车断电，物理断开全部四路电机，控制板单独供电并保持急停锁定。保持手柄在线、摇杆和方向键回中，勿按解锁组合键。确认没有其他串口桥或雷达节点运行，在本目录执行下列命令。

```bash
bash hand_assist.sh --seconds 10
```

应显示 HA v2、急停锁定、手柄回中。结束时发送位图和确认数都应为 0，曾解锁应为 False。完整报告见 `.run/assist_*/summary.json`。只读检查正常时也没有有效许可。若发生异常，停止本轮检查，保持电机断开并保存报告。

## 退出原因怎么读

如果运行中止，请查看本轮报告中的 `error`、`feedback_stop` 和 `last_feedback`。`arm_seen` 只表示本轮曾解锁，最后一次有效反馈的锁定状态保存在 `last_feedback.locked`。失联后无法仅凭旧反馈推断当前状态。

- `relocked` 表示已经观察到从手柄控制恢复到锁定。HA v2 会在锁定时清空手柄快照，手柄码 255 只说明该帧没有有效输入。协议没有上报具体的锁定原因。
- `no_pad`、`pad_conflict`、`zero_battery` 和 `locked_motion` 分别表示无有效输入、两通道冲突、电量百分比为零及锁定时有非零速度反馈。其他退出条件看 error。
- `feedback_tail` 保存最近最多 64 条有效反馈，时间按 RK 收包时刻相对最后一帧计算。moving 来自车体速度字段，无法区分四轮编码器。电机线断开时，获准运动并持续无编码器计数可能触发 400 ms 保护。受阻的方向不进入轮速控制。不要靠长按或关闭保护来试车。

## 接口与限制

- `--enable-permits` 是可驱动模式的显式开关。首次只读检查不要添加。它要求连续的本机版本反馈、锁定、手柄在线回中、轮速为零、有效非零电量、无先前许可。先只读识别，重新打开后再核对一次。实际解锁只能来自 STM32 的本地手柄。
- 板端只接受单个实时扫描源。按手柄的 8 个平移方向、原地转动和混合运动分别生成许可，串口只回传 15 字节方向包。不能与其他控制程序、历史回放或导航节点混用。默认使用本机 ROS 域 97，75 °C 及以上停止。每次运行有时限。
- 进入发放许可阶段后，扫描异常、回执序号错乱、串口连续性中断或手柄失联均会结束本轮。退出后不继续刷新许可。控制板会按令牌年龄自行失效。终端退出不代表实车已经停稳。
- 车体半长和半宽按 185、145 mm 估算，雷达相对车体中心在前方 76.211 mm、左侧约 0.30 mm。扫描平面高度约 190 mm，未进行光学标定。几何模型保留原先的保守阈值。减速度为假设值。低矮物、台阶、反光表面和盲区可能漏检。单层扫描和软件急停不能替代物理断电措施。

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

## 只接雷达，用键盘模拟手柄

STM32 保持断电，RK3588 和网口 N10P 供电。进入本目录，在 NoMachine 桌面终端执行以下命令。

```bash
bash passive/observe.sh --virtual-pad --view --seconds 120
```

普通 SSH 终端去掉 `--view` 即可。让键盘焦点留在终端。此模式不打开底盘串口，不发布速度，不需要接入 USB 手柄。请勿同时指定 `--keys` 或 `--shadow`。RViz 顶部应显示 `N10P / SIM-PAD / UART-OFF`。

| 操作 | 预览 |
| --- | --- |
| W、D、S、A | 前、右、后、左 |
| Q、E、Z、C | 左前、右前、左后、右后 |
| J 或 L、M | 检查原地旋转、混合输入 |
| 空格 | 回中 |
| Ctrl+C | 结束本次观察 |

按一次保留选择。`BLOCK` 表示所选方向按当前模型会被拦截，`FOLLOW` 表示模拟放行。障碍解除后仍按住原方向会显示 `RECENTER`，须先按空格再选方向。`OPEN` 仅表示这一圈对应的检查区域内未见阻挡。界面上不会因为按键而移动车体模型。

每次运行会在 `.run/observe_*/` 中保存逐圈的 `ranges.jsonl` 及 `summary.json`。`preview_ok` 反映雷达、坐标和显示是否正常，`virtual_pad.choices` 记录选过的方向及各状态圈数。`uart_opened`、`uart_tx_enabled` 和 `motion_output` 应均为 `false`。这些结果仅用于观察，不能证明机械制动性能。

## 原固件静止核对

这一步使用现有 36 字节反馈。手柄保持回中，STM32 保持急停锁定，车辆静止，RK3588 与网口 N10P 正常供电。无需烧录或连接摄像头。在 RK3588 工程根目录运行下面的命令。

```bash
bash passive/observe.sh --parked-check --seconds 30
```

可在 NoMachine 终端加 `--view` 显示 RViz。不要与 `--keys` 或 `--virtual-pad` 混用。程序只读串口，不发送速度、方向许可或解锁请求。接收到的每帧都应反馈急停、禁止串口控制、看门狗、电池有效和零速度。保留了对电量有效位和百分数的检查，仅凭百分数不能验证电池带载能力。

正式计时前先等连续三圈有效扫描。若仅第一圈缺少部分回波，这一圈单独记入 `partial_first`，不计入检查时长。请等程序自动退出。提前关闭 RViz 或按 Ctrl+C 会保留数据，整轮标记为未完成。预热期间也检查每一帧底盘反馈。运行中覆盖中断、任一非零速度或锁定状态异常均需复核，后续恢复不会清除本轮异常。

每圈的雷达和最新反馈配对结果存入 `ranges.jsonl`，约每秒 10 圈。`feedback.csv` 逐帧记录约每秒 50 帧的底盘反馈。同批到达的帧共用接收时间，帧号可以区分先后。每秒终端快照可能看不到短暂的非零反馈。

- `shadow.joint_scans` 统计有方向判断且有新鲜串口反馈的圈数，未检查车轮是否静止。
- `parked.ready_scans` 和 `parked.evaluated_scans` 分别统计雷达就绪圈数和实际执行低速几何计算的圈数。以整轮 `parked_ok` 为准。异常后的局部结果只用于诊断。
- `parked.nonzero_frames` 和 `parked.longest_nonzero_run` 分别是非零反馈总帧数和最长连续帧数。`shadow.max_abs_velocity` 是各轴绝对峰值，单位依次为 mm/s、mm/s 和 mrad/s。

结果保存在启动时显示的目录。查看 `summary.json` 的 `parked_ok` 和 `parked.problems`。通过表示静止时传感器、锁定反馈与数据时序符合本轮检查条件。串口持续速率参考范围为 35～65 Hz，间隙需短于 200 ms。雷达须满足原有全周与坐标检查，至少十圈且至少 80% 的扫描需同时获得有效判断和锁定反馈。发现异常时保持锁定，检查供电、串口、雷达或车轮后重新运行。

[低速检查](direction_permit/motion_review.py)和 [静止记录](passive/parked.py)使用米和秒。每圈以零里程变化为前提，对前、后、左、右、转动和带转向的平移做六次几何计算。输入速度仅作计算参考。车体用 37 cm × 29 cm 轮廓的外接圆，再预留 3 cm。0.45 m/s² 减速度与 0.45 秒反应时间都是建模假设。手柄预览使用另一组速度和矩形覆盖，两个显示可以不同。

- `clear` 表示当前低速假设下未见侵入检查范围的回波。`near` 表示有近物。`yield` 表示发现近处新增回波，暂缓判断，可能与遮挡或反射变化有关。后两种状态也能通过静止数据核对。
- 测距超龄、时间戳异常、覆盖不足或多源使结论失效。运行中的有效判断一旦中断，需重新做完整的静止核对。检查结果不等于实际制动能力，原车没有接入这套自动避障逻辑。

## 固定纸箱的方向核对

保持急停锁定、轮子静止。一次只测一个方向。先摆箱，手和身体退开，再启动检查，等 8 秒计时自动完成。用宽约 28 cm、高于 19 cm 扫描线的箱面，面朝雷达。沿水平方向量雷达圆心到箱面的距离，箱面中点与所选轴线对齐。右侧指面朝行驶方向时的右手边。

正右方 30 cm 放好后运行

```bash
bash passive/observe.sh --box-check right --wait-aligned
```

上一轮结束后，将同一个箱子移到正前方 25 cm，放好后运行

```bash
bash passive/observe.sh --box-check front --wait-aligned
```

- `--wait-aligned` 在雷达预热完成后提供最多 20 秒的准备时间。先把纸箱大致摆好，再根据“距雷达”提示只调整箱子。几何位置合适且没有动态暂缓时，距离相对起点波动不超过 1 cm，连续稳定 0.6 秒后开始正式计时。近物和未见阻挡两种稳定状态均可开始。保持静止，等自动结束。
- 正式计时只有一次，默认 8 秒。准备期间的扫描和串口异常仍会导致整轮失败。省略 `--wait-aligned` 时沿用原有计时方式。准备时间、正式时长和逐圈的阶段标记分别见 `alignment_s`、`timed_s` 和 `ranges.jsonl` 中的 `box.timed`。
- 汇总中的 `box.simulated_pad` 只统计正式计时内的方向判断。它按手柄预览的矩形扫掠范围判断该方向是否受阻，与低速纸箱核对分别统计。没有读取手柄按键或向 STM32 写入许可。原车固件不具备这套雷达自动拦截功能。
- 该模式自动执行原有静止核对。轴线距离以雷达中心为原点，终端上方的净距以带余量的车体轮廓为起点。两者会有差别。
- 纸箱核对使用所选方向中间 ±4° 及两边 8°～14° 的三组扫描点。每组至少 3 点，用沿轴线投影的中位数估算箱面位置。中央距离与目标相差不超过 2 cm，三组中位数相差不超过 3.5 cm，并且低速模型对所选方向报近物，才记为一圈匹配。这是静止摆箱的工程判据，不能识别物体种类或测量实车制动距离。
- `box_ok` 要求整轮 `parked_ok` 通过、计时区间至少 80% 圈匹配且末尾连续匹配至少 2 秒。动态暂缓、无效扫描都不算匹配。出现覆盖故障后，诊断距离继续显示，但本轮无法通过。缺口信息与扫描数据供复盘，禁止据此推断缺口内没有障碍物。
- `summary.json` 保存方向、匹配圈数、末尾稳定时长和覆盖故障。`scan_samples.jsonl` 在纸箱模式记录每圈距离，普通静止核对仅记录覆盖异常圈。雷达角度以车头为 0°，左 90°，后 180°，右 270°。缺口中心表示有效点之间最大角间隔的中点，稀疏区间列出不足两个有效点的 5° 区间起点。以上选项仅作静止检查，不连接控制输出。

## 主线原固件的串口与雷达联合观察

手柄接收器仍插在 STM32 上。保持急停锁定，不用推杆。在 RK3588 桌面终端进入项目目录，执行下列命令。

```bash
bash passive/observe.sh --shadow --view --seconds 120
```

- 顶部显示串口状态和电量，底部显示编码器测得的 vx、vy（mm/s）及 wz（mrad/s）。旧反馈帧没有手柄原始按键。静止时无法判断有没有按键，禁止把轮速当手柄意图。
- 八个方向分别按车身经过的区域判断。`BLOCK` 表示按当前模型预计会拦截，`OPEN` 表示该方向本圈未见阻挡，`?` 表示数据不足。界面不具备执行刹车的能力。转动与混合方向另见终端。实际方向由操作人员决定。
- `LOCKED` 来自 STM32 的急停标志。超过 200 ms 没收到有效串口反馈，显示 `NO-RX`，清空速度和电量。串口只以 `O_RDONLY` 打开。该只读入口没有给 STM32 发送许可、速度、急停或解锁的路径。
- 连续三圈有效测距才恢复方向判断，雷达数据到采集时刻的年龄达到 240 ms 或测距覆盖不足时撤销判断。显示分区的 15 cm 和 30 cm 与方向算法的动态距离阈值不同。
- 可在本命令末尾加 `--keys`，将焦点切回终端。W/S/A/D 选择前后左右，Q/E/Z/C 选择斜向，J/L 检查旋转，M 检查混合输入。每次按键后保留所选方向，空格回中。`BLOCK` 后障碍移走会显示 `RECENTER`，需要按空格再选方向。`FOLLOW` 仅代表模拟放行，键盘不控制车轮。
- 确认完成后程序自动退出，或在终端按 Ctrl+C。`.run/observe_*/summary.json` 中的 `check_ok` 只描述雷达与显示，`joint_ok` 还要求锁定反馈新鲜、无坏帧、至少十圈且至少八成扫描能同时获得有效方向判断及轮速。`joint_ok` 不能验证真车制动。逐圈结果见同目录 `ranges.jsonl`。

### N10P 驱动副本

[驱动修补文件](patches/lslidar-n10p.patch)适用于本机 `lslidar_driver` 1.2.0 的单圈 N10_P 分支。原驱动在接近 0° 时可能把点写到数组末尾之外，解包跳过无效数据时还会提前释放属于调用者的缓冲区。修补版同时保护一圈数据与计数的交接，避免将不完整网络包当成有效整包。原驱动使用 GPL-3.0-or-later，补丁沿用原许可。

观察程序优先使用 `.runtime/n10p/lslidar_driver_node`。如果没有项目私有副本，则使用 ROS 工作区内的驱动。确认安装路径请看启动时打印的“雷达驱动”。可通过以下方式在独立目录编译，保留原 `lidar_ws`。源文件哈希不匹配时需先核对上游版本。只复制补丁和源码，不在 Git 中保存可执行文件。

```bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/Desktop/lidar_ws/install/local_setup.bash"
work="$(mktemp -d)"
cp -a "$HOME/Desktop/lidar_ws/src/lslidar_driver" "$work/src"
echo "7aee622624140f25b354f5780146bfc20b74ed13dd56abe65b17909efa962f44  $work/src/src/lslidar_driver.cc" | sha256sum -c -
patch --batch --forward -d "$work/src" -p1 < patches/lslidar-n10p.patch
cmake -S "$work/src" -B "$work/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$work/build" --parallel 1 --target lslidar_driver_node
install -D -m 755 "$work/build/lslidar_driver_node" .runtime/n10p/lslidar_driver_node
```

## 程序入口

| 路径 | 用途 |
| --- | --- |
| [hardware/rf4_ros_bridge.py](hardware/rf4_ros_bridge.py) | ROS 2 串口桥。默认只读，使用 115200 8N1。发布 `/odom_raw` 和有效样本对应的 `/imu/data_raw`。 |
| [hardware/rf4_uart.py](hardware/rf4_uart.py) | 36 字节反馈帧解析、串口独占、指令封装与急停确认。保留板端通信逻辑，移除了手动试车命令行。 |
| [passive/observe.py](passive/observe.py) | 驱动管理、静态 TF、雷达、近距判断与 RViz 显示。默认不打开底盘串口，使用 --shadow 或 --keys 时只读。 |
| [hardware/camera.launch.py](hardware/camera.launch.py) | 默认关闭。支持普通 USB 免驱相机及 Astra Pro，分别依赖 OpenCV 与 cv_bridge，或 astra_camera。 |
| [hardware/laser_tf.launch.py](hardware/laser_tf.launch.py) | 在没有车体模型发布 TF 时，单独发布雷达静态变换。 |
| [scripts/run_yolo.sh](scripts/run_yolo.sh) | 调用已有 `lidar_ws` 中的 `yoyo` 检测节点，依赖对应 RKNN 权重、运行库和 RGA。 |
| [direction_permit/](direction_permit/) | 方向几何、协议和独立的锁定回执入口。主线被动观察脚本保持只读。 |

串口桥的 `enable_motion` 默认值为 `false`。保留了原板端显式开启控制时的速度通道。这个通道与方向许可模块相互独立，当前不会经过雷达判断。请保持默认只读设置。

## 与板端工作目录的对应关系

仓库从 `ikun_gogogo` 中提取主程序。雷达公共函数从检查入口拆到 `passive/lidar_runtime.py`，驱动读取本目录的配置副本。串口公共函数从旧命令行入口拆到 `hardware/rf4_uart.py`。YOLO 启动入口只保留板端模式。仿真、测试脚本、生成文件、采集记录、备份和模型权重不随源码发布。
