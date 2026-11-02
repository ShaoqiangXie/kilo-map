# ROS 2 高度 / 气压传感器驱动

面向所提供协议的 WIT ASCII UART 模块，支持 ROS 2 Humble、Linux。
使用 Python 标准库 `termios` 操作串口，无需安装 pyserial。

## 编译与启动

```bash
source /opt/ros/humble/setup.bash
cd /home/x/workspace/austin_code/kilo_map_ws
colcon build --symlink-install --packages-select height_sensor_driver
source install/setup.bash
ros2 launch height_sensor_driver height_sensor.launch.py
```

默认配置为 `115200` 波特率、8N1，YAML 已填写当前检测到的 CP2102 稳定设备路径
`/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`。
节点直接运行且未加载 YAML 时端口默认 `/dev/ttyUSB0`。先确认端口：

```bash
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyACM*
```

编辑 `src/kilo-map/height_sensor_driver/config/height_sensor.yaml` 中的 `port`，优先使用
`/dev/serial/by-id/...` 的稳定路径。若串口权限不足，可把当前用户加入 `dialout`
组并重新登录：`sudo usermod -aG dialout "$USER"`。

使用自定义 YAML：

```bash
ros2 launch height_sensor_driver height_sensor.launch.py config:=/绝对路径/height_sensor.yaml
# 或直接运行节点
ros2 run height_sensor_driver height_sensor_node --ros-args --params-file /绝对路径/height_sensor.yaml
```

所有 YAML 参数在启动时读取，修改后需重启节点。配置根节点名为 `height_sensor`。

## 话题与高度置零

| 话题 / 服务 | 类型 | 含义 |
| --- | --- | --- |
| `/height_sensor/height` | `std_msgs/msg/Float64` | 模块高度加软件偏移，单位 m |
| `/height_sensor/height_stamped` | `geometry_msgs/msg/PointStamped` | `point.z` 为高度 m，接收时间戳与气压消息完全一致；x/y 不使用 |
| `/height_sensor/pressure` | `sensor_msgs/msg/FluidPressure` | 气压 Pa，包含接收时刻和 frame_id |
| `/height_sensor/raw` | `std_msgs/msg/String` | 有效 ASCII 记录，默认关闭 |
| `/height_sensor/zero_height` | `std_srvs/srv/Trigger` | 请求模块把当前位置的输出高度归零 |

```bash
ros2 topic echo /height_sensor/height
ros2 topic echo /height_sensor/pressure
ros2 topic hz /height_sensor/height
ros2 service call /height_sensor/zero_height std_srvs/srv/Trigger '{}'
```

发布使用 ROS 2 Sensor Data QoS（best effort、volatile）。服务返回 `success: true`
表示指令已加入发送队列；协议截图未给出 ACK，不能据此确认硬件执行成功。
可以观察后续高度是否接近零。硬件置零与 YAML 的 `height_offset_m` 是独立操作。
默认 `zero_on_start: false`；启用后仅在本次进程启动时发送一次，断线重连不再次置零。

## 10 Hz 和串口配置

默认每次连接后发送以下两步，间隔 `command_delay_sec: 0.1` 秒：

1. ASCII `https://www.wit-motion.cn/`，结尾为 `\r\n`（CRLF）。
2. 二进制 HEX `FF AA 09 00 00`，设置模块回传速率为 10 Hz。

每个其他设置指令也会重新执行第一步，保持间隔小于 2 秒。若调度暂停导致
配置窗口超时，驱动重新发送配置入口。文档只提供固定 10 Hz 指令，所以
`output_rate_hz` 只接受 10；`configure_on_connect: false` 可关闭自动设置。

ROS 话题由 `publish_rate_hz: 10.0` 独立控制，每 100 ms 发布一组最新有效测量。
如果一个周期内收到多条数据，只发布最新一条；没有新数据则跳过，避免重复旧值。
气压消息时间戳保留该记录的接收时间。串口输入慢于发布频率时，话题实际频率也会
降低。`poll_interval_sec: 0.01` 是读串口的检查周期，不是传感器采样或发布周期。
可以通过 `ros2 topic hz` 验证话题速率。

当前实物在发送文档的 10 Hz 指令后，串口回传实测仍约 12.2 Hz，因此驱动同时通过
独立发布周期确保 ROS 输出约 10 Hz。没有 ACK 的协议无法确认模块是否接受了频率
设置；ROS 发布频率和模块自身回传频率应分别理解。2026-10-08 实物验收中，排除
启动过渡后，ROS 高度话题实测为 10.000 Hz，消息间隔约 100 ms。

支持的预留操作如下，参数说明也写在 YAML 中：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `baudrate` | 115200 | 模块当前波特率，用于初次打开串口 |
| `target_baudrate` | 0 | 0 保持不变；可设 9600 或 115200 |
| `zero_on_start` | false | 启动时发送 `FF AA 0D 03 00` 硬件置零 |
| `publish_rate_hz` | 10.0 | ROS 话题发布频率上限，Hz |
| `height_offset_m` | 0.0 | 软件高度偏移，单位 m |
| `pressure_unit` | Pa | 模块输出单位，可选 Pa / hPa，ROS 始终输出 Pa |
| `pressure_variance` | 0.0 | Pa²，0 表示未知 |
| `frame_id` | height_sensor_link | 气压消息的坐标系标识 |
| `publish_raw` | false | 是否输出有效原始 ASCII 记录 |
| `reconnect_interval_sec` | 2.0 | 串口异常后的重试周期 |
| `data_timeout_sec` | 2.0 | 无有效测量值时的告警阈值 |

所有话题名称、气压有效范围、配置指令间隔和读取周期均可在 YAML 中修改。
模块气压范围按提供的 300–1100 hPa 配置为 30000–110000 Pa；超范围记录丢弃。
截图的 `Pressure = 101153` 按 Pa 解释，`Height = 14.32` 按米解释。

如果模块目前为 9600、需要改为 115200，设置：

```yaml
baudrate: 9600
target_baudrate: 115200
```

驱动先在当前速率下发送 `FF AA 08 01 00`，随后切换主机速率；改成 9600 则发送
`FF AA 08 00 00`。成功后把 YAML 的 `baudrate` 更新为模块的新速率，并将
`target_baudrate` 恢复为 0，以便下一次进程启动直接使用新速率。由于协议没有
ACK，是否保存到掉电存储以及重上电的速率需要用实物确认；驱动不发送未提供的
保存指令，也不会扫描或猜测波特率。

## 接收格式与故障处理

解析格式：`Pressure = 101153 Height = 14.32`，支持负高度、浮点数、科学计数法、
CR/LF、拆包和连续多条记录。没有行尾时用下一条 `Pressure =` 作为边界，此时
最后一条记录需等待后续边界，避免把分段接收的数值提前发布。
串口噪声和损坏记录丢弃，缓存有长度上限；串口断开时自动重试，并重新发送 10 Hz
配置。长时间无有效记录会发出告警。时间戳为接收时间，因为协议没有传感器时间戳。

模块接口为 UART TTL，应使用匹配其电平的 USB–TTL 转换器，TX/RX 交叉并共地；
根据提供资料，模块供电为 2.1–3.3 V，不使用 RS232 电平。

## 测试

```bash
source /opt/ros/humble/setup.bash
cd /home/x/workspace/austin_code/kilo_map_ws/src/kilo-map/height_sensor_driver
PYTHONPATH="$PWD:$PYTHONPATH" python3 -m unittest discover -s test -v
```

测试包括 ASCII 拆包和异常帧、真实 ROS 2 话题与服务、虚拟串口的两步 HEX 指令、
10 Hz 新数据发布、波特率切换、硬件置零、hPa 转 Pa、断开重连和旧值不重复发布。
虚拟串口能验证主机代码和发送字节，不能验证传感器对指令的实际执行。

## 与 KILO-MAP 联合启动

本副本已集成到 `kilo_map_ws/src/kilo-map/height_sensor_driver`，原驱动工作空间保持独立。

```bash
source /opt/ros/humble/setup.bash
cd /home/x/workspace/austin_code/kilo_map_ws
colcon build --packages-select height_sensor_driver legkilo
source install/setup.bash
ros2 launch legkilo mid360_barometer.launch.py
```

融合使用带时间戳的 `/height_sensor/height_stamped`，原有 Float64 高度话题继续发布。
`PointStamped` 在这里是高度标量的运输格式：只有 `point.z` 表示模块报告的高度，
不是该 frame 中的完整三维坐标；不得把它直接作为 TF 点变换。
接收时间来自串口读到有效记录时的 ROS clock，而不是发布定时器触发时刻。
硬件采样时间和串口之前的延迟未知，可通过 SLAM 的 `barometer_time_offset` 校正。

参数、偏置模型和融合限制见 [气压高度集成说明](../doc/BAROMETER_INTEGRATION_CN.md)。
运行 SLAM 期间不要调用高度置零服务或修改 `height_offset_m`；变更基准后应重启建图。
