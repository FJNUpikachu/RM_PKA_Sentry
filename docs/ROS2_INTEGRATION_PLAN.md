# 哨兵主控与独立视觉集成方案

建议让 ROS 2 的 `rm_serial_driver` 继续独占下位机串口，让 `pka_vision_27` 保持纯 C++ 进程，再用一个独立的 ROS 2 桥接节点接收视觉观测。同机部署优先用 Unix Domain Socket。第一阶段先接入观测、底盘和只读状态，使用录像与仿真联调。视觉观测话题只供记录、可视化和仿真消费者使用。实机瞄准与触发命令的转发不在本方案范围内。

本次读取的是 WSL 内的 `/home/whiteink/RM_PKA_Sentry_2027` 和 `/home/whiteink/RM_PKA_Vision_2027/pka_vision_27`。视觉仓库检视时的 HEAD 为 `103c960`，近期提交涉及视觉任务集成与哨兵适配。当前入口和仿真相关文件含已有未提交改动，本文以工作树为准。主控工作空间根目录没有 Git 元数据。结论来自静态阅读，未运行构建、测试或打开设备。

## 1. 现有架构与数据流

| 项目与模块 | 当前职责 |
|---|---|
| 主控 `pb2025_nav_bringup` | ROS 2 Humble / colcon。实机入口启动 Livox、导航用的机器人描述和 Nav2；其中串口节点虽有定义，加入 launch 的语句已注释。 |
| 主控 `rm_bringup` | 入口直接声明并使用云台机器人描述、相机组件、`armor_detector`、`armor_solver`、`rclcpp_components` 和独立的 `serial_container`。其中相机按配置选 Hik 或 Dahua。 |
| 主控 `rm_serial_driver` 与 `rm_interfaces` | `UARTNode` 持有串口，定时收发并管理重连。ROS 消息与下位机字节帧分别由接口包和驱动协议层定义。 |
| 视觉 `src/`、`io/`、`modules/`、`tasks/` | CMake / C++23，使用 yaml-cpp、OpenCV 和相机 SDK。入口组装相机、检测、PnP、EKF 和任务层；`io/` 提供相机与串口，`modules/` 提供算法和数据类型，`tasks/` 编排任务。当前 CMake 定义了 `infantry` 和 `auto_aim_replay`，没有独立的哨兵可执行入口。 |

```mermaid
flowchart LR
    A["Livox / 定位 / Nav2"] --> B["controller_server"]
    B -->|"cmd_vel_controller"| C["velocity_smoother"]
    C -->|"cmd_vel_nav2_result"| D["fake_vel_transform"]
    D -->|"cmd_vel"| E["rm_serial_driver"]
    F["旧相机 → armor_detector → armor_solver"] --> E
    E <-->|"Sentry 串口帧"| G["下位机"]
    E --> H["serial/receive、状态话题和 TF"]
    I["新视觉 infantry：相机 → 检测 → 位姿解算 → 跟踪"] --> J["视觉任务层"]
    J --> K["io::Gimbal → io::Serial"]
    K -.->|"配置启用时访问设备，实机固件匹配待验证"| G
```

目前若直接停掉旧 `bringup.launch.py`，串口容器和云台机器人描述也会随它停止。反过来，主控参数和视觉的 `configs/example.yaml` 都指向 `/dev/ttyACM0`、115200，且该视觉示例配置启用了串口。同时启用时，即便两个进程都能打开设备，它们也会竞争读取同一个字节流，并各自安排发送。源码证据见 [主控 bringup](/home/whiteink/RM_PKA_Sentry_2027/src/rm_bringup/launch/bringup.launch.py:135)、[导航实机入口](/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/launch/rm_sentry_reality_launch.py:295)、[视觉 CMake](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/CMakeLists.txt:36)、[视觉入口](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/src/infantry.cpp:434)、[视觉示例配置](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/configs/example.yaml:118)。

## 2. 串口协议与接口差异

| 项目 | 已核实的接口与行为 |
|---|---|
| 主控发送 | 哨兵模式下订阅 `cmd_vel`（`geometry_msgs/msg/Twist`），缓存 `linear.x/y`、`angular.z`。前两项乘 `cmd_vel_linear_scale`，当前 YAML 为 1.0。驱动也有旧视觉输入，统一组帧，配置每 10 ms 发送一次。哨兵协议上、下行均为 32 字节，底盘速度以小端 float32 编码。 |
| 主控接收 | 每 10 ms 检查接收数据，按有效帧发布 `serial/receive`（`rm_interfaces/msg/SentrySerialReceiveData`）、比赛及机器人状态，并广播 `base_link → gimbal_odom → gimbal_link`。10 ms 是轮询间隔，实际话题速率取决于固件。接收实现检查长度和帧头尾，消息注释提到校验字段，固件约定需另行核实。 |
| 视觉发送与接收 | `infantry.cpp` 的独立线程调用 `io::Gimbal::send(VisionCommand)`。默认 `pka_v2` 分支经编码后调用 `Serial::writeAll()`，报文分别为上位机发 38 字节、收 46 字节。兼容分支使用 `Serial::send(SerialCommand)`，固定 16 字节。接收转为 `GimbalState`，包括在线状态、姿态和时间信息，并通过 `state()/stateAt()` 提供最新和历史状态。 |

相同设备和波特率只说明串行链路参数一致。三种协议的帧长和语义各自独立，桥应传业务观测与只读状态，字节编解码由各自边界管理。另一个实际依赖是，当前视觉入口会按图像时间查 `stateAt()`。关掉 `serial.enabled` 可以关闭视觉的串口 I/O，但正式替换仍需为依赖姿态的视觉流程提供独立状态源。检测层观测可先单独接出。来源见 [主控参数](/home/whiteink/RM_PKA_Sentry_2027/src/rm_bringup/config/node_params/serial_driver_params.yaml)、[主控发送与接收逻辑](/home/whiteink/RM_PKA_Sentry_2027/src/rm_hardware_driver/rm_serial_driver/src/uart_node_tool.cpp:307)、[哨兵编解码](/home/whiteink/RM_PKA_Sentry_2027/src/rm_hardware_driver/rm_serial_driver/src/protocol/sentry_protocol.cpp)、[视觉 I/O 数据类型](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/io/gimbal/include/gimbal/gimbal.hpp:100)、[视觉发送实现](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/io/gimbal/src/gimbal.cpp:214)。

姿态单位存在一处应先核实的差异。`SentrySerialReceiveData.msg` 将 `chassis_imu_yaw_offset` 注释为弧度，但 TF 广播端对它乘 `π/180`。串口接收消息的时间戳来自主机 ROS 时间加偏移，视觉实机相机用主机单调时钟标记取图。以固件定义、静态角度夹具和时间戳样本确认语义后，再接通只读姿态输入。来源见 [接收消息定义](/home/whiteink/RM_PKA_Sentry_2027/src/rm_interfaces/msg/SentrySerialReceiveData.msg)、[TF 广播实现](/home/whiteink/RM_PKA_Sentry_2027/src/rm_hardware_driver/rm_serial_driver/src/uart_node.cpp:307)、[Hik 采集时间](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/io/hik/src/hik_camera.cpp:47)。

## 3. 方案对比

| 方案 | 延迟 | 改动量 | 稳定性与适用场景 |
|---|---|---|---|
| **A. 独立视觉进程 + Unix Socket + ROS 2 桥** | 多一次本机 IPC 和调度。只传观测和状态，需在目标机测尾延迟。 | 中。增加视觉 IPC 边界、桥节点和启动配置，沿用现有串口驱动。 | 视觉崩溃或重启时，导航与串口进程可继续运行。同机部署首选。 |
| B. 独立视觉程序增加可选 ROS 2 外壳 | 省掉 Socket，仍有 ROS 2 消息和调度开销。 | 中到高。维护纯 C++ 与 ROS 2 两套构建入口，处理 C++23、SDK 与 Humble 构建环境。 | 进程仍能独立重启。适用于长期接受 ROS 2 构建依赖的部署。 |
| C. 视觉算法编成库，链接到独立 ROS 2 视觉节点 | 算法输出可在进程内传递，路径短，收益需实测。 | 高。需从 `infantry` 拆出设备、算法生命周期和稳定库接口。 | 适合后续要统一 ROS 2 组件管理的场景。相机 SDK 或算法异常会影响其所在节点。 |

```mermaid
flowchart LR
    subgraph V["纯 C++ 进程"]
        D["相机 / 录像 → 检测"]
        S["只读姿态输入"]
    end
    subgraph R["ROS 2 主控"]
        B["vision_bridge"]
        OBS["观测 Topic → RViz / 记录 / 仿真"]
        N["Nav2 → cmd_vel"]
        U["rm_serial_driver"]
    end
    D -->|"Unix Socket · 每帧一条"| B
    B --> OBS
    U -.->|"只读状态 · 单位和时钟待验证"| B
    B -.->|"可选 · 通过验证后接入"| S
    N --> U
    U <-->|"唯一串口连接"| M["下位机 / 测试替身"]
```

## 4. 推荐接口

话题名按相对名称配置，表中为默认空命名空间下的解析结果。底盘导航与串口驱动必须解析到同一个 `cmd_vel`。新消息名和频率是设计提案，表中注明了已有接口。

| Topic 与类型 | 流向和字段 | 频率和 QoS |
|---|---|---|
| `/vision/observations` · `rm_interfaces/msg/VisionObservations`（拟新增） | 桥 → 记录、可视化、仿真。每条包含 `Header`、`uint64 frame_seq`、`VisionDetection[] detections`。每项包含 `float32 center_x_px`、`float32 center_y_px`、`float32 confidence`。中心取两条灯条 `center` 的像素中点，置信度复制 `Armor::confidence`，空数组表示该帧无观测。 | 每个处理完成的图像至多一条。首轮回放限 30 Hz，实测后调整。Best Effort、Volatile、Keep Last 1。 |
| `/cmd_vel` · `geometry_msgs/msg/Twist`（已有） | `fake_vel_transform` → `rm_serial_driver`。底盘运动映射见第 2 节。 | Nav2 实机平滑器配置 30 Hz，最终发布频率实测。串口订阅使用 SensorDataQoS，串口发送定时器独立运行。 |
| `/serial/receive` · `rm_interfaces/msg/SentrySerialReceiveData`（已有） | 驱动 → 桥。可选的只读状态只提取 `roll/pitch/yaw` 和来源时间，统一成弧度并附有效性标记。缺失或未核实的遥测保留为未知。 | 按有效接收帧发布，配置轮询 100 Hz。桥用兼容的 `SensorDataQoS` 订阅。 |
| `/diagnostics` · `diagnostic_msgs/msg/DiagnosticArray`（拟由桥发布） | 桥 → 日志与监控。报告连接状态、丢帧、解析失败、过期数据和延迟分位数。 | 1 Hz 起步，Reliable、Volatile、Keep Last 10。 |

- **IPC** 使用 Linux 文件系统路径型 `AF_UNIX / SOCK_SEQPACKET`，套接字放在服务用户可访问的运行时目录。协议首版用有大小限制的 UTF-8 JSON，一包一消息。每包带 `version`、`kind`、`session_id`、`seq`、`sample_mono_ns`。视觉用非阻塞写，拥塞时保留最新样本，断线后重连时建立新会话。接收端拒绝超长、截断、乱序或版本未知的包。 [Linux unix(7)](https://man7.org/linux/man-pages/man7/unix.7.html)
- **时间与坐标** 使用同一主机的 `CLOCK_MONOTONIC` 计算数据年龄与超时。实机 ROS 时间戳由桥用同机时钟对采样时间换算，并记录时钟来源。仿真和录像采用场景或回放时间，重置时清空缓存。图像观测的 `frame_id` 填对应相机光学坐标系，像素按原始图像坐标表达。若检测前裁剪或缩放，先映射回原图。
- **失效语义** 用空观测标记当帧未检出，用诊断状态标记掉线或过期。初始联调可用 200 ms 判断观测过期，再按回放实测结果调整。重连和时钟重置后丢弃旧会话缓存。ROS 2 两端需使用兼容的 QoS。 [ROS 2 Humble QoS 文档源码](https://github.com/ros2/ros2_documentation/blob/humble/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)

字段来源见 [Armor 数据类型](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/modules/types/include/types/armor.hpp:12)、[LightBar 数据类型](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/modules/types/include/types/lightbar.hpp:20)、[实机 Nav2 参数](/home/whiteink/RM_PKA_Sentry_2027/src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml:703)。

## 5. 后续接入与验证

1. **先拆启动职责。** 以现有 `bringup.launch.py` 为模板，将 `serial_container` 和仍需要的机器人描述归入主控启动。为旧视觉与新视觉各保留可切换的启动路径，同一轮启动只启用一个相机所有者和一个串口所有者。核查 TF 的相同子坐标系只有一个发布源。
2. **先验证检测观测，再接状态。** 从 `infantry.cpp` 的 `detector.detect(image)` 后接出观测。独立视觉集成入口使用禁用串口的运行配置，同时保留录像回放路径。桥节点与消息分别放入主控独立 ament 包和现有 `rm_interfaces`。在确认固件字段、单位和时间域之后，为纯 C++ 视觉引入只读姿态输入与历史采样接口。
3. **分别验证两条链路。** 先用录像或合成帧检验检测数量、中心像素、空帧、会话重连和过期剔除。再用伪终端或模拟下位机检验底盘速度映射、串口唯一占用、状态发布和 TF。现有 `test_serial_protocol`、`test_gimbal_protocol`、`test_gimbal_clock` 可作为视觉协议及时间行为的回归起点。主控 `serial_mode=0` 可验证 mock 状态与 TF，但该模式跳过真实指令订阅；`serial_mode=2` 会向实际设备写出测试数据。
4. **以性能和故障隔离验收。** 对比接入前后的 `cmd_vel` 频率、串口定时器间隔、桥接端 P50/P95/P99 延迟和丢帧数。分别停止视觉与桥接进程，验证底盘链、状态与 TF 仍可运行，恢复后只收到新会话数据。现行底盘发送函数使用缓存值，底盘话题断更后清零的责任及超时值应与固件一起确认。现有 Gazebo 导航仿真与视觉 `rm_aim_sim` 是不同入口，联合测试先用录制输入或模拟桥，仿真通道直连另行验证。

后续改动参考 [视觉检测调用点](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/src/infantry.cpp:539)、[视觉测试注册](/home/whiteink/RM_PKA_Vision_2027/pka_vision_27/CMakeLists.txt:114)、[主控模式与定时器](/home/whiteink/RM_PKA_Sentry_2027/src/rm_hardware_driver/rm_serial_driver/src/uart_node.cpp:188)、[现有导航仿真入口](/home/whiteink/RM_PKA_Sentry_2027/sim_nav.sh:45)。
