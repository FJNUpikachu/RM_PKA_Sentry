[README待完善]
# Pikachu战队2026 Vision Project

 本项目为福建师范大学Pikachu战队2026赛季视觉主项目框架。
 本仓库存放2026赛季**哨兵**算法代码，包括自瞄与导航部分。

## 一、项目结构

```
.
│
├── rm_bringup (启动及参数文件)
│
├── rm_robot_description (机器人urdf文件，坐标系的定义)
│
├── rm_interfaces (自定义msg、srv)
│
├── rm_hardware_driver
│   │
│   ├── rm_camera_driver (相机驱动)（大华新相机包）
│   │
│   ├── rm_hik_camera_driver (相机驱动)（新相机包）
│   │
│   └── rm_serial_driver (串口驱动)
│
├── rm_auto_aim (自瞄算法)
│   │
│   ├── armor_detector
│   │
│   └── armor_solver
│
├── rm_sentry_nav (导航包)
│
├── rm_utils (工具包) 
│
└── rm_upstart (自启动配置)
```

## 二、环境配置

### Ubuntu 22.04

### 相机驱动

#### 海康相机SDK
海康相机免驱，可不用安装

保证该包内包含海康SDK即可。

*注：新PC第一次连接相机使用前要下一遍海康MVK。原因未知。

#### 大华相机驱动（待补充）
!大华相机必须安装相机驱动!
*注：大华相机驱动安装过程麻烦，若明确不使用大华相机则可选择性安装。

内核版本：5.11.0及以下
编译器版本：gcc 11及以下

*若执行过鱼香肉丝ros安装，gcc版本已经为11，故只需要降低内核版本*

##### 降内核安装后升回
由于Ubuntu 22.04内核版本为6.5.0，需要导入Ubuntu20.04 focal仓库源下载5.11.0版内核

**参考链接**[https://blog.csdn.net/qq_62368277/article/details/134273919?ops_request_misc=&request_id=&biz_id=102&utm_term=ubuntu%E9%99%8D%E4%BD%8E%E4%BD%BF%E7%94%A8%E7%9A%84%E5%86%85%E6%A0%B8%E5%88%B0%E6%8C%87%E5%AE%9A%E7%9A%84%E7%89%88%E6%9C%AC&utm_medium=distribute.pc_search_result.none-task-blog-2~all~sobaiduweb~default-0-134273919.142^v102^pc_search_result_base2&spm=1018.2226.3001.4187](ubuntu降低使用的内核到指定的版本)

(1)先清理一遍原先的源：鱼香肉丝ros一键操作即可

(2)加入ubuntu focal仓库
  ```bash
  sudo nano /etc/apt/sources.list
  ```
  将以下内容加到后面
  ```txt
   deb http://archive.ubuntu.com/ubuntu/ focal main restricted universe multiverse
   deb http://archive.ubuntu.com/ubuntu/ focal-updates main restricted universe multiverse
   deb http://archive.ubuntu.com/ubuntu/ focal-security main restricted universe multiverse
  ```

(3)bash内操作
  ```bash
  apt-cache search linux| grep 5.11
  ```
  此时能够搜索到5.11.0-xx的内核版本
  ```bash
  sudo apt-get install linux-headers-5.11.0-44-generic linux-image-5.11.0-44-generic
  # 查看安装的内核版本
  dpkg --get-selections | grep linux-image
  # 以下两个是扩展，不一定成功，有网卡依赖不兼容问题
  # 反正降内核安装完就升回来了可以不管它
  sudo apt-get install linux-tools-5.11.0-44-generic
  sudo apt-get install linux-modules-extra-5.11.0-44-generic
  # 再次查看安装的内核版本
  dpkg --get-selections  | grep linux
  # 一定要更新一遍！
  sudo update-grub
  ```
  
(4)开机重启 按Esc Shift等进入grub界面 指定进入的内核

  ```bash
  # 查看内核版本，出现5.11即成功
  uname -r
  ```

(5)战队仓库**RM_PKA_Camera**内有大华驱动，下载后解压，然后执行
  ```bash
  chmod +x MVviewer_Ver2.3.1_Linux_x86_Build20210926.run 
  sudo ./MVviewer_Ver2.3.1_Linux_x86_Build20210926.run
  ```

(6)安装好后再次重启，在grub界面把内核版本换回来，后建议使用鱼香肉丝ros再次清理源。

##### 编译器版本
建议先运行ros2一键安装，其gcc版本即11。

### ROS2 humble + OpenCV

*注：鱼香肉丝一键安装ros内有包含opencv 4.5.0，故无需自行安装opencv。
  ```bash
  wget http://fishros.com/install -O fishros && . fishros
  ```
安装时注意换源。
如此前安装过大华相机驱动，此时也可把旧源一起清理掉。

### fmt库
  ```bash
  sudo apt install libfmt-dev
  ```

**以下为各数学库，请务必！按顺序安装**
**注：安装环境时请搞清楚各个库之间的相互依赖关系，请按顺序安装，如Ceres库作为Sophus的库依赖，而Sophus库则作为G2O库的依赖!**
**注意这些库都不能直接git clone项目，必须下载release中的文件，否则会导致make install时找不到版本头文件。**

### Ceres库
  
#### 安装相关依赖

   ```bash
   sudo apt-get install liblapack-dev libsuitesparse-dev libcxsparse3 libgflags-dev libgoogle-glog-dev libgtest-dev
   ```

   **通过包管理器安装的依赖仍有不全，需补充下载abseil-cpp和googletest库**
   
#### googletest库

   ```bash
   wget https://github.com/google/googletest/releases/download/v1.16.0/googletest-1.16.0.tar.gz
   tar -xzvf googletest-1.16.0.tar.gz
   cd googletest-1.16.0
   mkdir build && cd build 
   cmake ..
   make -j1
   sudo make install
   ```

#### abseil-cpp库

   ```bash
   wget https://github.com/abseil/abseil-cpp/releases/download/20250127.1/abseil-cpp-20250127.1.tar.gz
   tar -xzvf abseil-cpp-20250127.1.tar.gz
   cd abseil-cpp-20250127.1
   mkdir build && cd build 
   cmake ..
   make -j1
   sudo make install
   ```
   
#### Cere源码编译
   ```bash
   wget https://github.com/ceres-solver/ceres-solver/archive/refs/tags/2.2.0.tar.gz
   tar -xzvf 2.2.0.tar.gz
   cd 2.2.0/ceres-solver-2.2.0
   mkdir build && cd build 
   cmake ..
   make -j1
   sudo make install
   ```

#### Cere apt下载
**由于源码编译后colcon build找不到cere，故还需apt一遍**

   ```bash
   sudo apt install libceres-dev
   ```

#### Sophus库
  
   **注：git下来的Sophus库的CMakeLists.txt中的cmake_minimum_required(VERSION xx.xx)的版本要求可能会高于系统的版本，将xx.xx改成符合系统的版本即可**
   
   ```bash
   wget https://github.com/strasdat/Sophus/archive/refs/tags/1.24.6.tar.gz
   tar -xzvf 1.24.6.tar.gz
   cd 1.24.6/Sophus-1.24.6
   mkdir build && cd build
   cmake ..
   make -j1
   sudo make install
   ```

#### G2O库
    
##### 安装依赖
   ```bash
   sudo apt install libeigen3-dev libspdlog-dev libsuitesparse-dev qtdeclarative5-dev qt5-qmake libqglviewer-dev-qt5
   ```

##### 源码编译
   ```bash
   wget https://github.com/RainerKuemmerle/g2o/archive/refs/tags/20241228_git.tar.gz
   tar -xzvf 20241228_git.tar.gz
   cd 20241228_git/g2o-20241228_git
   mkdir build && cd build
   cmake ..
   make -j1
   sudo make install
   ```

#### OpenVINO (神经网络识别)
  
   参考[OpenVINO官方文档](https://docs.openvino.ai/2025/index.html)

   ```bash
   wget https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB
   sudo apt-key add GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB
   echo "deb https://apt.repos.intel.com/openvino ubuntu22 main" | sudo tee /etc/apt/sources.list.d/intel-openvino.list
   sudo apt update
   apt-cache search openvino
   sudo apt install openvino-2025.4.0
   ```

**本文档中可能有缺漏，如有，可以用`rosdep`安装剩下依赖**

```bash
rosdep install --from-paths src --ignore-src -r -y
```

**注：在进行完本指令之后，如果直接编译运行会出现serial库的一些问题，需再执行一句指令便可成功编译和运行**

```bash
sudo apt remove libasio-dev
```

#### 导航相关

- Install [small_icp](https://github.com/koide3/small_gicp):

  ```bash
  sudo apt install -y libeigen3-dev libomp-dev
  
  git clone https://github.com/koide3/small_gicp.git
  cd small_gicp
  mkdir build && cd build
  cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
  sudo make install
  ```

- Install [ndt_omp](https://github.com/koide3/ndt_omp.git):

  ```bash
  sudo apt install -y libeigen3-dev libomp-dev
  
  git clone https://github.com/koide3/ndt_omp.git
  cd small_gicp
  mkdir build && cd build
  cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
  sudo make install
  ```

   ```bash
   sudo apt install ros-humble-perception-pcl \
            ros-humble-pcl-msgs \
            ros-humble-vision-opencv \
            ros-humble-xacro
   sudo apt install libpcap-dev
   sudo add-apt-repository ppa:borglab/gtsam-release-4.1
   sudo apt install libgtsam-dev libgtsam-unstable-dev
   sudo apt-get install libgeographic-dev
   sudo apt install ros-humble-nav2-*
   ```

   ```bash
   rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
   ```

   * 注：如有其他依赖未安装，请在编译时按实际情况操作。

## 三、编译与运行

**修改rm_bringup/config/launch_params.yaml，选择需要启动的功能，将serial模式设置成虚拟下位机（不懂看注释！），相机模式设置成相机模式，其他不动即可，成功编译运行会出现no camera是正常的！**

```bash
# 编译
rm -rf build install log
colcon build --symlink-install --parallel-workers 2 
#本仓库包含的功能包过多，建议限制同时编译的线程数
# 手动运行
source install/setup.bash
ros2 launch rm_bringup bringup.launch.py
```

* 注：可直接运行`build_vision.sh`，包含编译和自瞄部分的启动
导航部分的启动请使用`build_nav.sh`

**测试是否启动成功**
```bash
ros2 topic list
# 正常时会出现很多条，如果话题数量很少则说明未启动成功
# armor_detector/...
# armor_solver/...
# ...
```

## 四、开机自启动

* 注：自启动仅自瞄，导航上场前手动开启

- 编译程序后，进入rm_upstart文件夹

```bash
cd RM_PKA_...(对应文件夹)
cd rm_upstart
```

- 修改**rm_watch_dog.sh**中的`NAMESPACE`（ros命名空间）、`NODE_NAMES`（需要看门狗监控的节点）和`WORKING_DIR` （代码路径）

- 注册服务
  
```bash
cd rm_upstart
sudo chmod +x ./register_service.sh
sudo ./register_service.sh

# 正常时有如下输出
# Creating systemd service file at /etc/systemd/system/rm.service...
# Reloading systemd daemon...
# Enabling service rm.service...
# Starting service rm.service...
# Service rm.service has been registered and started.
```

- 查看程序状态

```bash
systemctl status rm
```

- 查看终端输出
```
查看screen.output或~/fyt2024-log下的日志
```

- 开启服务
```bash
systemctl start rm
```

- 开启自启动
```bash
systemctl enable rm
```
**注：建议此时重启pc进行测试**
```bash
# 重新启动
sudo reboot
# 关闭系统
sudo poweroff
```

- 关闭程序

```bash
systemctl stop rm
```

- 取消自启动

```bash
systemctl disable rm
```

## 五、调车步骤

### rviz2

```bash
rviz2
```
->订阅result_image话题


### foxglove

#### 安装
在官网安装foxgolve客户端
先安装foxglove的ros2依赖
```bash
sudo apt update
sudo apt install ros-humble-foxglove-bridge
```

#### 调试
在PKA自瞄包下先启动，然后在同目录下再开一个终端

```bash
source install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

此时打开foxglove：打开连接（不要选ros2那个选项！）->ws://localhost:xxxx（会自动填好）

> 获取hostname

```bash
# 获取ip地址
hostname -i
# 禁用防火墙
sudo ufw disable
```
ws://ip地址:xxxx
->点击topic可看到各类话题即为成功

## TF树关系查看
```bash
ros2 run rqt_tf_tree rqt_tf_tree
```

## 将代码上传github
```bash
git clone https://github.com/FJNUpikachu/RM_PKA_Sentry.git
git add .
git commit -m "更新了一些看代码的文档"
git push origin 2027
```
```bash
git checkout -b instability
git push origin instability
```

## 维护者及开源许可证
待更新

## 致谢
待更新

ros2 run camera_calibration cameracalibrator --size 7x10 --square 0.022 image:=/image_raw

ros2 topic echo /nav_waypoint_id

# RM 哨兵导航 —— 使用说明

本工作区（`202610_Provincial_Competition`）里**所有与导航、导航仿真相关的包都放在 `src/rm_sentry_nav/` 下**，
其他目录（`rm_auto_aim/`、`rm_hardware_driver/`、`rm_utils/`、`rm_interfaces/` …）属于自瞄/硬件/公共库，与导航启动无关。

```
src/
├── rm_sentry_nav/                 # ★ 导航 + 导航仿真（本说明涉及的全部内容）
│   ├── pb2025_nav_bringup/        #   启动文件与参数（仿真/实车两套 config、map、pcd、rviz）
│   ├── rmu_gazebo_simulator/      #   仿真器（Ignition Gazebo 世界 + 机器人 spawn）
│   ├── pb2025_robot_description/  #   机器人 URDF/SDF（仿真模型来源）
│   ├── rmoss_interfaces/          #   仿真相关消息
│   ├── rmoss_core/                #   rmoss_base / rmoss_cam / rmoss_util …
│   ├── rmoss_gazebo/              #   rmoss_gz_base / rmoss_gz_bridge / rmoss_gz_plugins …
│   ├── rmoss_gz_resources/        #   场地/模块模型资源
│   ├── sdformat_tools/            #   SDF ↔ URDF 工具
│   ├── point_lio/                 #   激光里程计
│   ├── small_gicp_relocalization/ #   先验点云重定位
│   ├── loam_interface/            #   lidar_odom → odom 坐标变换
│   ├── sensor_scan_generation/    #   发布 odometry 与 odom→chassis
│   ├── terrain_analysis/          #   近处地形分析（terrain_map）
│   ├── terrain_analysis_ext/      #   远处地形分析（terrain_map_ext）
│   ├── fake_vel_transform/        #   虚拟 gimbal_yaw_fake 坐标系
│   ├── pb_omni_pid_pursuit_controller/  # 路径跟踪控制器
│   ├── pb_nav2_plugins/           #   自定义 costmap 层 / behavior
│   ├── rm_behavior_tree/          #   行为树插件
│   ├── BehaviorTree.ROS2/         #   behaviortree_ros2 / btcpp_ros2_interfaces
│   ├── pointcloud_to_laserscan/   #   点云转 LaserScan（SLAM 模式用）
│   ├── goal_approach_controller/  #   接近目标点控制器
│   ├── pb_teleop_twist_joy/       #   手柄遥控
│   ├── livox_ros_driver2/         #   实车 Livox 雷达驱动
│   ├── ign_sim_pointcloud_tool/   #   仿真点云 → velodyne 格式（给 point_lio）
│   └── pb2025_sentry_nav/         #   功能包描述
└── rm_auto_aim/ rm_bringup/ rm_hardware_driver/ rm_interfaces/ rm_robot_description/ rm_utils/ rm_upstart/
```

---

## 一、编译

```bash
# 方式 A：一键脚本（编译整个工作区，最后会启动实车 bringup）
bash build_vision.sh

# 方式 B：只编译、不启动任何节点（导航开发常用）
cd ~/202610_Provincial_Competition
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 2
```

> `--symlink-install` 会把 `launch/`、`config/*.yaml`、`map/`、`rviz/` 等以符号链接方式装到 `install/`，
> **所以改 launch、改 yaml 参数都不需要重新编译**，重启对应的 launch 即可生效。

---

## 二、仿真模式

> 仿真需要**两个终端**：一个跑 Gazebo 世界，一个跑导航栈。顺序不能颠倒。

### 2.1 仿真 + 导航（最常用）

```bash
# 终端 1：启动 Gazebo 仿真世界（脚本会自动让仿真开始步进）
LIBGL_ALWAYS_SOFTWARE=1 bash run_sim.sh
#   等到出现： [run_sim] 已自动开始仿真（等价于点 Gazebo 左下角橙红色「启动」按钮）

# 终端 2：启动导航栈
bash sim_nav.sh
```

**先确认仿真数据在流**（终端 2 里执行，没有数据就先别起导航）：

```bash
ros2 topic hz /red_standard_robot1/livox/lidar     # ≈20 Hz
ros2 topic hz /red_standard_robot1/livox/imu       # ≈200 Hz
```

导航起来后（`point_lio` 需要几秒收 IMU 完成初始化）再验证：

```bash
ros2 topic hz /red_standard_robot1/odometry        # 有数据 ⇒ TF 链通
ros2 run tf2_ros tf2_echo odom gimbal_yaw_fake     # 能打印变换
```

然后即可在 rviz 里用 `Nav2 Goal` 发目标点。

**可覆盖的环境变量**（`sim_nav.sh`）：

| 变量 | 默认 | 说明 |
|---|---|---|
| `NAV_WORLD` | `rmuc_2025` | 世界名，同时决定地图与先验点云文件名 |
| `NAV_SLAM` | `False` | 是否启动 SLAM（建图） |

```bash
NAV_WORLD=rmul_2025 bash sim_nav.sh        # 换成 rmul_2025 世界
```

### 2.2 仿真 + 建图（SLAM）

```bash
# 终端 1
bash run_sim.sh

# 终端 2：开启 slam_toolbox
NAV_SLAM=True bash sim_nav.sh

# 保存栅格地图（在跑完之后）
ros2 run nav2_map_server map_saver_cli -f <地图名> --ros-args -r __ns:=/red_standard_robot1
# 保存到 src/rm_sentry_nav/pb2025_nav_bringup/map/simulation/<地图名>.{pgm,yaml}
```

### 2.3 多机仿真

需要 `gz_world.yaml` 里对应的世界配置了多台机器人（例如 `rmul_2024` 有两台）。

```bash
# 终端 1
bash run_sim.sh

# 终端 2
ros2 launch pb2025_nav_bringup rm_multi_sentry_simulation_launch.py \
  world:=rmul_2024 \
  robots:="red_standard_robot1={x: 0.0, y: 0.0, yaw: 0.0}; blue_standard_robot1={x: 5.6, y: 1.4, yaw: 3.14};"
```

### 2.4 直接调 launch（不用脚本）

脚本只是薄封装，等价命令如下：

```bash
bash run_sim.sh   ≡  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
bash sim_nav.sh   ≡  ros2 launch pb2025_nav_bringup rm_sentry_simulation_launch.py world:=rmuc_2025 slam:=False
```

---

## 三、实车模式

> ⚠️ **前置条件**
> - **实车导航（`build_nav.sh`）**：**必须**另开终端先启动自瞄套件
>   （`bash build_vision.sh` 或 `ros2 launch rm_bringup bringup.launch.py`）。
>   原因：云台/底盘 TF 由**下位机经串口上报**（`rm_serial_driver` 的 `tf_broadcaster`），
>   而该节点只在 `rm_bringup` 里启动（导航 launch 里的 serial 节点被注释掉了）；导航下发 `cmd_vel` 也走串口。
> - **实车建图（`build_mapping.sh`）**：**不需要**。`slam_launch.py` 只跑
>   `point_lio` + `pointcloud_to_laserscan` + `slam_toolbox`，不依赖云台 TF。
>   只有想用 `cmd_vel` 遥控底盘时才需要另起自瞄套件（用遥控器/手推则不必）。
>
> ```bash
> # ---- 实车导航（两个终端）----
> bash build_vision.sh     # 终端 1，常驻：相机 + 自瞄 + serial_driver（TF / cmd_vel）
> bash build_nav.sh        # 终端 2
>
> # ---- 实车建图（单终端即可）----
> bash build_mapping.sh
> ```
>
> 数据流与细节见 **3.4 节**。

实车用 `rm_sentry_reality_launch.py`（`use_sim_time=False`、`use_robot_state_pub=True`）。

### 3.1 建图

```bash
bash build_mapping.sh
#   ≡ ros2 launch pb2025_nav_bringup rm_sentry_reality_launch.py \
#       world:=rmul_2026 slam:=True use_composition:=False \
#       use_robot_state_pub:=True use_respawn:=True style:=RMUL33333

# 建图过程中（★ 不要先 Ctrl-C），另开一个终端保存地图：
#   注意：实车 launch 的 namespace 默认为空，所以这里【不需要】 -r __ns:=/red_standard_robot1
ros2 run nav2_map_server map_saver_cli -f src/rm_sentry_nav/pb2025_nav_bringup/map/reality/lab2
```

> - 保存地图**必须在 SLAM 还在运行时**执行：`/map` 是 `slam_toolbox` 发布的，建图终端 Ctrl-C 之后就没了。
> - 会生成 `<地图名>.pgm` 与 `<地图名>.yaml` 两个文件，之后实车导航用 `NAV_WORLD=<地图名> bash build_nav.sh` 加载。
> - 实车建图**不需要**启动自瞄（原因与串口注意事项见 3.4 节）。

### 3.2 导航

```bash
bash build_nav.sh
#   ≡ ... rm_sentry_reality_launch.py world:=rmul_2026 slam:=False ...
```

**可覆盖的环境变量**（`build_nav.sh` / `build_mapping.sh`）：

| 变量 | 默认 | 说明 |
|---|---|---|
| `NAV_WORLD` | `rmul_2026` | 地图/点云名字（实车按名字找 `map/reality/` 与 `pcd/reality/`） |
| `NAV_STYLE` | `RMUL33333` | 启动风格参数，透传给 launch 的 `style` |

### 3.3 只跑视觉（不含导航）

```bash
bash build_vision.sh          # 编译完成后会 ros2 launch rm_bringup bringup.launch.py
```

### 3.4 建图/导航需要启动自瞄吗？

**建图不需要；导航需要。** 建图时两条链路是独立的：

| | 雷达导航链路 | 视觉自瞄链路 |
|---|---|---|
| 启动方式 | `build_mapping.sh` / `build_nav.sh` | `bash build_vision.sh`（末尾 `ros2 launch rm_bringup bringup.launch.py`） |
| 传感器 | Livox mid360（`livox_ros_driver2`，**导航 launch 自带**） | 工业相机（`rm_hik/rm_dahua_camera_driver`） |
| 主要节点 | `point_lio` → `loam_interface` → `slam_toolbox` / Nav2 | `armor_detector` → `armor_solver` |
| TF 来源 | `rm_sentry_reality_launch.py` 内置的两个 `robot_state_publisher` + `sensor_scan_generation` | 同上 |

建图只依赖：雷达点云 → `point_lio` 里程计 → `slam_toolbox`，与相机/自瞄完全无关，所以单独跑
`bash build_mapping.sh` 就够了。

⚠️ **注意串口冲突**：`rm_sentry_reality_launch.py` 与 `rm_bringu作电脑上重连一次 192.168.43.54:4000，然后在 PC 上看结果：p/bringup.launch.py` **各自都会启动
`rm_serial_driver`**，两个进程同时打开同一个 `/dev/ttyUSB*` 会失败。所以建图/导航期间**不要**再启动
`rm_bringup`；确实需要「自瞄 + 导航」同时跑时，得去掉其中一套串口驱动。

> 补充：`build_mapping.sh` / `build_nav.sh` 里传的 `use_robot_state_pub:=True` 在当前
> `rm_sentry_reality_launch.py` 中**已不生效**（相关节点被注释掉了），实车 TF 由该 launch 内置的
> 两个 `robot_state_publisher` 无条件发布。

---

## 四、参数与文件位置

| 内容 | 路径 |
|---|---|
| 仿真参数 | `src/rm_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml` |
| 实车参数 | `src/rm_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml` |
| 栅格地图（仿真） | `.../pb2025_nav_bringup/map/simulation/<world>.{pgm,yaml}` |
| 栅格地图（实车） | `.../pb2025_nav_bringup/map/reality/<world>.{pgm,yaml}` |
| 先验点云（仿真） | `.../pb2025_nav_bringup/pcd/simulation/<world>.pcd` |
| 仿真世界与机器人初始位姿 | `src/rm_sentry_nav/rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml` |
| 仿真桥接话题 | `src/rm_sentry_nav/rmu_gazebo_simulator/rmu_gazebo_simulator/config/ros_gz_bridge.yaml` |
| rviz 配置 | `.../pb2025_nav_bringup/rviz/`（仿真 `12.rviz`、实车 `20260310.rviz`） |

### 换仿真世界

1. 改 `gz_world.yaml` 里的 `world`（可选：`rmul_2024` / `rmuc_2024` / `rmul_2025` / `rmuc_2025`）；
2. 重启 `run_sim.sh`；
3. `sim_nav.sh` 端用同名参数：`NAV_WORLD=<world> bash sim_nav.sh`。

### 常用 launch 参数（`rm_sentry_simulation_launch.py`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `namespace` | `red_standard_robot1` | 机器人命名空间 |
| `world` | `rmuc_2025` | 世界/地图/点云名 |
| `slam` | `False` | 是否启用 SLAM |
| `mapping` | `False` | 建图模式（为 True 时不启动行为树） |
| `use_rviz` | `True` | 是否起 rviz |
| `use_composition` | `True` | 是否用组件容器（`nav2_container`） |
| `params_file` | `config/simulation/nav2_params.yaml` | 参数文件 |
| `use_sim_time` | `True` | 仿真时钟 |

---

## 五、调参速查

### 5.1 膨胀太大（路径绕远、到不了目标点）

改 `config/simulation/nav2_params.yaml`，**两处都要改**（局部 + 全局代价地图）：

| 位置 | 参数 | 当前值 |
|---|---|---|
| `local_costmap…inflation_layer` | `inflation_radius` / `cost_scaling_factor` | `0.7` / `4.0` |
| `global_costmap…inflation_layer` | `inflation_radius` / `cost_scaling_factor` | `0.7` / `4.0` |

- **`inflation_radius`（米）**：障碍物向外膨胀的半径，越小越好穿过窄通道；不要小于 `robot_radius`（同一文件里为 `0.3`）。
- **`cost_scaling_factor`**：代价指数衰减因子，**越大衰减越快、膨胀影响越"软"**（4.0 → 6.0~8.0 即可明显改善）。
- 建议起点：`inflation_radius: 0.5`、`cost_scaling_factor: 6.0`。

改完**不需要重新编译**，重启 `sim_nav.sh` 即可。

### 5.2 其他

- 局部/全局的障碍物来源范围：`intensity_voxel_layer` 段的 `obstacle_max_range`、`raytrace_max_range`。
- 地形分析的地面判定与无数据策略：`terrain_analysis` / `terrain_analysis_ext` 段（`noDataObstacle`、`vehicleHeight`、`disRatioZ` …）。

---

## 六、常见问题

| 现象 | 原因与处理 |
|---|---|
| `sim_nav.sh` 报 `⚠️ 没有检测到运行中的 Gazebo 仿真世界` | 先在另一个终端 `bash run_sim.sh` |
| `point_lio` 无输出、`gimbal_yaw_fake` / `odom` 帧不存在 | 仿真没在跑，或还没等 `point_lio` 收够 IMU（等 10~30 秒） |
| `Couldn't read PCD file: …/pcd/simulation/<world>.pcd` | 该世界的先验点云不存在。上游不把 pcd 放进仓库，需要自行下载放到 `pcd/simulation/<world>.pcd`。缺失时 `small_gicp` 会跳过重定位（导航仍可跑）。当前仓库已有 `lab / rmuc_2024 / rmuc_2025 / rmul_2024 / rmul_2025` 五份 |
| 世界里出现 `red_standard_robot1_0` | `run_sim.sh` 被启动了两次（会多出一套 bridge/TF）。先 Ctrl-C 旧的再重启 |
| Gazebo 一启动就 `Segmentation fault` / `Another item already exists with name: …light_bar_visual` | 已修（`rmoss_gz_plugins` 的灯条插件重建 visual 时重名）；若复现请重新编译 `rmoss_gz_plugins` |
| `symbol lookup error: … libpcl_io … libusb_set_option` | 海康 MVS SDK 自带旧 `libusb` 遮蔽系统库；`run_sim.sh` / `sim_nav.sh` / `build_*.sh` 里已用 `LD_PRELOAD` 处理 |
| `[RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port…` | 上次异常退出的共享内存残留，可 `rm -f /dev/shm/fastrtps_*` 或重启 |
| rviz 里地图/点云显示异常、`GLSL link result: active samplers…` | 本机走软件渲染（OpenGL 3.3）导致，不影响导航本身 |

---

## 七、清理残留（换世界 / 调试卡住时）

```bash
pkill -f "ign gazebo"; pkill -f parameter_bridge; pkill -f robot_state_publisher
pkill -f pointlio_mapping; pkill -f nav2_container; pkill -f rviz2
pkill -f rmua19_robot_base; pkill -f ign_sim_pointcloud_tool
pkill -f terrainAnalysis; pkill -f small_gicp
rm -f /dev/shm/fastrtps_*
```
