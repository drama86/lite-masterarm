# Masterarm

上位机用于主臂 CAN 配置、电机控制、重力补偿和五关节整臂遥操作。笔记本运行上位机和主臂控制，Jetson 通过 SocketCAN 驱动真实从臂。两端使用 Ubuntu 22.04、ROS 2 Humble 和 Fast DDS。

## 构建和启动

`tools/dev.sh build` 会加载 ROS 2 Humble 并调用 `colcon build`。设备名后面的参数会原样传给 `colcon build`。

### 笔记本

#### 安装依赖和配置 CAN

```bash
sudo apt install python3-colcon-common-extensions python3-pip python3-pyqt5 python3-yaml \
  ros-humble-ros-base ros-humble-rmw-fastrtps-cpp
python3 -m pip install --user 'numpy<2' pin
```

主臂支持 CANalyst-II 和 SocketCAN。按实际硬件选择以下配置：

- CANalyst-II USB 适配器。运行 `python3 -m pip install --user canalystii pyusb`，把 [udev 规则](config/99-canalystii.rules) 安装到 `/etc/udev/rules.d/`。重新加载规则并插拔设备。将当前用户加入 `plugdev` 组，再重新登录。
- SocketCAN。运行 `python3 -m pip install --user python-can`，按台架配置接口和波特率。可在启动终端设置 `MASTERARM_CAN_BACKEND=socketcan`、`MASTERARM_SOCKETCAN_INTERFACES=can0,can1`，以及 `MASTERARM_SOCKETCAN_AUTO_CONFIG=0`（使用已经配置好的接口）。

#### 构建 PC 工作区

安装好依赖后，在笔记本的新终端进入仓库根目录，执行：

```bash
./tools/dev.sh build pc
```

这一步构建 `teleop_interfaces` 和 `masterarm_pkg`，并安装到 `ros2_ws/install_pc`。

#### 检查并启动上位机

构建完成后，在同一目录执行：

```bash
./tools/run_pc_gui.sh --check-environment
./tools/run_pc_gui.sh
```

第一条检查启动环境，第二条打开界面。

## 双机部署

### 1. 配置两端的 DDS

样例地址为笔记本 `192.168.137.2/24`、Jetson `192.168.137.1/24`，根据现场网段调整。首次启用双机模式或任一端 IP 变更时，先配置网卡，再在各自机器的仓库根目录用普通部署用户执行：

```bash
# 笔记本
python3 tools/make_dds_profile.py --local-ip 192.168.137.2 \
  --peer-ip 192.168.137.1 --output ~/.config/masterarm/fastdds-pc.xml

# Jetson
python3 tools/make_dds_profile.py --local-ip 192.168.137.1 \
  --peer-ip 192.168.137.2 --output ~/.config/masterarm/fastdds-ad10.xml
```

上位机启动时根据 PC 配置文件选择双机模式（domain 42）或本机模式（domain 168）。双机模式需要两端 DDS UDP 可达并使用同版本的 ROS 接口。

### 2. 检查两端时钟

已有可用的时间同步时，直接检查两端时钟。使用 chrony 时，可用 `chronyc tracking` 和 `chronyc sources -v` 查看时间源与偏差。若还需配置授时并使用上面的固定地址，先停止控制，再分别执行：

```bash
# 笔记本
sudo bash tools/setup_teleop_time_sync.sh pc

# Jetson
sudo bash tools/setup_teleop_time_sync.sh jetson
```

其他网段按实际地址配置 chrony。控制报文的时效限制为超前 20 ms 或过期 100 ms。

### 3. 在 Jetson 上构建

在 ARM64 Jetson 上安装 ROS 2 Humble、colcon、C++ 构建工具、PyYAML 和 Fast DDS 后，在新终端进入仓库根目录执行：

```bash
./tools/dev.sh build jetson
```

Jetson 构建 `teleop_interfaces` 和 `slavearm_pkg`，安装到 `ros2_ws/install_ad10`。

### 4. 初始化 Jetson J401 的 CAN1

首次配置 Seeed reComputer Robotics J401 的 CAN1，或需要重新安装这款板子的 GPIO 和收发器服务时，先停止使用 CAN 的程序，再在 Jetson 上执行：

```bash
sudo ip link set can1 down
sudo bash tools/setup_jetson_can1.sh
```

用 `ip -details -statistics link show can1` 确认 CAN1 为正常模式、1 Mbit/s、`ERROR-ACTIVE`。确认 `masterarm-can1-irq.service` 和 `masterarm-can1-transceiver.service` 均为 active。

### 5. 安装并启动 Jetson 管理服务

完成构建、CAN1 和 Jetson DDS 配置后，在 **Jetson 的仓库根目录**手动执行一次。更换仓库路径时重新执行：

```bash
sudo bash tools/setup_teleop_agent.sh
```

安装脚本会立即启动 `masterarm-teleop-agent.service`，并设置开机自动启动。用 `systemctl status masterarm-teleop-agent.service` 查看状态，用 `journalctl -u masterarm-teleop-agent.service` 查看日志。管理服务空闲时只提供诊断。

### 通信排障

出现 DDS 发现失败、延迟或丢包时，可单独检测链路。在两端各打开一个新终端，从仓库根目录执行对应命令：

```bash
# 笔记本先启动回显端
source /opt/ros/humble/setup.bash
FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/masterarm/fastdds-pc.xml" \
  ROS_DOMAIN_ID=154 ROS_LOCALHOST_ONLY=0 python3 tools/check_teleop_link.py --role echo

# Jetson 再启动检测端
source /opt/ros/humble/setup.bash
FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/masterarm/fastdds-ad10.xml" \
  ROS_DOMAIN_ID=154 ROS_LOCALHOST_ONLY=0 python3 tools/check_teleop_link.py --role probe
```

## 操作

1. 在「CAN配置」打开主臂设备，按实际台架配置并初始化通道。现有台架波特率为 1000 kbps。通道初始化前可取消「初始化后自动使能 J1–J5（MIT模式）」以便先检查反馈。
2. 在「电机控制」确认反馈，按主臂模型零位完成标定后点击「恢复重力补偿(MIT)」。本机标定保存在 `~/.config/masterarm/masterarm_calibration.yaml`。「全部停止发送」结束本机补偿或手动控制。
3. 整臂遥操作前停止本机连续控制和重力补偿，解除 J2 锁定。进入「主从遥操作」连接 Jetson，检查 CAN，并核实从臂五个电机的方向、零位、减速比、限位和有效反馈。默认从臂标定状态为未验证，实物核对后才能勾选并保存。
4. 依次点击「准备整臂 / 配置驱动」「激活从臂」「对齐主从参考」「开始整臂位置跟随」。准备阶段只配置驱动。如果第一次对齐启动了 PC 会话节点，等提示服务就绪后再次点击对齐。停止后等待界面确认，再开始下一轮。

界面显示目标和实测角度、偏差、反馈时效及故障。运行中遇到状态过期或网络断开时，检查两端 DDS 配置、时钟和界面中的 Jetson 日志路径。重新连接后按步骤重新配准。

## 验证

- `./tools/dev.sh test pc` 验证关节映射、重力补偿、CAN 反馈和控制仲裁。
- `./tools/dev.sh test jetson` 在已构建的 Jetson 上通过 ROS CAN 话题验证指令与反馈超时、有故障时退出以及位置查询频率。

实机验收依次检查主臂 CAN 和重力补偿、从臂五关节反馈与标定、整臂位置跟随与停止。

## ROS 2 节点与关系

| 设备 | ROS 2 节点 | 启动时机与职责 |
| --- | --- | --- |
| 笔记本 | `/master_hardware` | 随上位机启动。发布主臂实测关节数据，处理硬件控制权和上位机的 ROS 通信。主臂 CAN 调度与本机重力补偿在同一进程的后台运行。 |
| 笔记本 | `/master_teleop` | 首次点击「对齐主从参考」时按需启动。对齐主从参考位置，生成五关节跟随目标，监测两端反馈。 |
| Jetson | `/teleop_agent` | 由 systemd 启动并常驻。管理诊断、操作请求和心跳，按需启动或停止从臂控制进程。 |
| Jetson | `/ad10_teleop` | 点击「准备整臂」时启动。接收 PC 的跟随目标，管理从臂会话，向驱动发送目标并回传反馈。 |
| Jetson | `/left_arm/manipulator_driver` | 点击「准备整臂」时启动。生命周期驱动负责五个从臂电机的指令、反馈及故障处理。操作员点击「激活从臂」后进入激活状态。 |
| Jetson | `/can_manager` | 点击「准备整臂」时默认启动。通过 SocketCAN 的 `can1` 收发从臂 CAN 帧。 |

上位机打开、Jetson 管理服务待机时，两端各运行 1 个节点。按默认流程准备并对齐后，整臂跟随时笔记本有 2 个节点，Jetson 有 4 个节点。下图中的界面和机械臂设备用于标明操作与硬件边界。

```mermaid
flowchart LR
    subgraph pc["笔记本"]
        gui["上位机界面"]
        master_hw["/master_hardware"]
        master_session["/master_teleop"]

        gui <-->|操作与状态| master_hw
        master_hw <-->|主臂实测、控制权与会话状态| master_session
    end

    subgraph jetson["Jetson"]
        agent["/teleop_agent"]
        slave_session["/ad10_teleop"]
        driver["/left_arm/manipulator_driver"]
        can["/can_manager"]

        agent -.->|生命周期配置与激活| driver
        slave_session <-->|位置指令与关节反馈| driver
        driver <-->|CAN 发送与接收话题| can
    end

    master_arm["真实主臂"] <-->|CAN| master_hw
    master_hw <-->|DDS 管理请求、心跳与状态| agent
    master_session <-->|DDS 跟随目标、反馈与会话服务| slave_session
    can <-->|SocketCAN can1| slave_arm["真实从臂五个电机"]
```
