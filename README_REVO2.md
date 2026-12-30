# Revo2 Retargeting

ROS 2 Humble workspace for teleoperating BrainCo Revo2 hands from HumanDex,
MANUS, or Hex gloves.

[返回中文首页](README_CN.md#revo2) · [English quick start](README.md#revo2)

## Setup / 首次安装

Use `develop` on Ubuntu 22.04 with ROS 2 Humble and Conda Python 3.10. Run from the repository root. The default `pose_thumb` profiles use the same Python dependencies as Vector. `requirements-revo2.txt` includes optional research tools and is not required for these profiles.

在 `develop` 仓库根目录运行。默认 MANUS / Hex 路径可复用 Revo3 的 `revo_teleop` 环境，不需要构建 Revo3 驱动。已有环境时跳过 `conda create`。以下假设已配置 ROS 2 Humble 软件源。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake curl unzip libncurses-dev libusb-1.0-0 \
  libgl1 python3-serial ros-humble-ros-base ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-xacro ros-humble-robot-state-publisher
conda create -y -n revo_teleop python=3.10 pip
conda activate revo_teleop
export PYTHONNOUSERSITE=1
python -m pip install -r requirements.txt 'setuptools<80' pyserial
```

**MANUS only / 仅 MANUS：** install the official SDK before building. Replace the path with your archive. Hex does not need it.

```bash
MANUS_SDK_ARCHIVE=/path/to/MANUS_SDK.zip bash scripts/install_manus_sdk.sh
```

**Hardware build / 真机构建：** download the Stark SDK first. For a driver-free check only, skip the download and add `--packages-ignore revo2_driver` to the build before `--cmake-args`. Rebuild without that flag before connecting hardware.

```bash
bash src/brainco_drivers/revo2_driver/scripts/download_sdk.sh
source /opt/ros/humble/setup.bash
python -m colcon build --base-paths src --symlink-install --packages-up-to revo2_teleop_bringup \
  --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE="$CONDA_PREFIX/bin/python" \
               -DPYTHON_EXECUTABLE="$CONDA_PREFIX/bin/python"
```

In **each terminal** / 每个新终端在仓库根目录执行（选择未被其他控制器使用的 ROS 域）：

```bash
conda activate revo_teleop
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=11
source /opt/ros/humble/setup.bash
source install/setup.bash
```

- **MANUS**: `ros2 pkg executables manus_ros2` should list `manus_data_publisher` and `manus_calibration_tool`. Before first use, run `bash scripts/calibrate_manus.sh right` (or `left`) with the publisher stopped. 先完成手套标定。默认按消息 `side` 分流，同侧锁定首个有效手套；换设备时重启。无需 Revo3 个人活动范围文件。
- **Hex**: the default UDP server is `127.0.0.1` (ports 9011/9013). For a remote server, run `ros2 run hex_glove_driver hex_glove_udp_node --ros-args -p server_host:=192.168.1.20` separately, using its actual IP. 跨电脑时将示例 IP 改为 Hex 服务器地址，并在下面的检查和真机命令中都加 `launch_input_driver:=false`，避免重复启动。参见 [Hex driver](src/brainco_drivers/hex_glove_driver/README.md)。

## Check without hardware / 先检查输入和目标

Disconnect hardware and use an isolated ROS domain. These commands do not start a driver or switch controllers, **but still publish targets**. 请勿与已运行的真机控制器共用 ROS 域。将 `manus_revo2` 换成 `hex_revo2` 即为 Hex，`hand_mode` 支持 `left`、`right`、`both`。

```bash
# Terminal 1
ros2 launch revo2_teleop_bringup teleop.launch.py profile:=manus_revo2 hand_mode:=right \
  launch_revo2_driver:=false switch_controllers:=false
```

```bash
# Terminal 2: allow about 18 seconds for retarget startup
ros2 topic echo /hand_kinematics/right --once
ros2 topic echo /revo2_right/revo2_pid_controller/target_joint_states --once
```

Check the hand side and all six joint targets. Stop the check with `Ctrl+C` before continuing. 确认手侧、六关节方向和范围合理后，先停止检查。

## Real hardware / 真机遥操

Configure [Modbus serial aliases](src/brainco_drivers/revo2_driver/setup/usage_guide.md) on a new machine. 首次接入真机时，在没有程序占用串口的情况下执行：

```bash
(cd src/brainco_drivers/revo2_driver/setup && bash bootstrap_revo2.sh && bash check_revo2_setup.sh)
```

**Clear the workspace first.** The launch switches from position control to `revo2_pid_controller`; following can begin as soon as input is available. 真机可能直接跟随，不需要 Revo3 的使能服务。以下命令按手套二选一：

```bash
ros2 launch revo2_teleop_bringup teleop.launch.py profile:=manus_revo2 hand_mode:=right
# OR / 或
ros2 launch revo2_teleop_bringup teleop.launch.py profile:=hex_revo2 hand_mode:=right
```

Use `Ctrl+C` to stop the launch. This is not a power disconnect. 若没有跟随，运行 `ros2 control list_controllers -c /revo2_right/controller_manager` 检查 `revo2_pid_controller` 是否为 `active`；左手将话题和控制器路径中的 `right` 改为 `left`。

For other devices see [HumanDex / DV1](docs/other_inputs_CN.md#revo2-说明) and [bringup profiles](src/brainco_bringup/revo2_teleop_bringup/README.md).

## Architecture

Every input backend terminates at the same device-neutral boundary:

```text
device driver / upstream acquisition
  -> hand_input_adapters
  -> hand_teleop_msgs/HandKinematics
  -> revo2_hand_retarget
  -> revo2_pid_controller target JointState
  -> revo2_driver
```

`HandKinematics` contains one side and one source timestamp per message. Joint
angles are radians, landmarks are meters, and missing measurements are omitted
instead of fabricated. Device adapters own coordinate/unit conversion; the
retargeter has no dependency on MANUS messages or HumanDex/Hex transport.

Main packages:

```text
src/brainco_capabilities/hand_teleop_msgs       neutral input contract
src/brainco_capabilities/hand_input_adapters    HumanDex, MANUS, Hex adapters
src/brainco_capabilities/revo2_hand_retarget    device-neutral retarget core
src/brainco_bringup/revo2_teleop_bringup        profile-driven composition
src/brainco_drivers/hex_glove_driver             raw UDP transport only
src/brainco_drivers/manus_ros2                   native MANUS SDK bridge
src/brainco_drivers/revo2_driver                 Revo2 ros2_control driver
```
