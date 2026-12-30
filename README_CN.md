# Revo Retargeting

[English](README.md) · [Revo3 首次安装](docs/vector_setup_CN.md) · [Revo2 安装与配置](README_REVO2.md) · [HumanDex / DV1 和 legacy](docs/other_inputs_CN.md) · [版本日志](CHANGELOG.md)

**Revo2 和 Revo3 源码都用 `develop`。** 按设备选择下面的流程，不用按手型或标定方式切换分支。只用 Revo3 图形操作台请看 [main 的安装说明](https://github.com/BrainCoTech/Revo-Retargeting/tree/main/operator-console)。

| 设备 | 从哪里开始 |
| --- | --- |
| Revo3 + MANUS，先试跟随 | [基础模式](#basic)：不加载个人活动范围文件 |
| Revo3 + MANUS，希望按个人手形调节对指和张开范围 | [标定模式](#range)：独立采集一次，之后复用文件 |
| Revo2 + MANUS / Hex | [Revo2 遥操](#revo2)：按手套选择启动配置 |

```bash
git clone --branch develop --recurse-submodules https://github.com/BrainCoTech/Revo-Retargeting.git
cd Revo-Retargeting
```

<a id="revo3"></a>
## Revo3 · MANUS Vector

先完成[安装、构建和 MANUS 手套标定](docs/vector_setup_CN.md)。下面两种模式都要做启动时的骨长检查；可选的是**个人活动范围标定**。在仓库根目录打开两个终端，**每个终端**都执行：

```bash
conda activate revo_teleop
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=11
source /opt/ros/humble/setup.bash
source install/setup.bash
```

`11` 为示例，两个终端必须一致。接入接收器并戴好手套。以下 A、B 任选其一；启动遥操前连接并上电机器手，清空运动范围。保留 `retarget_backend:=vector`，省略会启动 legacy。

<a id="basic"></a>
### A · 基础模式

终端 1 直接启动右手。即使已有个人文件，也不会自动加载。

```bash
bash scripts/teleop.sh right retarget_backend:=vector
```

接着[检查并启用](#enable)。

<a id="range"></a>
### B · 标定模式

**1. 独立生成文件。** 在有图形桌面的终端 1 执行，`alice` 换成操作者代号。无需连接机器手，不启动机器手驱动、不发控制命令。先停止旧遥操和 MANUS 采集进程。

```bash
ros2 run manus_revo3_vector_retarget retarget range capture \
  --start-manus --hand-side right --operator alice --remeasure-bones
```

保持手自然放松，完成骨长检查后，跟随 MuJoCo 窗口的灰蓝参考手做动作（橙色是你的手）。默认做两轮、每轮 12 个手势，最后自由活动 60 秒。空格暂停或继续，`B` 重做上一个，`Q` 提前退出；未完成不会生成新文件。

程序自动拟合并打印“活动范围标定已保存”的 **YAML 文件路径**，默认目录为 `~/.brainco/revo3_vector_calibration/range/right/`。`captures/` 里是原始采集，`latest.json` 是索引，都不是要传的个人文件。`--start-manus` 启动的发布器随采集退出；已有外部发布器时去掉该选项，并在后续遥操命令加 `launch_manus_publisher:=false`。

**2. 核对并加载。** 用上一步打印的实际路径替换示例路径。换人、换侧或换模型要重新采集；同一人同一侧日常从这里开始。

```bash
PROFILE="/path/to/alice_right.yaml"
ros2 run manus_revo3_vector_retarget retarget range show "$PROFILE" --hand-side right
bash scripts/teleop.sh right retarget_backend:=vector right_range_profile:="$PROFILE"
```

也可用 `right_range_profile:=latest`。它按手侧取最近一份，不区分操作者；没有索引时会回到基础模式，采集中断后也可能仍指向旧文件。多人共用建议显式指定路径。支持旧 JSON 文件，导出 JSON 加 `--format json`。详见[标定原理与离线重拟合](src/manus_revo3_vector_retarget/docs/range_calibration.md)。

<a id="enable"></a>
### 检查并启用

保持自然手形，首次采集 120 帧，命中骨长缓存时用 30 帧复核。**就绪不会自动使能。** 终端 2 查看状态：

```bash
ros2 topic echo /manus_revo3_retarget/status std_msgs/msg/String --once
```

确认 `phase=READY`、`ready_to_arm=true`。检查 `retarget.operator_range.active`：基础模式为 `false`，标定模式为 `true`，并核对 `message` 中的文件路径。确认无误再执行：

```bash
ros2 service call /manus_revo3_retarget/enable_retarget std_srvs/srv/SetBool '{data: true}'
```

### 暂停、退出、重新标定

```bash
# 暂停跟随；恢复时再次调用 data: true
ros2 service call /manus_revo3_retarget/enable_retarget std_srvs/srv/SetBool '{data: false}'

# 重做骨长标定；完成后需要再次启用
ros2 service call /manus_revo3_retarget/recalibrate std_srvs/srv/Trigger '{}'
```

退出时在终端 1 按 `Ctrl+C`，脚本会清理本次启动的进程。输入中断会停止输出，输入恢复后也需要重新启用。暂停会停止 MIT 命令发布，机器手仍保持上电。

### 左手和双手

左手将 `right` 和 `right_range_profile` 分别换成 `left` 和 `left_range_profile`。双手用 `both`，各侧独立选择是否加载个人文件。例如两侧都已采集时：

```bash
bash scripts/teleop.sh both retarget_backend:=vector left_range_profile:=latest right_range_profile:=latest
```

单手服务名相同；双手分别检查 `/manus_revo3_retarget_left/status`、`/manus_revo3_retarget_right/status`，按侧启用：

```bash
ros2 service call /manus_revo3_retarget_left/enable_retarget std_srvs/srv/SetBool '{data: true}'
ros2 service call /manus_revo3_retarget_right/enable_retarget std_srvs/srv/SetBool '{data: true}'
```

### 启动了但不动

先在终端 2 查看 `status`：

| 状态或现象 | 处理 |
| --- | --- |
| `WAITING_INPUT` | 检查手套电源、MANUS 接收器和采集日志 |
| `CALIBRATING` | 保持自然、稳定的手形，等待标定完成 |
| `READY`、`enabled=false` | 调用 `enable_retarget`，传 `data: true` |
| `BLOCKED` 或 `fault` | 查看 `reason`、`controller.reason`；驱动或输入恢复并就绪后，重新启用 |
| 状态话题或服务找不到 | 检查两个终端的工作区和 `ROS_DOMAIN_ID` 是否一致 |
| 找不到 `install/setup.bash` 或 Vector 包 | 按[首次安装](docs/vector_setup_CN.md)构建 |

左右手四指侧摆的硬件正方向都是**朝拇指**，Vector 已在两侧 profile 中对四指 MPR 关节设置 `scale: -1`。改过 profile 后需重启 Vector；详细方向说明与参数见 [Vector 文档](src/manus_revo3_vector_retarget/README.md#模型和硬件坐标)。

基础模式下左右手拇指 MCP 默认都带 30° 方向补偿（加载个人文件后默认 0°），用来缓解对掌时 MCP 降不下来的问题。可以在启动命令末尾加 `thumb_offset_deg:=<角度>` 调整，越大 MCP 越低；原因和取舍见 [拇指方向补偿](src/manus_revo3_vector_retarget/README.md#拇指方向补偿)。

默认输出不做位置插值。需要 200 Hz 插值和 2 秒启动缓入时，在启动命令末尾添加 `interpolate:=true`。

<a id="revo2"></a>
## Revo2 · MANUS / Hex

先按 [Revo2 指南](README_REVO2.md)安装依赖、构建并载入环境。**与 Revo3 不同，Revo2 默认启动驱动并切换 PID 控制器，不等待上面的使能服务。** 首次检查请断开真机，在没有其他控制器的独立 ROS 域运行：

```bash
ros2 launch revo2_teleop_bringup teleop.launch.py profile:=manus_revo2 hand_mode:=right \
  launch_revo2_driver:=false switch_controllers:=false
```

Hex 换成 `profile:=hex_revo2`，跨电脑使用时先按指南配置服务器地址。手侧支持 `left`、`right`、`both`。该模式仍发布目标话题，确认输入和关节方向正常后，先 `Ctrl+C` 停止检查，再按指南启动真机。
