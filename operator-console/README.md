# Revo3 遥操作上位机 · BC_Revo3_T-O_0.1.0

适用于 Ubuntu 22.04 amd64 桌面（X11 或 XWayland）、Revo3 灵巧手和 MANUS 手套。建议先不接设备完成自检。请以普通桌面用户在本目录执行命令，安装系统依赖时才需要 sudo。

## 获取软件包

可单独下载 [BC_Revo3_T-O_0.1.0.deb](https://revo-public.oss-cn-hangzhou.aliyuncs.com/phoebe/BC_Revo3_T-O/BC_Revo3_T-O_0.1.0/BC_Revo3_T-O_0.1.0.deb)。下方 `prepare` 命令自动获取完整的 ZIP 部署包，不接受单独的 `.deb` 文件。ZIP 内含同名 Debian 安装包、README.md、versions.json 和 SHA256SUMS。请使用本页的安装步骤；包内说明适用于已有整机运行环境的工位。

```bash
# 自动下载；已有同版缓存时直接校验
bash console.sh prepare
```

已有离线部署包时，执行 `bash console.sh prepare ~/Downloads/BC_Revo3_T-O_0.1.0.zip`，无需手动解压。脚本先校验 ZIP 的 SHA-256，再用包内的 `SHA256SUMS` 校验解压内容。部署目录为 `~/docker_deploy/extras/operator-console/`。请先安装 `curl` 和 `unzip`，Docker 构建和本地依赖安装仍需联网。

> 软件包名 `brainco-robot-runtime` 与整机软件相同。请勿直接用 `dpkg -i` 覆盖整机安装。已有工位请先退出遥操，备份配置、手套标定和个人数据。

## Docker 安装

宿主机需安装 [Docker Engine](https://docs.docker.com/engine/install/ubuntu/)、curl、xauth 和 udev。用 `docker info` 确认可访问 Docker 服务。镜像只安装依赖，程序来自上一步解压的目录。

```bash
docker build -t revo3-console:0.1.0 .
bash console.sh docker check
bash console.sh docker gui
```

如果 ROS 软件源访问慢，可在构建命令的 `.` 前添加 `--build-arg ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu`。不要禁用 APT 签名校验。

## 本地安装

请先按 [ROS 2 Humble 官方 Ubuntu 指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 设置 UTF-8、启用 Universe、配置 ROS 2 apt 源。无需安装完整桌面版 ROS。退出 Conda，在未加载其他 ROS 工作空间的新终端中执行：

```bash
bash console.sh install-local
bash console.sh local check
bash console.sh local gui
```

运行前需已执行 `prepare`。[系统依赖脚本](install-deps.sh) 用 apt 安装 ROS、控制器、串口、Tk、OpenGL 和虚拟显示依赖；[Python 依赖](requirements.txt) 安装到本版本专用的 Python 3.10 虚拟环境。日常启动无需激活环境或手动 source。

两种方式的 `check` 都会在虚拟桌面打开并关闭窗口，加载两侧模型，启动双手模拟驱动和 Vector 服务，最后输出 `PASS`。不启动 MANUS 发布器，不使能硬件。自检前请关闭其他遥操会话。自检不能代替真机验收。

## 连接设备

以下以右手为例。使用本地安装时，将命令中的 `docker` 换为 `local`。

1. 接入机器手串口并核对左右手。已有 `/dev/revo3_hand_right`、`/dev/revo3_hand_left` 的工位可直接核对链接目标。首次绑定时，先只接一只手，确认实际设备名，例如 `/dev/ttyACM0`。在**宿主机**执行下列命令；左手改用实际串口和 `left`。绑定脚本会修改宿主机 udev 规则，请先备份现有规则并确认设备。双手请按脚本帮助一次传入两侧串口。

   ```bash
   setup=~/docker_deploy/extras/operator-console/BC_Revo3_T-O_0.1.0-runtime/opt/brainco/robots/revoarm_teleoperation/revoarm_hardware/Revoarm_ws/install/revo3_driver/share/revo3_driver/setup
   ls -l /dev/serial/by-id/
   sudo bash "$setup/setup_revo3_udev_rules.sh" /dev/ttyACM0 right
   ls -l /dev/revo3_hand_*
   ```

2. 插入 MANUS 接收器，按设备说明配置 USB 和 hidraw 访问权限。打开并戴好手套，退出其他占用接收器的程序。在启动操作台前逐侧标定，按终端提示完成动作：

   ```bash
   bash console.sh docker calibrate right
   ```

3. 运行 `bash console.sh docker gui`，核对标题 `v0.0.4`。先选择手侧和原版 Vector v1.0.0。勾选“仿真模式”可用真实手套驱动模拟手。容器仅在启动时映射已连接的设备；插拔后请退出并重新启动。
4. **真机模式下，标定和反馈就绪后会自动使能。** 先确认手侧、设备、工作空间和急停条件，再点击“启动遥操作”。自然保持手形，首次采集 120 个有效帧，有缓存时用 30 帧复核。确认显示“链路正常”后小幅试动。
5. “暂停遥操”停止输出，机器手仍上电。输入恢复后需点击“继续遥操”。换人或结束时先暂停，再“断开连接”。切换至 Vector v1.1.0 前，先做“个人标定”，为每侧选择相同操作者、正确手侧的 YAML 或 JSON。

## 数据和排查

两种方式共用 `~/.brainco/operator_console/`：`params/operator_console.json` 为用户配置，`manus/` 保存手套 .mcal，`calibration/` 保存个人标定，`cache/` 保存骨长缓存，`logs/` 和 `recordings/` 保存日志和记录。旧工位的 .mcal 需按设备系列目录迁移或重新标定。请勿同时运行两套操作台。

- 校验失败：检查下载是否完整、版本是否匹配；移走损坏的缓存后重新运行 `prepare`。
- 窗口打不开：在本机图形终端检查 `echo "$DISPLAY"` 和 `xauth list`，不要用 sudo 启动 GUI。
- 没有反馈：检查手侧、串口链接、电源和访问权限。串口属组为 dialout 时，可执行 `sudo usermod -aG dialout "$USER"` 后重新登录。Docker 自检通过但真机没有反馈时，先在宿主机确认设备再重开界面。
- 模型校验错误或手侧不符：断开连接，确认使用原始包和正确参数后再试。反馈问题时提供版本号、运行方式和脱敏日志。

本版使用 Revo3 SDK v2.3.5、URDF 2026.12.16。上位机、算法、软件包和产品版本独立编号。第三方 SDK 沿用各自许可。
