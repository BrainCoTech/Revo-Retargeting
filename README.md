# Revo-Retargeting

BrainCo Revo 灵巧手的手套遥操作与动作重定向工作空间。

**Revo3 + MANUS 用户**可在本页安装图形操作台，无需切换分支或编译 ROS 工作空间。**Revo2 和 Revo3 源码用户**统一使用 [`develop`](#源码遥操作)，无需按手型、手套或标定方式切换分支。

## Revo3 遥操作上位机

[下载 BC_Revo3_T-O_0.1.0.deb](https://revo-public.oss-cn-hangzhou.aliyuncs.com/phoebe/BC_Revo3_T-O/BC_Revo3_T-O_0.1.0/BC_Revo3_T-O_0.1.0.deb) · [安装、设备配置和常见问题](operator-console/README.md) · [本地安装（不用 Docker）](operator-console/README.md#本地安装)

适用版本：**BC_Revo3_T-O_0.1.0**（上位机 v0.0.4）。支持左手、右手和双手，提供 3D 查看、骨长标定和个人活动范围标定。以下命令适用于 Ubuntu 22.04 x86_64 桌面，需已安装 Docker Engine，当前用户可运行 Docker。

```bash
sudo apt update
sudo apt install -y git curl unzip xauth
git clone --depth 1 --branch main https://github.com/BrainCoTech/Revo-Retargeting.git
cd Revo-Retargeting/operator-console

# 自动下载并校验 ZIP 部署包；如已有 ZIP，可改用下方注释中的命令。不要传入单独的 .deb 文件。
bash console.sh prepare
# bash console.sh prepare ~/Downloads/BC_Revo3_T-O_0.1.0.zip

docker build -t revo3-console:0.1.0 .
bash console.sh docker check
bash console.sh docker gui
```

自检无需接入设备，输出 **PASS** 表示窗口、左右手模型、模拟关节反馈和重定向服务可用。日常打开界面只需最后一条命令。

**连接真机前请先完成[串口配置与手套标定](operator-console/README.md#连接设备)。** 点击“启动遥操作”后，标定和反馈就绪时会自动使能，请提前清空运动范围。暂停遥操不会切断电源。

## 源码遥操作

使用 Ubuntu 22.04 和 ROS 2 Humble，在新目录获取完整工作空间：

```bash
git clone --branch develop --recurse-submodules https://github.com/BrainCoTech/Revo-Retargeting.git
cd Revo-Retargeting
```

| 设备 | 操作流程 |
| --- | --- |
| Revo3 + MANUS · 基础模式 | [首次安装](https://github.com/BrainCoTech/Revo-Retargeting/blob/develop/docs/vector_setup_CN.md)后[直接启动 Vector](https://github.com/BrainCoTech/Revo-Retargeting/blob/develop/README_CN.md#basic)，不加载个人活动范围文件 |
| Revo3 + MANUS · 标定模式 | [独立采集手势，生成个人 YAML](https://github.com/BrainCoTech/Revo-Retargeting/blob/develop/README_CN.md#range)，再按手侧加载文件启动 Vector |
| Revo2 + MANUS / Hex | [安装并检查输入](https://github.com/BrainCoTech/Revo-Retargeting/blob/develop/README_REVO2.md)，通过 `manus_revo2` 或 `hex_revo2` 选择手套 |

Revo3 的两种源码模式都需要 MANUS 手套标定和启动时的骨长检查，确认就绪后手动使能。**Revo2 真机启动后可能直接跟随**，请先按指南断开真机检查目标。

## 示例视频

| Revo3 retargeting | Revo2 retargeting |
| --- | --- |
| <img src="videos/revo3_retargeting.gif" width="100%" alt="Revo3 retargeting demo"> | <img src="videos/revo2_retargeting.gif" width="100%" alt="Revo2 retargeting demo"> |
| [打开 Revo3 MP4](./videos/revo3_retargeting.mp4) | [打开 Revo2 MP4](./videos/revo2_retargeting.mp4) |

如果当前页面没有直接播放动图，请点击表格下方的 MP4 链接查看。
