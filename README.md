# Revo-Retargeting

BrainCo Revo 灵巧手的手套遥操作与动作重定向工作空间。

**Revo3 + MANUS 用户**可在本页安装图形操作台，无需切换分支或编译 ROS 工作空间。开发者和 Revo2 用户请看[源码分支](#选择分支)。

## Revo3 遥操作上位机

[下载 BC_Revo3_T-O_0.1.0.zip](https://github.com/BrainCoTech/Revo-Retargeting/releases/download/BC_Revo3_T-O_0.1.0/BC_Revo3_T-O_0.1.0.zip) · [安装、设备配置和常见问题](operator-console/README.md) · [本地安装（不用 Docker）](operator-console/README.md#本地安装)

适用版本：**BC_Revo3_T-O_0.1.0**（上位机 v0.0.4）。支持左手、右手和双手，提供 3D 查看、骨长标定和个人活动范围标定。以下命令适用于 Ubuntu 22.04 x86_64 桌面，需已安装 Docker Engine，当前用户可运行 Docker。

```bash
sudo apt update
sudo apt install -y git curl unzip xauth
git clone --depth 1 --branch main https://github.com/BrainCoTech/Revo-Retargeting.git
cd Revo-Retargeting/operator-console

# 从 Releases 获取并校验指定版本；已有交付包时改用下一行的命令
bash console.sh prepare
# bash console.sh prepare ~/Downloads/BC_Revo3_T-O_0.1.0.zip

docker build -t revo3-console:0.1.0 .
bash console.sh docker check
bash console.sh docker gui
```

自检无需接入设备，输出 **PASS** 表示窗口、左右手模型、模拟关节反馈和重定向服务可用。日常打开界面只需最后一条命令。

**连接真机前请先完成[串口配置与手套标定](operator-console/README.md#连接设备)。** 点击“启动遥操作”后，标定和反馈就绪时会自动使能，请提前清空运动范围。暂停遥操不会切断电源。

## 示例视频

| Revo3 retargeting | Revo2 retargeting |
| --- | --- |
| <img src="videos/revo3_retargeting.gif" width="100%" alt="Revo3 retargeting demo"> | <img src="videos/revo2_retargeting.gif" width="100%" alt="Revo2 retargeting demo"> |
| [打开 Revo3 MP4](./videos/revo3_retargeting.mp4) | [打开 Revo2 MP4](./videos/revo2_retargeting.mp4) |

如果当前页面没有直接播放动图，请点击表格下方的 MP4 链接查看。

## 选择分支

| 硬件 | 分支 | 内容 |
| --- | --- | --- |
| Revo2 | `revo2_retargeting` | MANUS / Hex 手套到 Revo2 的遥操作工作空间 |
| Revo3 | `revo3_retargeting` | MANUS 手套到 Revo3 的遥操作工作空间 |

```bash
git clone https://github.com/BrainCoTech/Revo-Retargeting.git
cd Revo-Retargeting

# Revo2
git checkout revo2_retargeting

# Revo3
git checkout revo3_retargeting
git submodule update --init --recursive
```

切到目标分支后，再按照该分支里的 `README.md` 完成依赖安装、SDK 配置、编译、标定和启动。

## Revo2 文档入口

`revo2_retargeting` 分支包含 MANUS 和 Hex 两条 Revo2 遥操作链路：

```text
README.md
README_CN.md
src/brainco_capabilities/manus_revo2_retarget/README.md
src/brainco_capabilities/manus_revo2_retarget/README_HEX.md
src/brainco_drivers/hex_glove_driver/README.md
```

其中 `README_HEX.md` 是 Hex -> Revo2 的完整启动流程，`hex_glove_driver/README.md` 说明 Hex UDP bridge 的底层参数和调试方法。

## Revo3 文档入口

`revo3_retargeting` 分支包含 MANUS -> Revo3 的完整遥操作工作空间，包括 MANUS SDK 配置、ROS 2 包编译、Revo3 driver 对接和 retargeting launch pipeline。

```bash
git checkout revo3_retargeting
git submodule update --init --recursive
```

然后继续阅读该分支的 `README.md`。
