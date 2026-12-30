# Revo Retargeting

[中文使用说明](README_CN.md) · [Revo3 setup (中文)](docs/vector_setup_CN.md) · [Revo2 setup](README_REVO2.md) · [HumanDex / DV1 and legacy](docs/other_inputs_EN.md) · [Changelog](CHANGELOG.md)

**Use `develop` for both Revo2 and Revo3 source builds.** Choose a workflow, not a branch. For the prebuilt Revo3 GUI, see the [operator console on main](https://github.com/BrainCoTech/Revo-Retargeting/tree/main/operator-console).

| Hardware | Start here |
| --- | --- |
| Revo3 + MANUS, first run | [Basic](#basic): no personal range profile |
| Revo3 + MANUS, personalized pinch and spread | [Calibrated](#range): capture once, reuse the file |
| Revo2 + MANUS or Hex | [Revo2](#revo2): select a glove profile |

```bash
git clone --branch develop --recurse-submodules https://github.com/BrainCoTech/Revo-Retargeting.git
cd Revo-Retargeting
```

## Revo3 · MANUS Vector

Complete [first-time setup and MANUS glove calibration](docs/vector_setup_CN.md). Both modes check bone lengths at startup. Only the **personal range profile** is optional. Run this in **both terminals** from the repository root:

```bash
conda activate revo_teleop
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=11
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Use the same ROS domain in both terminals. Connect the MANUS receiver and wear the glove. Choose A or B below. Before starting teleoperation, connect and power the hand and clear its workspace. Keep `retarget_backend:=vector`; omitting it selects legacy.

<a id="basic"></a>
### A · Basic mode

In terminal 1, start the right hand. No personal file is loaded, even if one exists.

```bash
bash scripts/teleop.sh right retarget_backend:=vector
```

Continue to [check and enable](#enable).

<a id="range"></a>
### B · Calibrated mode

**1. Create a profile independently.** Stop any previous pipeline and MANUS publisher. Use a graphical desktop in terminal 1 and replace `alice` with the operator ID. No robot is required: this command starts only glove acquisition and calibration, not the hardware driver or motor output.

```bash
ros2 run manus_revo3_vector_retarget retarget range capture \
  --start-manus --hand-side right --operator alice --remeasure-bones
```

Hold a relaxed pose for the bone check. Match the grey/blue reference in MuJoCo with your hand (orange). By default, complete two rounds of 12 gestures and 60 seconds of free motion. Space pauses/resumes, `B` repeats the previous gesture, and `Q` exits. Incomplete captures do not produce a new profile.

After fitting, copy the printed **YAML path** under `~/.brainco/revo3_vector_calibration/range/right/`. Neither the raw capture directory nor the `latest.json` pointer is the profile. The publisher started by `--start-manus` exits with capture. To reuse an external publisher, omit that flag and add `launch_manus_publisher:=false` to teleoperation.

**2. Check and load the file.** Replace the example path with the printed one. Reuse this step for daily operation; recapture for another operator, hand side or model.

```bash
PROFILE="/path/to/alice_right.yaml"
ros2 run manus_revo3_vector_retarget retarget range show "$PROFILE" --hand-side right
bash scripts/teleop.sh right retarget_backend:=vector right_range_profile:="$PROFILE"
```

`right_range_profile:=latest` selects the last saved profile for this side, not this operator. A missing pointer falls back to basic mode; cancelling capture can leave an older profile selected. Prefer explicit paths on shared systems. Existing JSON files still work; use `--format json` for JSON output. See [calibration and offline fitting (中文)](src/manus_revo3_vector_retarget/docs/range_calibration.md).

<a id="enable"></a>
### Check and enable

Hold a relaxed, steady pose for 120 initial frames or 30 cache verification frames. **Readiness does not enable motion.** In terminal 2, check:

```bash
ros2 topic echo /manus_revo3_retarget/status std_msgs/msg/String --once
```

Wait for `phase=READY` and `ready_to_arm=true`. Check `retarget.operator_range.active` (`false` for basic, `true` for calibrated) and the path in `message`. Only then enable following:

```bash
ros2 service call /manus_revo3_retarget/enable_retarget std_srvs/srv/SetBool '{data: true}'
```

### Pause, exit and recalibrate

```bash
# Pause; call with data: true to resume.
ros2 service call /manus_revo3_retarget/enable_retarget std_srvs/srv/SetBool '{data: false}'

# Repeat bone-length calibration, then explicitly enable again.
ros2 service call /manus_revo3_retarget/recalibrate std_srvs/srv/Trigger '{}'
```

Press `Ctrl+C` in terminal 1 to stop its processes. Stale input stops command publication; recovering input requires explicit re-enabling. Pausing stops MIT publication and leaves the hand powered.

### Left or both hands

For a left hand use `left` and `left_range_profile`. For both hands, use `both` and specify each profile independently. For example, after calibrating both sides:

```bash
bash scripts/teleop.sh both retarget_backend:=vector left_range_profile:=latest right_range_profile:=latest
```

Single-hand services keep the same names. For both hands, check `/manus_revo3_retarget_left/status` and `/manus_revo3_retarget_right/status` separately before enabling each side:

```bash
ros2 service call /manus_revo3_retarget_left/enable_retarget std_srvs/srv/SetBool '{data: true}'
ros2 service call /manus_revo3_retarget_right/enable_retarget std_srvs/srv/SetBool '{data: true}'
```

### Started but not moving

| Status or symptom | Action |
| --- | --- |
| `WAITING_INPUT` | Check glove power, receiver and MANUS logs. |
| `CALIBRATING` | Hold a natural, steady pose until calibration completes. |
| `READY`, `enabled=false` | Call `enable_retarget` with `data: true`. |
| `BLOCKED` or `fault` | Read `reason` and `controller.reason`; restore the driver/input, then re-enable when ready. |
| Missing status topic or service | Check workspace setup and matching ROS domains. |
| Missing `install/setup.bash` or Vector package | Follow the [first-time setup](docs/vector_setup_CN.md). |

Four-finger hardware MPR positive points toward the thumb on both hands. Both Vector profiles use `scale: -1` for these joints. Restart Vector after profile changes; see the [coordinate reference](src/manus_revo3_vector_retarget/README.md#模型和硬件坐标).

Both thumbs use a 30° direction offset in basic mode (0° by default with a personal profile) so MCP can come down during opposition. Append `thumb_offset_deg:=<deg>` to tune it (larger lowers MCP); see [thumb direction offset](src/manus_revo3_vector_retarget/README.md#拇指方向补偿).

Direct output is the default. Append `interpolate:=true` to enable 200 Hz interpolation and a two-second startup ramp.

<a id="revo2"></a>
## Revo2 · MANUS / Hex

Follow the [Revo2 setup guide](README_REVO2.md) first. **Unlike Revo3, normal Revo2 bringup starts the driver and switches to PID control without a separate enable service.** First check the pipeline with hardware disconnected in an isolated ROS domain without other controllers:

```bash
ros2 launch revo2_teleop_bringup teleop.launch.py profile:=manus_revo2 hand_mode:=right \
  launch_revo2_driver:=false switch_controllers:=false
```

For Hex, use `profile:=hex_revo2` and configure the server address as needed. Select `left`, `right` or `both`. This check still publishes targets. Verify input and joint directions, then stop it with `Ctrl+C` before following the hardware instructions.
