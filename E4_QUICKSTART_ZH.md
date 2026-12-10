# GEM07 实车操作

## 更新与构建

在车载图形桌面的终端执行。自动驾驶前关闭官方手柄和其他控制程序。

```bash
cd ~/sly_public
git pull --ff-only
bash scripts/e4.sh build
```

## 快速测试与录包

在仓库根目录任选一条。快速脚本使用通用巡线、night 模型和私有 CUDA 环境，自动开启 fusion 录包。

| 目的 | 命令 |
|---|---|
| 有标线直道自主起步 | `bash scripts/e4_quick_test.sh` |
| 巡线并按 STOP 牌停车 | `bash scripts/e4_quick_test.sh --stop-sign` |
| 方向盘和踏板人工跑圈，同时采集 SLY 感知 | `bash scripts/e4_quick_test.sh record-lap` |

自动模式下，车辆静止、空挡、前方可通行时，聚焦“GEM07 · 操作员”窗口。显示 `AWAIT_OPERATOR` 后按一次 **E**。等待有效中心线时保持窗口焦点；有许可且路径稳定后自动起步。

| 按键 | 作用 |
|---|---|
| **E / U** | 授予许可或恢复 / 停车并撤权 |
| **A / D** | 临时接管左、右转向 |
| **W** | 请求低速前进，可配合 A/D；松键且路径有效时交回自动 |
| **S** | 制动并保持；停稳后按 E 恢复 |

断图后松开 **W**，车辆停车等待。原许可有效时，20 秒内重新确认本车道可自动交回。显示 `WAIT_REAUTHORIZE` 时，确认车道、停稳后再按 **E**。

首次挂入前进挡后，操作员窗口显示“等待两条制动释放回报”，此时油门为零。起步中止时窗口显示原因，详见本次 `events.jsonl` 的 `BRAKE_RELEASE_ABORTED`。GEM07 暂用释放阈值 `brake_release_max: 0.02`，需用现场松刹车回报复核。

模块化 GEM07 的直道和键盘请求上限为 `2.0 m/s`。首次起步确认制动释放后，以 `0.21 + 0.60 × 等效扳机行程` 渐增油门，约 2 秒达到 `0.57`。有效车速转正即交回速度控制，行驶油门上限 `0.50`。持续静止满 4 秒显示 `NO_MOTION_AFTER_START` 并请求停车。此配置需在 GEM07 现场验证。

窗口失焦会撤权。结束自驾按 **U**，确认车速为零、空挡且 PACMod 失能。人工驾驶结束由驾驶员停车。在 record 窗口按 **Ctrl+C**，等录包显示 `Finalized` 后再拷贝。

## 场地巡线（四终端）

测试圆环右转交接时使用以下四个终端，各终端先 `cd ~/sly_public`。示例按 12 月 3 日起步方向选择左侧外圈。

```bash
bash scripts/e4.sh devices
bash scripts/e4.sh stack --model night --device cuda-private --field-outer left
bash scripts/e4.sh record fusion --add /pacmod/accel_rpt
bash scripts/e4.sh operator
```

第三个终端可按需开启。附加的 `/pacmod/accel_rpt` 记录 PACMod 油门回报，可与油门命令、挡位、制动和车速按时间对照。

可选的第 5 个终端用来同时查看两幅前视相机叠加画面。先启动 `stack` 或 `perception`，再打开查看器，最后回到操作员窗口按 **E**。驾驶时点击查看器会使操作员窗口失焦并撤权。

```bash
cd ~/sly_public
bash scripts/e4.sh view-all
```

一个窗口显示车道边界、中心线及有效的 Pure Pursuit 目标；另一个显示 STOP、行人和锥桶检测框，有有效牌距时标注米数。两幅图按各自话题刷新。只看车道用 `bash scripts/e4.sh view`。

| 命令或参数 | 作用 |
|---|---|
| `bash scripts/e4.sh stop` | 单独请求停车撤权 |
| `--model v3` | 切换傍晚模型；快速脚本也接受末尾参数 `v3` |
| `--stop-sign` | 开启交通停车；确认新停车事件需要视觉和有效牌距 |
| `--field-outer left` / `right` | 按起步行驶方向选外圈侧。用于 `stack` 或 `perception`，启用场地宽度和弯道交接。 |
| `--field-outer off` | 仅用场地宽度。省略此参数使用通用巡线。 |
| `--diagnostics` | 保存附加诊断；快速自驾默认启用 |
| `record lite / vision / fusion` | 状态与指令 / 再加图像和内参 / 再加点云等传感器 |
| `bash scripts/e4.sh diagnose-session --device cuda-private --model night` | 检查车上私有 GPU 环境 |
| `bash scripts/e4.sh repair-gpu` | 安装或修复当前用户的 GPU 环境 |
| `bash scripts/e4.sh perception --model night --device cpu` | CPU 纯感知观察 |

## 清除 `MANUAL_OVERRIDE`

仅在车辆停稳、空挡、驻车制动已拉紧且人工接管动作已结束时操作。关闭 SLY `stack` 和官方手柄控制程序，保留 PACMod 驱动。

```bash
source /opt/ros/humble/setup.bash
source ~/gem_ws/install/setup.bash
ros2 topic echo /pacmod/global_rpt --once
ros2 topic info /pacmod/global_cmd
```

确认回报为 `enabled: false`、`override_active: true`，命令话题的 `Publisher count: 0` 且 PACMod 驱动仍在订阅，再执行一次：

```bash
ros2 topic pub --once /pacmod/global_cmd pacmod2_msgs/msg/GlobalCmd '{enable: false, clear_override: true, ignore_override: false}'
ros2 topic echo /pacmod/global_rpt --once
```

看到 `enabled: false`、`override_active: false` 表示已清除接管，车辆仍未使能。若接管持续或再次出现，保持驻车，请现场人员核对接管来源。

## 取走数据

快速脚本会打印本次目录。拷贝整个目录，保留日志与所有 bag 分卷。

| 内容 | 路径 |
|---|---|
| 自动测试及起步事件 | `~/sly_public/results/e4/auto_*/`，其中 `gem07_*/events.jsonl` 记录起步各阶段 |
| 方向盘人工采集 | `~/sly_public/results/e4/manual_*/` |
| 快速脚本的录包 | 本次目录下的 `record_fusion_*/bag/` |
| 单独启动的 fusion 录包 | `~/sly_public/results/e4/record_fusion_*/bag/` |
