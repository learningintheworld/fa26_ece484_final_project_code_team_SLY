# GEM07 实车操作

## 更新与构建

在车载图形桌面的终端执行。自动驾驶前关闭官方手柄和其他控制程序。

```bash
cd ~/sly_public
git pull --ff-only
bash scripts/e4.sh build
```

## 场地巡线（四终端）

每个终端先执行 `cd ~/sly_public`，再按下表顺序启动。从有标线的直道出发，先观察巡航是否顿挫，再沿同一条车道入弯观察转向。外圈默认在行驶方向右侧。反向行驶、外圈在左时加 `--field-outer left`。

| 终端 | 执行命令 |
|---|---|
| 1 · 设备 | `bash scripts/e4.sh devices` |
| 2 · 自主巡线与诊断 | `bash scripts/e4.sh stack --model night --device cuda-private --diagnostics` |
| 3 · 独立录包，按需启动 | `bash scripts/e4.sh record fusion --add /pacmod/accel_rpt` |
| 4 · 操作员窗口 | `bash scripts/e4.sh operator` |

要记录起步，请在按 **E** 前启动终端 3。录包包含油刹命令和回报、车速、转向命令与回报、车道路径和原图。只测巡航与转向时使用上表原命令。按右侧外圈跑整圈并开启 STOP 停车时，终端 2 直接运行下面的命令。遇牌时，确认新停车事件需要视觉识别和有效的 Ouster 牌距。

```bash
bash scripts/e4.sh stack --model night --device cuda-private --field-outer right --stop-sign --diagnostics
```

自动模式下，车辆静止、空挡、前方可通行时，聚焦“GEM07 · 操作员”窗口。显示 `AWAIT_OPERATOR` 后按一次 **E**。等待有效中心线时保持窗口焦点；有许可且路径稳定后自动起步。

| 按键 | 作用 |
|---|---|
| **E / U** | 授予许可或恢复 / 停车并撤权 |
| **A / D** | 自动行驶时临时转向，松开交回；按住 W 时增减前轮角，松开 A/D 保持已调角度。 |
| **W** | 手动前进。松开全部驾驶键，有可接入路径时平滑交回自动。 |
| **S** | 制动并保持，停稳后按 E 恢复。 |
| **C** | 在停稳、空挡、失能且已拉紧驻车制动时，单按一次请求清除人工接管锁存。 |

断图后松开 **W**，车辆停车等待。原许可有效时，20 秒内重新确认本车道可自动交回。显示 `WAIT_REAUTHORIZE` 时，确认车道、停稳后再按 **E**。

| 项目 | 本次 GEM07 配置 |
|---|---|
| 起步 | 弯中需要调轮时，窗口显示目标和实测前轮角。保持行车制动，确认轮角到位后松刹；收到两条低制动回报后给油，首条油门 0.21。 |
| 直道巡航 | 目标上限 2.0 m/s，行驶油门上限 0.50。短暂超速先收油，持续超速或目标明显下降时按误差制动。松刹后连续两条新制动回报 ≤0.02 才逐渐给油。 |
| 弯道转向 | 自主及键盘 A/D 的前轮角上限均为 ±35°，前轮请求变化率上限 0.6 rad/s，PACMod 方向盘速度上限 4.0 rad/s。 |

窗口失焦会撤权。结束自驾按 **U**，确认车速为零、空挡且 PACMod 失能。人工驾驶结束由驾驶员停车。在 record 窗口按 **Ctrl+C**，等录包显示 `Finalized` 后再拷贝。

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
| `--field-outer off` | 仅用标定宽度 3.5301 m。 |
| `--field-outer generic` | 使用通用巡线。省略参数时，模块化 `stack` 与 `perception` 使用右侧外圈和场地宽度。 |
| `--diagnostics` | 保存附加诊断；快速自驾默认启用 |
| `record lite / vision / fusion` | 状态与指令 / 再加图像和内参 / 再加点云等传感器 |
| `bash scripts/e4.sh diagnose-session --device cuda-private --model night` | 检查车上私有 GPU 环境 |
| `bash scripts/e4.sh repair-gpu` | 安装或修复当前用户的 GPU 环境 |
| `bash scripts/e4.sh perception --model night --device cpu` | CPU 纯感知观察 |

## 可选的快速脚本

在仓库根目录任选一条。快速脚本默认使用右侧外圈、night 模型和私有 CUDA 环境，自动开启 fusion 录包。

| 目的 | 命令 |
|---|---|
| 有标线直道自主起步 | `bash scripts/e4_quick_test.sh` |
| 巡线并按 STOP 牌停车 | `bash scripts/e4_quick_test.sh --stop-sign` |
| 方向盘和踏板人工跑圈，同时采集 SLY 感知 | `bash scripts/e4_quick_test.sh record-lap` |

## 清除 `MANUAL_OVERRIDE`

在模块化 `stack` 会话内，完成停车、确认空挡和线控失能，拉紧驻车制动并结束人工接管动作。回到 `operator` 窗口，松开驾驶键，按一次 **C**。看到“接管已清除，仍未许可”后，准备起步时释放驻车制动，再按 **E**。原录包可继续。窗口报告总线故障、反馈过期或接管持续时，按提示核对现场状态。

如需原有的独立终端方式，先关闭 SLY `stack` 和官方手柄控制程序，保留 PACMod 驱动，再执行下列命令。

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
| 四终端模式的会话日志 | `~/sly_public/results/e4/gem07_*/events.jsonl` 和启用诊断时的 `diagnostics.jsonl` |
| 单独启动的 fusion 录包 | `~/sly_public/results/e4/record_fusion_*/bag/` |
