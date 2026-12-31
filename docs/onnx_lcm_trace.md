# 自主导航震荡的只读 LCM 记录

在机载端按 README 使用原部署的 ONNX Runtime、模型路径和硬件参数，重新运行 CMake 配置并完整编译。新增了源文件和 RC 快照字段，需同步重编依赖该头文件的目标。下面示例沿用已有 build-onnx 缓存。新目录请显式指定原模型和运行库，避免意外切换模型。

```bash
cmake -S . -B build-onnx -DRAPID_RL_DEBUG_LCM_STATE=ON
cmake --build build-onnx --target mit_ctrl rl_telemetry_test dual_rl_controller_test navigation_command_test -j2
ctest --test-dir build-onnx -R '^(navigation_command|rl_telemetry|dual_rl_controller.*)$' --output-on-failure
```

旧版 CTest 可在 build-onnx 内运行上述 ctest 命令，去掉 --test-dir 选项。开关默认 ON，OFF 时同时关闭 rl_robot_state、rl_nav_trace、rl_onnx_trace 和新发布线程。初始化失败只打印警告，控制器不依赖接收端。

## 采集

在能看到机器人和导航 LCM 的记录机运行。先短录一段常规平地动作，Ctrl+C 结束。记录实际加载路径的模型 SHA-256、部署提交、时间、操控方式和视频。

```bash
lcm-logger -i nav_v3_flat.lcm
```

保留原始文件。检查原有 microstrain、state_estimator、leg_control_data、leg_control_command、rl_robot_state，以及导航实际使用的 cmd_vel、cmd_vel_msg 或 CMD_VEL_LCM。旧通道沿用原消息格式。旧 vRemoter 不作为速度指令。tau_est 是软件估计，未增加驱动器实测电流。不要通过回放向机器人网络发送控制日志。

## 双控制器交接

本分支保留 Start（7）平地、Back（6）楼梯、LT+X 恢复站立。按钮、导航和交接规则见 [导航说明](himloco_nav_stairs.md)。同时记录 STAIR_STATE_LCM 和 motor_feedback。启动时核对实际加载的楼梯 ONNX、平地 actor/estimator 及自动切换开关。

rl_nav_trace 随 RL 共用历史采样（约 100 Hz）和交接阶段变化记录。平地使用独立 MLP，不执行楼梯 ONNX，只有 rl_nav_trace 和原有状态通道也是正常的。交接时按 cycle_us 与 onnx_sequence 关联 rl_onnx_trace.sequence。不要把平地期间的 ONNX 间隔当作推理超时。

| 字段 | 含义 |
|---|---|
| active_mode、requested_mode | 实际持有控制权、请求的控制器。53 楼梯，54 平地。 |
| selection_sequence、auto_selection | RC 选择序号，本次选择是否由导航自动提交。同一请求延续期间值保持。 |
| phase、phase_after、blend | tick 后阶段、该周期处理完混合后的阶段。0 准备、1 运行、2 等待、3 可交接、4 混合、5 阻塞。混合期间系数从 0 到 1，其他阶段为 1。 |
| zero_gate、zero_gate_after | 历史采样时、该周期结束时的切换归零标志。可定位解除屏蔽的边界帧。 |
| navigation_state、command_source | 0 手动、1 等首包、2 有效、3 断流、4 超时。指令来源 1 遥控、2 导航（含等待和超时）、3 GUI。 |
| nav_raw、nav_age_ms | 最近一次被导航接受的原始 vx、wz 与接收距当前周期的毫秒数。未收到为 −1，旧值跨接管保留，需同时看导航状态。 |
| rc_command、policy_command | RC 快照速度三元组及实际采入历史的三元组。后者仅 history_sampled 时有效。GUI 下 RC 字段无效。 |
| last_gait、confirmations、cooldown_ms | 最近送入过滤器的 gait、当前连续确认计数和剩余冷却。提交时计数会复位，不能用采样计数代替原始消息。 |
| joystick_sequence、joystick_age_ms、rb、rt | 最近手柄事件序号、年龄和 RB、RT 原值。 |
| policy_ran、onnx_sequence、requested_q、applied_q | 本周期是否尝试策略、楼梯推理序号（未运行楼梯时 0）、转换到 HIM 顺序的保护前目标、软件 PD 目标。未推理时 requested_q 无效。 |
| emergency_stop、queue_drops、publish_errors | 本帧推理后急停则目标不可用。推理前直接停机和退出 RL 可导致流中断。后两项为该通道累计丢帧及发布错误。 |

## 推理记录

rl_onnx_trace 每次实际策略推理尝试一帧，目标约 50 Hz，不含加载预热。每帧编码 1388 字节，50 Hz 约 69.4 kB/s，另计传输头。关节向量均为策略顺序 FL、FR、RL、RR，每腿外展、大腿、小腿。旧 leg_control_* 通道为 FR、FL、RR、RL。

| 字段 | 用法 |
|---|---|
| sequence、state_sequence | 进程内本 FSM 实例的推理序号、最近一次状态采样序号。后者随重新进入 RL 清零。两个通道按源时间和序号关联，不依赖到达顺序。 |
| mode、command_source、command | 控制模式、命令来源（0 未知、1 遥控、2 导航、3 GUI）、死区和限幅后输入的 vx、vy、wz，单位 m/s、m/s、rad/s。原始导航消息另录。 |
| input | ONNX 实际使用的 float32[270]，最新帧在前。每帧 45 维，依次为缩放后的指令、角速度、投影重力、相对关节位置、关节速度、上次动作。 |
| raw_action、clipped_action | ONNX 原始输出及限幅后写入动作历史的值。 |
| requested_q、applied_q | 关节与单步变化限制前的目标、写入软件 PD 命令的最终目标，单位 rad。后者不等于电机反馈。 |
| cycle_us、run_start_us、run_end_us、target_written_us | 控制周期入口、Ort::Session::Run 前后、软件 PD 目标写完。均为 CLOCK_MONOTONIC 微秒。不能用来推断驱动器实际执行时间。 |
| inference_ms | 历史观测已准备完成后，runner 含输出转换的计时。纯 Run 耗时看 run_end_us − run_start_us。 |
| status | 0 正常、1 推理失败、2 硬超时、3 拒绝输出。非零时未应用目标，未产生的字段填零。在进入推理前触发的姿态保护不产生推理帧。 |
| publish_us、publish_unix_us | 发布线程读取的单调时间和系统时间。可用 publish_unix_us + cycle_us − publish_us 估计本机周期入口绝对时间。跨机分析还需同步时钟。 |
| queue_drops、publish_errors | 本实例累计推理帧入队丢弃、此前 LCM 发送错误。网络和记录端丢帧还要看序号。 |

三个 RL 通道各用固定容量单生产者单消费者队列（各可排队 63 帧），满时跳过新帧。普通 SCHED_OTHER 线程完成编码发送，空闲时休眠 2 ms。原有低层通道发布逻辑不变。先在目标机检查调度、周期长尾和丢帧，桌面测试无法证明机载最坏时延。

## 记录机检查与内部特征重建

日志检查需要 Python LCM 绑定。指定 --model 时还需要 numpy 和 onnx（已测 1.17.0）。在当前分析电脑上可用以下命令，其他电脑请按本机环境调整 LCM 绑定路径。

```bash
export PYTHONPATH="/usr/local/lib/python3.8/site-packages:${PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/gym4/bin/python scripts/rl_trace.py --log nav_v3_flat.lcm.00
/opt/miniconda3/envs/gym4/bin/python scripts/rl_trace.py --log nav_v3_flat.lcm.00 --model /path/to/deployed.onnx
```

可选地在独立记录机实时旁路运行，并同时用 lcm-logger 记录。该进程只发布 rl_estimator_replay，不发送控制命令。

```bash
/opt/miniconda3/envs/gym4/bin/python scripts/rl_trace.py --live --model /path/to/deployed.onnx
```

按 sequence、cycle_us 回查原始记录。actor_velocity[3]、latent[16] 是用相同 ONNX 的 Actor 拼接节点重建的网络特征，保持网络数值尺度。它们不是真值。动作与 raw_action 最大绝对误差超过 1e-4 时停止重建。只支持当前 HIM 导出结构。仅做离线诊断时不必启动旁路进程，保留原始日志与对应模型即可。
