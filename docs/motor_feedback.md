# Mini Cheetah 电机反馈记录

`motor_feedback` 使用 `motor_feedback_lcmt`。平地导航和导航切换平地、爬楼的构建使用同一个消息定义。关节数组使用 `3 * leg + joint`。腿顺序为前右 FR、前左 FL、后右 RR、后左 RL。每腿顺序为外展 abad、大腿 hip、小腿 knee，分别对应同一 CAN 通道上的电机 ID 1、2、3。

| CSV 列 | 含义 |
| --- | --- |
| `feedback_code` | 驱动器 CAN 回包第三个 12 位字段，范围 0～4095。 |
| `feedback_scaled` | 上位机按现有公式 `code * 64 / 4095 - 32` 转成的数值，保留驱动器编码方向，物理量和单位待确认。 |
| `q_rad`、`qd_rad_s` | 与该关节反馈码一起解码的实际角和速度，采用机器人关节坐标。 |
| `bridge_q_des_rad` | 此 EtherCAT 周期采用的桥接层目标角快照，单位 rad。实际 CAN 下发按既有轮转和模式切换执行。 |
| `legacy_tau_est` | 旧 `leg_control_data.tau_est` 的上位机力矩估计，等于关节前馈（含足端力映射）与关节 PD（比例－微分）项之和。 |
| `legacy_q_des_rad` | 旧 `leg_control_command.q_des` 的控制线程目标角，单位 rad。 |

`cycle_utime` 是上位机 EtherCAT 接收返回时的 Unix 微秒。它同时适用于接收失败的周期。`observed_utime` 是该关节样本最近一次被确认为 PDO（过程数据对象）内容变化的上位机时间。`feedback_age_us` 是两者之差。按 `cycle_seq` 检查遥测缺口。每次启动从 1 开始计数，缓冲队列满时丢弃该周期的遥测。

| `feedback_status` | 含义 |
| --- | --- |
| 0 | 从未收到有效回报，原码为 `-1`，映射值、角度和速度为 `NaN`，观察时间为 0。 |
| 1 | 沿用缓存。本周期没有为该关节更新有效回报。 |
| 2 | 该 CAN 通道首次观察到有效回报，或有效回报的前六字节发生变化。 |
| 3 | 该 CAN 通道的有效回报前六字节与上次相同。新旧未确认，保留上次观察时间。 |

网关的输入过程数据只提供 CAN 帧内容。设备侧的准确回报时间与内容相同的独立回包，需要网关型号和固件对应的 PDO 布局以及每帧计数或有效标志。确认字段是否为 Iq（转矩电流）需要实际驱动器型号、固件版本及同版本的 CAN 回包定义。若定义为力矩，估算安培值还需轴端定义、转换系数和电流定义。

## 构建与离线验证

在独立工作树根目录执行。设置 `ONNXRUNTIME_ROOT` 为包含 `include/` 和 `lib/` 的 ONNX Runtime（模型运行库）目录。双控制器分支的配置命令追加 `-DNAVIGATION_CONTROLLER_SWITCH_ENABLED=ON`。

```sh
mkdir -p lcm-types/cpp
lcm-gen -x --cpp-hpath lcm-types/cpp lcm-types/*.lcm
cmake -S . -B build-telemetry -DNO_SIM=ON -DONNXRUNTIME_ROOT="$ONNXRUNTIME_ROOT"
cmake --build build-telemetry --target mit_ctrl motor_feedback_test motor_feedback_log -j4
ctest --test-dir build-telemetry --output-on-failure -R '^motor_feedback$'
```

## 订阅、录制与离线读取

```sh
build-telemetry/robot/motor_feedback_log subscribe
```

在与控制程序使用同一系统时钟的主机录制三个通道。停止录制后，将同一日志导出为每关节一行的 CSV。

```sh
lcm-logger -l 'udpm://239.255.76.67:7667?ttl=255' \
  -c '^(motor_feedback|leg_control_command|leg_control_data)$' ascent.lcmlog
build-telemetry/robot/motor_feedback_log read ascent.lcmlog > ascent.csv
```

用 `cycle_seq` 和 `joint_id` 对齐同一消息中的回报、角度、速度和目标。分析更新时可筛选状态 2，分析缓存时可按 `observed_utime` 或 `feedback_age_us` 判断样本时间。读取工具按 `cycle_utime` 之前最近的旧通道日志接收时间匹配 `legacy_tau_est` 和 `legacy_q_des_rad`，两列独立匹配，超过 10 ms 时留空。对应的 `legacy_data_age_us` 和 `legacy_cmd_age_us` 给出时间差。旧消息时间来自记录端接收，匹配精度受调度与传输延迟影响。
