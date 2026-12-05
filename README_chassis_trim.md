# KEY 单键底盘视觉微调

在 `Core/Inc/arm_config.h` 选择一种固件模式，重新编译并烧录。

| 模式 | 宏 |
|---|---|
| 整车路线（上电默认） | `CHASSIS_ROUTE_MODE=1`，两个测试宏为 `0` 时自动启用 |
| 独立底盘微调 | `CHASSIS_VISUAL_TRIM_TEST_MODE=1` |
| 独立视觉抓取 | `ARM_VISION_TEST_MODE=1` |

在独立底盘微调模式，把机械臂人工摆在标定拍照原点后按一下 KEY0 或 KEY1，松开后进入 `WAIT_VISION`。首次可由实体键确认并记录机械臂原点；之后每轮沿用当前有效原点。记录原点期间 `MOVE` 返回 `BUSY`。一轮未结束时，重复按键或两键同时按下都不新开会话。终态持久保留到下一次有效按键。

## UART4 协议

沿用 V1 小端、CRC16 和 `0x80` ACK。排列紧凑，字段之间无填充字节。

| 帧 | 长度 | 字段顺序 |
|---|---:|---|
| `0x33 TRIM_COMMAND` | 17 字节 | `session_id:u32, command_id:u32, op:u8, dx_mm:i32, dy_mm:i32` |
| `0x84 TRIM_STATUS` | 14 字节 | `session_id:u32, command_id:u32, state:u8, reason:u8, tick_ms:u32` |

- `op=0 QUERY`：`command_id=0`，位移为零；`session_id=0` 用于发现当前会话，有效会话 ID 用于轮询和保活。
- `op=1 MOVE`：`dx` 正值朝车头，`dy` 正值朝车左。每轴最多 `±150 mm`，以 `20 RPM` 为上限，先前后再左右，两轴都保持同一个 IMU 航向参考。`command_id` 非零且递增。重复同一条已接受指令只重发结果，同 ID 不同命令返回 `CONFLICT`。每轮记录最多 32 条 MOVE，预留一个 COMPLETE。
- `op=2 COMPLETE`：位移为零，底盘静止时可发，完成后等待下一次实体按键。
- `state`：`0 IDLE`、`1 WAIT_VISION`、`2 MOVING`、`3 SETTLED`、`4 DONE`、`5 FAULT`。
- `reason`：`0 NONE`、`1 STOP`、`2 WATCHDOG`、`3 CHASSIS`、`4 IMU`、`5 ARM`、`6 RANGE`、`7 SESSION_LIMIT`。范围和姿态拒绝会用同一请求序列回报原因，查询仍能读出锁存状态。

树莓派收到 MOVE ACK 后轮询当前会话，等 `command_id` 匹配且 `state=SETTLED` 才取新帧。建议每 `250 ms` 用当前非零会话 ID 查询一次，超过 `2000 ms` 无有效会话通信会停车并报 `FAULT/WATCHDOG`。UART `0x12 STOP` 的路线 ID 传 `0`，可立即取消本轮。电机故障后须排除故障并复位，下一轮由实体键重新确认。`chassis_trim_status.forward_mm`、`left_mm` 在 Keil Watch 中保留实测轮式里程增量。

树莓派使用 `tools/route_client.py` 的 `trim_query()`、`trim_move()`、`trim_complete()`。识别与基准由树莓派负责。以连续新帧确认一个圆环，优先用 2 号，只见 1 号或 3 号时用各自标定圆心。无有效观测时只轮询，停稳后拍新帧复核，进入容差后发 COMPLETE。
