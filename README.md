# Unitree S288 电机控制

本工程在 STM32F407VET6 上使用 STM32 HAL 和 FreeRTOS，通过 USART6 单线半双工接口控制宇树 S288 电机。应用任务提交一次目标，后台任务持续收发控制帧和反馈帧。当前实例控制一台电机，支持速度、绝对位置、力矩和混合控制。

## 在 Keil 中试运行

1. 打开 [Keil 工程](MDK-ARM/rubbish.uvprojx)。核对 [USART6 配置](Core/Src/usart.c) 和板上的接口电路。PC6 通过 USART6_TX 进行单线收发，串口为 6 Mbps、8N1。接线前请按硬件手册核对电平、供电和引脚。
2. 在 [s288.h](MyLib/s288.h) 中将 `S288_MOTOR_ID` 设为电机实际 ID（0～14，默认 0）。固定 ID 运行时保持 `S288_TEST_MODE` 为 0。
3. 固定电机，确认机构有足够的运动空间并准备好断电措施。工程中的 [MotorControl](MyTask/motorControl.c) 还会使能 RobStride 并发送 M2006 控制帧，单独测试 S288 时请隔离无关执行器。
4. 编译、下载并运行。在 Watch 中添加 `s288_ctrl`、`s288_target` 和 `s288_feedback`。等待应用初始化完成，确认反馈持续更新，且 `correct == 1`、`MError == 0`、`timeout == 0`。
5. 以低速试转为例，先填写 `s288_ctrl.speed = 0.5` 和 `s288_ctrl.kd = 0.5`，最后写入 `s288_ctrl.command = 1`。观察 `s288_ctrl.result` 和实际速度 `s288_feedback.outputSpd`。示例参数需按机构限制调整。
6. 要减速至零，将 `speed` 改为 0 并再次写入 `command = 1`。确认机构已停稳且负载有支撑后，写入 `command = -1` 失能。失能后电机不提供制动或保持力矩。

**应用处理请求后会把 `command` 清零，已接受的目标仍会持续生效。** 只修改参数不会更新目标。`result` 为 1 表示已接受，-1 表示拒绝，0 表示初始状态或已请求失能。实际运动状态请查看反馈。

## 控制接口

在 FreeRTOS 任务中包含 `s288.h`，不要从中断调用。速度、位置和力矩均以电机输出端为准，单位依次为 rad/s、rad 和 N·m。

| Watch 的 command | C 接口 | 说明 |
| --- | --- | --- |
| 1 | `S288_SpeedControl(speed, kd)` | kd > 0。零速时保留阻尼，不锁定位置 |
| 2 | `S288_PositionControl(position, kp, kd)` | kp > 0，kd ≥ 0。绝对位置与 outputPos 同坐标，首次测试宜从当前位置附近开始 |
| 3 | `S288_TorqueControl(torque)` | 纯力矩控制，无速度闭环，空载可能超速 |
| 4 | `S288_MotionControl(torque, speed, position, kp, kd)` | 同时指定前馈力矩、目标速度、绝对位置、刚度和阻尼 |
| -1 | `S288_Disable()` | 清空目标，下一次组帧发送空闲模式 |

四个控制函数返回 1 表示已提交目标，返回 0 表示未就绪或参数非法，原目标也会取消。协议编码范围见 [s288_protocol.h](MyLib/s288_protocol.h)，实际运行还要遵守电机和机构的限制。

### 在应用任务中读取反馈并提交目标

以下函数可由一次启动请求触发。确保只有一个任务负责下发目标，避免与 Watch 调试指令相互覆盖。

```c
#include "s288.h"

uint8_t StartLowSpeed(void)
{
    S288_Feedback fb;
    if (!S288_GetFeedback(&fb) || fb.MError || fb.timeout || !S288_IsReady()) {
        S288_Disable();
        return 0;
    }
    return S288_SpeedControl(0.5f, 0.5f);
}
```

`S288_GetFeedback()` 复制最近一次反馈，返回 1 表示帧有效。可从副本读取 `outputPos`、`outputSpd` 和 `outputTor`。上层应用应在结束运行时调用 `S288_Disable()`。通信失败、电机报错或超时会取消使能，恢复后需要重新提交目标。

## 库文件与移植

| 文件 | 职责 |
| --- | --- |
| [s288.h](MyLib/s288.h) / [s288.c](MyLib/s288.c) | 控制接口、目标管理、就绪判断和 USART6 周期收发 |
| [s288_protocol.h](MyLib/s288_protocol.h) / [s288_protocol.c](MyLib/s288_protocol.c) | J288/S288 协议结构、20 字节指令帧编码和 28 字节反馈帧解码 |
| [s288_crc.h](MyLib/s288_crc.h) | CRC32 查表计算 |
| [freertos.c](Core/Src/freertos.c) | 创建通信任务 S288_Task 和应用任务 MotorControl |
| [motorControl.c](MyTask/motorControl.c) | 通过 S288Control 消费 Watch 请求并调用库接口 |

移植时将两个库源文件加入编译，添加 MyLib 头文件路径，配置 HAL、FreeRTOS 和单线半双工串口。参考 [freertos.c](Core/Src/freertos.c) 创建一次 `S288_Task`。本工程已创建该任务，每轮收发结束后延时 1 ms，实际周期还包括收发和调度时间。

## 通信排查

若不确定 ID，可在只连接一台电机时将 `S288_TEST_MODE` 改为 1，重新编译并下载。任务从配置的 ID 开始轮询 0～14，收到首个有效回复后锁定该 ID，直到复位。确认 ID 后写回 `S288_MOTOR_ID`，关闭测试模式并重新编译下载。

- `s288_diag.detected_id` 为 255 表示尚未识别。查看 `probe_id` 和 `attempts` 确认扫描进度。
- `no_reply` 持续增加时，检查电机供电、接线和单线收发配置。
- `partial`、`uart_errors` 或 `bad_crc` 持续增加时，检查波特率、接口电平和信号质量。
- 对照 `s288_valid_frames` 和 `s288_failed_frames` 的增量判断通信是否稳定。上述诊断变量仅在测试模式下提供。

## 河北科技大学 A&T 机器人战队 · Robocon

1. 为方便维护和更新，各项目从本仓库创建开发分支。
2. 队库更新时，将最新库文件推送到 main 分支。
3. 需要更新队库的开发分支合并 main 分支以获取最新文件。
