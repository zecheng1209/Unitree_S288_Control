# Unitree S288 电机控制程序

本工程使用 STM32F407VET6、STM32 HAL 和 FreeRTOS，通过 USART6 单线半双工控制一台宇树 S288。支持速度、绝对位置、力矩和混合控制。

**上电后 S288 默认保持失能，通信任务持续发送空闲帧并读取反馈。** 要让电机运动，在 [motorControl.c](MyTask/motorControl.c) 的 `MotorControl()` 中按应用事件调用控制接口。工程没有自动试转或自动改写电机参数的逻辑。

## 控制程序如何运行

| 任务 | 执行节奏 | 职责 |
| --- | --- | --- |
| `MotorControl` | 初始化后按 2 ms 周期运行 | 处理应用逻辑。在这里根据启动、目标变化或停止事件调用库函数 |
| `S288_Task` | 每轮收发结束后延时 1 ms | 调用 `S288_Transmit()`，发送当前目标、接收反馈，并处理搜索和配置请求 |

两个任务都在 [freertos.c](Core/Src/freertos.c) 中创建。实际通信周期还包含收发和调度时间。应用层无需再次创建任务、调用 `S288_Transmit()` 或注册串口接收回调。

## 控制接口

在 FreeRTOS 任务中包含 `s288.h`，不要从中断调用。速度、位置和力矩均以电机输出端为准，单位依次为 rad/s、rad 和 N·m。

| C 接口 | 说明 |
| --- | --- |
| `S288_SpeedControl(speed, kd)` | kd > 0。零速时保留阻尼，不锁定位置 |
| `S288_PositionControl(position, kp, kd)` | kp > 0，kd ≥ 0。绝对位置与 outputPos 同坐标，首次测试宜从当前位置附近开始 |
| `S288_TorqueControl(torque)` | 纯力矩控制，无速度闭环，空载可能超速 |
| `S288_MotionControl(torque, speed, position, kp, kd)` | 同时指定前馈力矩、目标速度、绝对位置、刚度和阻尼 |
| `S288_Disable()` | 清空目标，下一次组帧发送空闲模式 |

四个控制函数返回 1 表示已提交目标，返回 0 表示未就绪或参数非法，原目标也会取消。协议编码范围见 [s288.h](MyLib/s288.h)，实际运行还要遵守电机和机构的限制。

### 在应用任务中读取反馈并提交目标

以下函数可由一次启动请求触发。确保只有一个任务负责下发目标。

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

### 如何切换控制模式和停止

以下调用分别对应不同的控制事件。每次只选择需要的一项，参数仅用于说明单位和顺序。

| 应用事件 | 示例调用 | 效果 |
| --- | --- | --- |
| 开始低速运行 | `S288_SpeedControl(0.5f, 0.5f)` | 目标速度为 0.5 rad/s |
| 保持当前位置 | `S288_PositionControl(fb.outputPos, 1.0f, 0.1f)` | 用刚读取的有效反馈位置作为目标，切换时应已停稳 |
| 施加力矩 | `S288_TorqueControl(0.1f)` | 输出端目标力矩为 0.1 N·m，需限制机构行程和速度 |
| 位置控制叠加前馈力矩 | `S288_MotionControl(0.1f, 0.0f, fb.outputPos, 1.0f, 0.1f)` | 在当前位置叠加 0.1 N·m 前馈力矩 |
| 请求零速 | `S288_SpeedControl(0.0f, 0.5f)` | 保留速度阻尼，观察实际速度确认是否停稳 |
| 失能 | `S288_Disable()` | 清空目标，下一轮发送空闲帧，负载需另有支撑 |

**固定目标只需提交一次。** 后台会持续发送最后接受的目标。若应用循环每 2 ms 无条件重发启动指令，通信恢复后可能自动重新使能。建议仅在收到新的启动请求时恢复运动。

### 反馈从哪里来

普通控制时，`S288_Transmit()` 调用 `exchange()`，先编码 20 字节请求，再由 `transfer()` 发送并轮询 USART6 接收 26 字节回包。`S288_Decode()` 检查长度、帧头和 CRC，随后 `exchange()` 核对 ID。应用层通过 `S288_GetFeedback(&fb)` 读取一份完整副本。

| 读取项 | 含义 |
| --- | --- |
| `fb.motor_id` | 本次反馈的电机 ID |
| `fb.outputPos`、`fb.outputSpd`、`fb.outputTor` | 输出端位置（rad）、速度（rad/s）、力矩（N·m） |
| `fb.correct` | 1 表示反馈帧有效。读取失败时不要使用副本中的运动数据 |
| `fb.MError`、`fb.timeout` | 电机错误和超时标志，两者均为 0 才满足就绪条件 |
| `S288_IsReady()` | 当前是否允许提交运动目标，返回 1 时电机仍可能处于失能状态 |

## 搜索单台电机

普通模式下即可使用。确认总线只接一台电机，机构已停稳并失能。在应用任务中调用一次 `S288_SearchID()`，返回 1 表示已提交，0 表示仍使能或有搜索、配置正在执行。不要在周期循环中重复提交。

`S288_Task` 从当前地址开始轮询 0～14，先用当前速率，再试另一档（6 Mbps 或 4 Mbps）。切换时修改 STM32 的 `huart6.Init.BaudRate` 并调用 `HAL_HalfDuplex_Init(&huart6)`。搜索只发送空闲帧，不写电机参数。收到首个通过校验的回复后沿用该地址和速率，全部失败则尝试恢复原串口速率。

用 `S288_GetSearchStatus()` 查看上一次搜索状态。初始为 `S288_SEARCH_IDLE`，执行中为 `S288_SEARCH_BUSY`，结束为 `S288_SEARCH_FOUND` 或 `S288_SEARCH_FAILED`。提交配置后搜索状态重置。

`S288_GetID()` 和 `S288_GetBaudRate()` 读取最近确认的 ID 和通信速率（bit/s），未知时分别返回 255 和 0。普通通信也会更新缓存，掉线后仍保留。下发运动前检查 `S288_IsReady()`。

## 修改电机 ID 和波特率（待实机验证）

只接一台电机，配置会广播停止。先确认当前 ID 和速率能正常通信，支撑负载，停稳后调用 `S288_Disable()` 失能。确认新 ID 无冲突。配置期间由 S288_Task 独占串口，不接受运动请求。

调用前准备 `uint8_t save[8]`（本次会话的 4 字节客户端标记及 4 字节小端秒时间），按需调用下列接口一次。全零载荷会被拒绝。客户端标记生成规则和设备校验要求尚未确认，没有有效数据时请勿写入。不要使用离线测试载荷。

| 目标字段 | 任务接口 |
|---|---|
| newId，0～14，须与当前 ID 不同 | `S288_SetID(newId, save)` |
| baud，4000000 或 6000000 | `S288_SetBaudRate(baud, save)` |

返回 1 仅表示请求已提交。调用 `S288_GetConfigStatus()`，0 空闲，1 执行中，2 已完成并收到停止反馈，3 失败。失败时设置可能已部分生效，先核实实际 ID 和速率。当前实现从已就绪的连接开始，不自动探测速率。

成功后运行中的任务会跟随新参数。同步修改 s288.h 的 S288_MOTOR_ID 或 Core/Src/usart.c 和 rubbish.ioc 的 USART6 启动速率，重新编译下载，断电重启核对持久化。

## 库文件与移植

| 文件 | 职责 |
| --- | --- |
| [s288.h](MyLib/s288.h) / [s288.c](MyLib/s288.c) | 控制接口、协议编解码、参数配置和 USART6 单轮收发 |
| [s288_crc.h](MyLib/s288_crc.h) | CRC32 查表计算 |
| [freertos.c](Core/Src/freertos.c) | 创建通信任务 S288_Task 和应用任务 MotorControl |
| [motorControl.c](MyTask/motorControl.c) | 独立的 S288_Task 循环调用 S288_Transmit |

移植时将 s288.c 加入编译并移植 motorControl.c 中的 S288_Task，添加 MyLib 头文件路径，配置 HAL、FreeRTOS 和单线半双工串口。参考 [freertos.c](Core/Src/freertos.c) 创建一次 `S288_Task`。本工程已创建该任务，每轮收发结束后延时 1 ms，实际周期还包括收发和调度时间。

## 通信排查

日常搜索使用 `S288_SearchID()` 即可。需要诊断计数时，可在只连接一台电机时将 `S288_TEST_MODE` 改为 1，重新编译并下载。测试模式上电后仅在当前串口速率下从配置的 ID 开始轮询 0～14，收到首个有效回复后锁定该 ID，直至显式重新搜索、修改配置或复位。确认 ID 后写回 `S288_MOTOR_ID`，关闭测试模式并重新编译下载。

- `s288_diag.detected_id` 为 255 表示尚未识别。查看 `probe_id` 和 `attempts` 确认扫描进度。
- `no_reply` 持续增加时，检查电机供电、接线和单线收发配置。
- `partial`、`uart_errors` 或 `bad_crc` 持续增加时，检查波特率、接口电平和信号质量。
- 对照 `s288_valid_frames` 和 `s288_failed_frames` 的增量判断通信是否稳定。上述诊断变量仅在测试模式下提供。

## 河北科技大学 A&T 机器人战队 · Robocon

1. 为方便维护和更新，各项目从本仓库创建开发分支。
2. 队库更新时，将最新库文件推送到 main 分支。
3. 需要更新队库的开发分支合并 main 分支以获取最新文件。
