/**
 * @file    s288.h
 * @brief   S288 电机控制接口
 * @author  Cui Yang
 * @date    2026-12-30
 * @version 0.3
 *
 * @details
 * 声明电机位置、速度和力矩控制接口，提供反馈数据及 USART6 周期收发任务入口。
 *
 * @copyright
 * Copyright (c) 2026 河北科技大学机器人队
 */

#ifndef S288_H
#define S288_H

#include "s288_protocol.h"

#define S288_MOTOR_ID 0U  /* Fixed ID, or first address in test mode */
#ifndef S288_TEST_MODE
#define S288_TEST_MODE 0  /* 1: enable ID scan and diagnostic counters */
#endif

#if S288_TEST_MODE
#define S288_ID_UNKNOWN 255U

typedef struct {
    uint32_t detected_id;  /* 255 until a matching, CRC-valid reply */
    uint32_t probe_id;
    uint32_t attempts;
    uint32_t tx_errors;
    uint32_t no_reply;
    uint32_t partial;
    uint32_t uart_errors;
    uint32_t last_error_sr;
    uint32_t bad_header;
    uint32_t bad_crc;
    uint32_t wrong_id;
} S288_Diagnostics;

extern volatile S288_Diagnostics s288_diag;
extern volatile uint32_t s288_valid_frames;
extern volatile uint32_t s288_failed_frames;
#endif

typedef struct {
    float outputTor;  /* Nm */
    float outputSpd;  /* rad/s */
    float outputPos;  /* rad */
    float Kp;
    float Kd;
    uint32_t enable;
} S288_Target;

extern volatile S288_Target s288_target;
extern volatile S288_Feedback s288_feedback;

/**
 * 以下接口供 FreeRTOS 任务调用，不在中断中调用。工程已启动 S288_Task。
 * 控制函数返回 1 表示目标已提交，任务将周期发送，直到新指令、失能或通信故障。
 * 返回 0 表示未就绪或参数非法，取消原目标。故障恢复后需重新下发。
 * 例：S288_SpeedControl(0.5f, 0.5f)；需要退出控制时调用 S288_Disable()。
 */

/** @brief 最近一帧有效、无电机错误且未超时返回 1，未使能时也可就绪。 */
uint8_t S288_IsReady(void);

/** @brief 复制最近一次反馈。返回 1 表示帧有效，仍需检查 MError 和 timeout。 */
uint8_t S288_GetFeedback(S288_Feedback *feedback);

/** @brief 混合控制，依次指定输出端前馈力矩(N·m)、速度(rad/s)、绝对位置(rad)、刚度和阻尼。 */
uint8_t S288_MotionControl(float torque, float speed, float position, float kp, float kd);

/** @brief 速度控制，speed 单位 rad/s，kd > 0。速度设为 0 时保留阻尼，不锁定位置。 */
uint8_t S288_SpeedControl(float speed, float kd);

/** @brief 绝对位置控制，position 单位 rad，与反馈 outputPos 同坐标，kp > 0，kd >= 0。 */
uint8_t S288_PositionControl(float position, float kp, float kd);

/** @brief 纯力矩控制，torque 单位 N·m，无速度闭环，空载时注意防止超速。 */
uint8_t S288_TorqueControl(float torque);

/** @brief 清空目标，下一次组帧发送空闲模式。失能后不提供制动或保持力矩。 */
void S288_Disable(void);

/** @brief USART6 周期收发任务，由 freertos.c 创建一次。 */
void S288_Task(void *argument);

#endif
