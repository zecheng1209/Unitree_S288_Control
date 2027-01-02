/**
 * @file    s288.h
 * @brief   S288 电机控制接口
 * @author  Cui Yang
 * @date    2026-12-30
 * @version 0.5
 *
 * @details
 * 声明电机位置、速度和力矩控制接口，提供反馈数据及 USART6 单次收发接口。
 *
 * @copyright
 * Copyright (c) 2026 河北科技大学机器人队
 */

#ifndef S288_H
#define S288_H

#include <stdint.h>
#include <stddef.h>

#pragma pack(1)
/**
 * @brief 电机模式控制信息
 *
 */
typedef struct
{
    uint8_t id : 4;      // 固定为4位。   电机ID为0~14，15为广播（无返回）
    uint8_t status : 3;  // 固定为3位。   工作模式: 0.锁定 1.FOC闭环 2.编码器校准 3.保留
    uint8_t timeout : 1; // Master->Motor: 0.禁用超时保护 1.开启 （默认1s超时） Motor->Master: 0.没有超时 1.触发超时保护(需要控制位发0清除)
} RIS_Mode_t;            // 控制模式 1Byte

/**
 * @brief 电机状态控制信息
 *
 */
typedef struct
{
    int16_t tor_des; // 电机转子端扭矩 unit: N.m
    int16_t spd_des; // 电机转子端速度 unit: rad/s
    int32_t pos_des; // 电机转子端位置 unit: rad
    int16_t k_pos;   // 电机转子端刚度系数
    int16_t k_spd;   // 电机转子端阻尼系数

} RIS_Comd_t; // 控制参数 12Byte

/**
 * @brief 电机状态反馈信息
 *
 */
typedef struct
{
    int8_t temp;          // 壳体温度: -128~127°C
    uint8_t sensor;       // 绕组温度: 0-255°C
    uint8_t vol;          // 电机端电压 0-127.5V 255表示127.5V
    int16_t torque;       // 电机转子端扭矩 unit: N.m
    int16_t speed;        // 电机转子端速度 unit: rad/s
    int32_t pos;          // 电机转子端位置 unit: rad
    uint32_t MError;      // 电机错误标识
    uint16_t OutPos : 13; // 扩展传感器数据（输出端位置）
    uint16_t ExFlag : 3;  // 扩展标志位（警告码）
    uint8_t ExSensor2;    // 保留位
    uint8_t ExCom;        // 扩展通信位
} RIS_Fbk_t;              // 状态数据 19Byte

/**
 * @brief 控制数据包格式
 *
 */
typedef struct
{
    uint8_t head[2]; // 包头 参与CRC校验 2Byte
    RIS_Mode_t mode; // 电机控制模式  1Byte
    uint8_t res;     // 保留位  1Byte
    RIS_Comd_t comd; // 电机期望数据 12Byte
    uint32_t CRC32;  // CRC32          4Byte

} ControlData_t; // 主机控制命令     20Byte

/**
 * @brief 电机反馈数据包格式
 *
 */
typedef struct
{
    uint8_t NoUse[2]; // 通信中不存在，为了使结构体4字节对齐2Byte
    uint8_t head[2];  // 包头  不参与CRC校验 2Byte
    RIS_Mode_t mode;  // 电机控制模式  1Byte
    RIS_Fbk_t fbk;    // 电机反馈数据 19Byte
    uint32_t CRC32;   // CRC32          4Byte

} RecvData_t; // 电机返回数据     结构体大小28Byte，实际返回数据大小26Byte

#pragma pack()

/// @brief 电机指令结构体
typedef struct
{
    unsigned short id;      // 电机ID，15代表全部电机
    unsigned short mode;    // 0:空闲 1:FOC控制 2:电机标定
    unsigned short timeout; // Master->Motor: 0.禁用超时保护 1.开启 （默认1s超时）
    float outputTor;        // 电机输出端力矩(Nm)
    float outputSpd;        // 电机输出端速度(rad/s)
    float outputPos;        // 电机输出端位置(rad)
    float Kp;               // 输出端刚度系数(0-2128.523254)
    float Kd;               // 输出端阻尼系数(0-21.285233)

    ControlData_t motor_send_data; // 电机发送数据结构体

} S288_Command;

/// @brief 电机反馈结构体
typedef struct
{
    uint16_t rxlen;         // 从串口接收到的字节长度
    unsigned char motor_id; // 电机ID
    unsigned char mode;     // 0:空闲 1:FOC控制 2:电机标定
    unsigned short timeout; // Motor->Master: 0.没有超时 1.触发超时保护(需要控制位发0清除)
    int8_t Temp;            // 壳体温度: -128~127°C
    uint8_t sensor;         // 绕组温度: 0-255°C
    float vol;              // 电机端电压 0-127.5V 255表示127.5V
    uint32_t MError;        // 错误码
    uint16_t MWarn;         // 警告码
    float ExPos;            // 输出端位置传感器(rad)
    float outputTor;        // 当前实际电机输出端力矩(Nm)
    float outputSpd;        // 当前实际电机输出端速度(rad/s)
    float outputPos;        // 当前电机输出端位置(rad)
    int correct;            // 接收数据是否完整(1完整，0不完整)

    RecvData_t motor_recv_data; // 电机接收数据结构体

} S288_Feedback;

#define S288_PI 3.14159265358979323846
#define S288_RATIO (70070.0f / 243.0f) // 电机减速比

/* 输出端协议编码范围，实际运行还需遵守电机和机构的限制。 */
#define S288_TOR_MIN (-36.9093f)
#define S288_TOR_MAX 36.908174f
#define S288_SPD_MAX 278.90143f
#define S288_POS_MAX 1428.018898f
#define S288_KP_MAX 2128.523254f
#define S288_KD_MAX 21.285233f

#define S288_MOTOR_ID 0U  /* Fixed ID, or first address in test mode */
#ifndef S288_TEST_MODE
#define S288_TEST_MODE 0  /* 1: enable ID scan and diagnostic counters */
#endif

#define S288_ID_UNKNOWN 255U
#if S288_TEST_MODE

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

typedef enum {
    S288_SEARCH_IDLE,
    S288_SEARCH_BUSY,
    S288_SEARCH_FOUND,
    S288_SEARCH_FAILED
} S288_SearchStatus;

/** @brief 单电机失能后调用一次，返回 1 表示已提交双速率搜索。 */
uint8_t S288_SearchID(void);
S288_SearchStatus S288_GetSearchStatus(void);
/** @brief 最近确认的通信参数，未知时分别返回 S288_ID_UNKNOWN 和 0。
 * 掉线保留缓存，当前控制就绪状态请检查 S288_IsReady()。 */
uint8_t S288_GetID(void);
uint32_t S288_GetBaudRate(void);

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

typedef enum {
    S288_CONFIG_IDLE,
    S288_CONFIG_BUSY,
    S288_CONFIG_OK,
    S288_CONFIG_FAILED
} S288_ConfigStatus;

/** @brief 单电机、已失能且就绪时提交。save 为本次客户端标记和秒时间各 4 字节。
 * 返回 1 表示已复制请求，完成结果通过 S288_GetConfigStatus 查询。
 * 失败后需核实实际地址及速率，重新上电前同步工程启动参数。 */
uint8_t S288_SetID(uint32_t newId, const uint8_t save[8]);//  SET id

uint8_t S288_SetBaudRate(uint32_t baud, const uint8_t save[8]);//  SET BaudRate

S288_ConfigStatus S288_GetConfigStatus(void);

/** @brief 执行一轮收发或配置，仅由 MyTask 中的 S288_Task 调用。 */
void S288_Transmit(void);

#endif
