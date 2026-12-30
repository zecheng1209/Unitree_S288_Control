#include "s288.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

#if S288_MOTOR_ID > 14
#error A unicast motor ID is required
#endif

typedef char CheckTxSize[(sizeof(ControlData_t) == 20) ? 1 : -1];
typedef char CheckRxSize[(sizeof(RecvData_t) == 28) ? 1 : -1];

volatile S288_Target s288_target;
volatile S288_Feedback s288_feedback;
#if S288_TEST_MODE
volatile uint32_t s288_valid_frames;
volatile uint32_t s288_failed_frames;
volatile S288_Diagnostics s288_diag = { S288_ID_UNKNOWN };
#endif

/* 仅在收发任务发布反馈时更新，首帧到达前禁止使能。 */
static uint8_t ready;

uint8_t S288_IsReady(void)
{
    uint8_t result;
    taskENTER_CRITICAL();
    result = ready;
    taskEXIT_CRITICAL();
    return result;
}

uint8_t S288_GetFeedback(S288_Feedback *feedback)
{
    if (feedback == NULL) return 0;
    taskENTER_CRITICAL();
    *feedback = s288_feedback;
    taskEXIT_CRITICAL();
    return feedback->correct != 0;
}

void S288_Disable(void)
{
    const S288_Target idle = {0};
    taskENTER_CRITICAL();
    s288_target = idle;
    taskEXIT_CRITICAL();
}

uint8_t S288_MotionControl(float torque, float speed, float position, float kp, float kd)
{
    S288_Target target = {torque, speed, position, kp, kd, 1U};
    uint8_t accepted;

    /* 超出协议量程时取消目标，避免位置或增益被静默截断。 */
    if (!(torque >= S288_TOR_MIN && torque <= S288_TOR_MAX &&
          speed >= -S288_SPD_MAX && speed <= S288_SPD_MAX &&
          position >= -S288_POS_MAX && position <= S288_POS_MAX &&
          kp >= 0 && kp <= S288_KP_MAX && kd >= 0 && kd <= S288_KD_MAX)) {
        S288_Disable();
        return 0;
    }

    taskENTER_CRITICAL();
    accepted = ready;
    if (accepted) s288_target = target;
    else s288_target.enable = 0;
    taskEXIT_CRITICAL();
    return accepted;
}

uint8_t S288_SpeedControl(float speed, float kd)
{
    if (kd <= 0) {
        S288_Disable();
        return 0;
    }
    return S288_MotionControl(0, speed, 0, 0, kd);
}

uint8_t S288_PositionControl(float position, float kp, float kd)
{
    if (kp <= 0) {
        S288_Disable();
        return 0;
    }
    return S288_MotionControl(0, 0, position, kp, kd);
}

uint8_t S288_TorqueControl(float torque)
{
    return S288_MotionControl(torque, 0, 0, 0, 0);
}

/** @brief 收发一帧，校验帧头、CRC 和电机 ID。 */
static int exchange(S288_Command *cmd, S288_Feedback *feedback)
{
    UART_HandleTypeDef *const uart = &huart6;
    uint8_t *rx = (uint8_t *)&feedback->motor_recv_data + 2;
    const uint16_t length = sizeof(RecvData_t) - 2;
    uint32_t start;
    uint32_t sr;
    HAL_StatusTypeDef tx;

    S288_Encode(cmd);
    feedback->correct = 0;
    feedback->rxlen = 0;
    /* Suppress local echo. Blocking transmit waits for the last stop bit. */
    CLEAR_BIT(uart->Instance->CR1, USART_CR1_RE);
    __HAL_UART_CLEAR_OREFLAG(uart);
    tx = HAL_UART_Transmit(uart, (uint8_t *)&cmd->motor_send_data,
                           sizeof(ControlData_t), 1);
    SET_BIT(uart->Instance->CR1, USART_CR1_RE);
    if (tx != HAL_OK) {
#if S288_TEST_MODE
        ++s288_diag.tx_errors;
#endif
        return 0;
    }

    /* One byte every 1.67 us. Read the fixed-length reply without
       waiting for IDLE or calling the HAL on each received byte. */
    start = HAL_GetTick();
    while (feedback->rxlen < length) {
        sr = uart->Instance->SR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
            __HAL_UART_CLEAR_OREFLAG(uart);
#if S288_TEST_MODE
            s288_diag.last_error_sr = sr;
            ++s288_diag.uart_errors;
#endif
            return 0;
        }
        if (sr & USART_SR_RXNE)
            rx[feedback->rxlen++] = (uint8_t)uart->Instance->DR;
        else if (HAL_GetTick() - start > 1U) {
#if S288_TEST_MODE
            if (feedback->rxlen == 0) ++s288_diag.no_reply;
            else ++s288_diag.partial;
#endif
            return 0;
        }
    }
    S288_Decode(feedback);
    if (!feedback->correct) {
#if S288_TEST_MODE
        if (rx[0] != 0xFC || rx[1] != 0xEE) ++s288_diag.bad_header;
        else ++s288_diag.bad_crc;
#endif
        return 0;
    }
    if (feedback->motor_id != cmd->id) {
#if S288_TEST_MODE
        ++s288_diag.wrong_id;
#endif
        feedback->correct = 0;
    }
    return feedback->correct;
}

void S288_Task(void *argument)
{
    S288_Feedback feedback = {0};
#if S288_TEST_MODE
    uint8_t id = S288_MOTOR_ID;
    int found = 0;
#endif
    int valid;
    (void)argument;
    for (;;) {
        S288_Command cmd = {0};
#if S288_TEST_MODE
        s288_diag.probe_id = id;
        ++s288_diag.attempts;
        cmd.id = id;
#else
        cmd.id = S288_MOTOR_ID;
#endif
        /* 一次读取完整目标，串口等待期间允许其他任务运行。 */
        taskENTER_CRITICAL();
        if (ready && s288_target.enable == 1U) {
            cmd.mode = 1;
            cmd.timeout = 1;
            cmd.outputTor = s288_target.outputTor;
            cmd.outputSpd = s288_target.outputSpd;
            cmd.outputPos = s288_target.outputPos;
            cmd.Kp = s288_target.Kp;
            cmd.Kd = s288_target.Kd;
        } else {
            s288_target.enable = 0;
        }

        taskEXIT_CRITICAL();

        valid = exchange(&cmd, &feedback);
        taskENTER_CRITICAL();
        if (valid) {
#if S288_TEST_MODE
            if (!found) {
                /* Stay on this motor until reset, even if the cable drops. */
                s288_target.enable = 0;
                s288_diag.detected_id = id;
                found = 1;
            }
            ++s288_valid_frames;
#endif
            ready = (feedback.MError == 0 && feedback.timeout == 0);
        } else {
#if S288_TEST_MODE
            ++s288_failed_frames;
            if (!found) id = (id == 14U) ? 0U : id + 1U;
#endif
            ready = 0;
        }
        if (!ready)
            s288_target.enable = 0;
        s288_feedback = feedback;
        taskEXIT_CRITICAL();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
