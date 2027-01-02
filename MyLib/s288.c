#include "s288.h"
#include "s288_crc.h"

/* ==================== 运动协议编解码 ==================== */
#define SATURATE(_IN, _MIN, _MAX) \
	{                             \
		if ((_IN) < (_MIN))       \
			(_IN) = (_MIN);       \
		else if ((_IN) > (_MAX))  \
			(_IN) = (_MAX);       \
	}

/// @brief 将发送给电机的浮点参数(输出端数据)转换为定点类型参数
/// @param motor_s 要转换的电机指令结构体
static void S288_Encode(S288_Command *motor_s)
{
	motor_s->motor_send_data.head[0] = 0xFE;
	motor_s->motor_send_data.head[1] = 0xEE;

	if (motor_s->id > 15) motor_s->id = 15;
	if (motor_s->mode > 1) motor_s->mode = 1;
	if (motor_s->timeout > 1) motor_s->timeout = 1;
	SATURATE(motor_s->Kp, 0.0f, S288_KP_MAX);
	SATURATE(motor_s->Kd, 0.0f, S288_KD_MAX);
	SATURATE(motor_s->outputTor, S288_TOR_MIN, S288_TOR_MAX);
	SATURATE(motor_s->outputSpd, -S288_SPD_MAX, S288_SPD_MAX);
	SATURATE(motor_s->outputPos, -S288_POS_MAX, S288_POS_MAX);

	motor_s->motor_send_data.mode.id = motor_s->id;
	motor_s->motor_send_data.mode.status = motor_s->mode;
	motor_s->motor_send_data.mode.timeout = motor_s->timeout;
	motor_s->motor_send_data.comd.k_pos = motor_s->Kp / (S288_RATIO * S288_RATIO) * 1280000.0f;
	motor_s->motor_send_data.comd.k_spd = motor_s->Kd / (S288_RATIO * S288_RATIO) * 128000000.0f;
	motor_s->motor_send_data.comd.pos_des = (double)(motor_s->outputPos * S288_RATIO * 32768.0f) / S288_PI / 2.0f;
	motor_s->motor_send_data.comd.spd_des = (double)(motor_s->outputSpd * S288_RATIO * 2.560f) / S288_PI / 2.0f;
	motor_s->motor_send_data.comd.tor_des = motor_s->outputTor / S288_RATIO * 256000.0f;
	motor_s->motor_send_data.CRC32 = crc32_lookup_byte_by_byte((uint8_t *)&motor_s->motor_send_data, sizeof(motor_s->motor_send_data) - 4);
}

/// @brief 将接收到的定点类型原始数据转换为浮点参数类型(输出端数据)
/// @param motor_r 要转换的电机反馈结构体
static void S288_Decode(S288_Feedback *motor_r)
{
	if (motor_r->rxlen != (sizeof(motor_r->motor_recv_data) - 2))
	{
		motor_r->correct = 0;
		return;
	}

	if (motor_r->motor_recv_data.head[0] != 0xFC || motor_r->motor_recv_data.head[1] != 0xEE)
	{
		motor_r->correct = 0;
		return;
	}

	if (motor_r->motor_recv_data.CRC32 !=
		crc32_lookup_byte_by_byte((uint8_t *)&motor_r->motor_recv_data.mode, sizeof(motor_r->motor_recv_data) - 8))
	{
		motor_r->correct = 0;
		return;
	}
	else
	{
		motor_r->motor_id = motor_r->motor_recv_data.mode.id;
		motor_r->mode = motor_r->motor_recv_data.mode.status;
		motor_r->timeout = motor_r->motor_recv_data.mode.timeout;
		motor_r->Temp = motor_r->motor_recv_data.fbk.temp;
		motor_r->sensor = motor_r->motor_recv_data.fbk.sensor;
		motor_r->vol = (float)motor_r->motor_recv_data.fbk.vol / 2.0f;
		motor_r->MError = motor_r->motor_recv_data.fbk.MError;
		motor_r->MWarn = motor_r->motor_recv_data.fbk.ExFlag;
		motor_r->ExPos = 2 * S288_PI * ((float)motor_r->motor_recv_data.fbk.OutPos) / 8192.0f;
		motor_r->outputSpd = (double)((float)motor_r->motor_recv_data.fbk.speed / 2.56f) * 2 * S288_PI / S288_RATIO;
		motor_r->outputTor = ((float)motor_r->motor_recv_data.fbk.torque) / 256000.0f * S288_RATIO;
		motor_r->outputPos = 2 * S288_PI * ((float)motor_r->motor_recv_data.fbk.pos) / 32768.0f / S288_RATIO;
		motor_r->correct = 1;
		return;
	}
}

#undef SATURATE

#ifndef S288_PROTOCOL_ONLY
#include <string.h>
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

#if S288_MOTOR_ID > 14
#error A unicast motor ID is required
#endif

/* ==================== 驱动状态和控制接口 ==================== */
typedef struct {
    uint8_t bytes[28];
    size_t len;
} Config288Frame;

typedef enum {
    CFG288_READ_CONTEXT,  /* 读 16 字节，配合下一步使用 */
    CFG288_ECHO_CONTEXT,  /* 传入上一步校验通过的 16 字节响应载荷 */
    CFG288_WRITE_ID,      /* value 为新 ID */
    CFG288_READ_BAUD,
    CFG288_WRITE_BAUD,    /* value 的单位为 bit/s */
    CFG288_SAVE,          /* data 为本次会话的 8 字节保存载荷 */
    CFG288_RESTART
} Config288Op;

/* 配置流程用到的三种控制格式帧。仅广播停止使用 ID 15。 */
typedef enum {
    CFG288_STOP,
    CFG288_RESET,
    CFG288_VERSION
} Config288Control;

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
static uint8_t id = S288_MOTOR_ID;
static volatile S288_ConfigStatus configStatus;
static Config288Op operation;
static uint32_t configValue;
static uint8_t saveData[8];
static volatile S288_SearchStatus searchStatus;
static volatile uint8_t confirmedId = S288_ID_UNKNOWN;
static volatile uint32_t confirmedBaud;

static void recordLink(uint8_t address, uint32_t baud)
{
    confirmedId = address;
    confirmedBaud = baud;
#if S288_TEST_MODE
    s288_diag.detected_id = address;
#endif
}

uint8_t S288_GetID(void)
{
    return confirmedId;
}

uint32_t S288_GetBaudRate(void)
{
    return confirmedBaud;
}

S288_SearchStatus S288_GetSearchStatus(void)
{
    return searchStatus;
}

uint8_t S288_SearchID(void)
{
    uint8_t accepted = 0;
    taskENTER_CRITICAL();
    if (!s288_target.enable && configStatus != S288_CONFIG_BUSY &&
        searchStatus != S288_SEARCH_BUSY) {
        ready = 0;
        s288_feedback.correct = 0;
        recordLink(S288_ID_UNKNOWN, 0);
        searchStatus = S288_SEARCH_BUSY;
        accepted = 1;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

S288_ConfigStatus S288_GetConfigStatus(void)
{
    return configStatus;
}

static uint8_t submitConfig(Config288Op op, uint32_t value, const uint8_t *save)
{
    uint8_t accepted = 0;
    taskENTER_CRITICAL();
    if (save && memcmp(save, (const uint8_t[8]){0}, 8) != 0 &&
        ready && !s288_target.enable && configStatus != S288_CONFIG_BUSY &&
        (op != CFG288_WRITE_ID || value != id)) {
        operation = op;
        configValue = value;
        memcpy(saveData, save, sizeof(saveData));
        recordLink(S288_ID_UNKNOWN, 0);
        searchStatus = S288_SEARCH_IDLE;
        ready = 0;
        s288_feedback.correct = 0;
        configStatus = S288_CONFIG_BUSY;
        accepted = 1;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint8_t S288_SetID(uint32_t newId, const uint8_t save[8])
{
    if (newId > 14U) return 0;
    return submitConfig(CFG288_WRITE_ID, newId, save);
}

uint8_t S288_SetBaudRate(uint32_t baud, const uint8_t save[8])
{
    if (baud != 4000000U && baud != 6000000U) return 0;
    return submitConfig(CFG288_WRITE_BAUD, baud, save);
}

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

/* ==================== USART6 收发 ==================== */
static int transfer(uint8_t *data, uint16_t size, uint8_t *rx, uint16_t length,
                    uint16_t *received, uint32_t timeout)
{
    UART_HandleTypeDef *const uart = &huart6;
    uint32_t start;
    uint32_t sr;
    HAL_StatusTypeDef tx;

    *received = 0;
    /* Suppress local echo. Blocking transmit waits for the last stop bit. */
    CLEAR_BIT(uart->Instance->CR1, USART_CR1_RE);
    __HAL_UART_CLEAR_OREFLAG(uart);
    tx = HAL_UART_Transmit(uart, data, size, 1);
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
    while (*received < length) {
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
            rx[(*received)++] = (uint8_t)uart->Instance->DR;
        else if (HAL_GetTick() - start > timeout) {
#if S288_TEST_MODE
            if (*received == 0) ++s288_diag.no_reply;
            else ++s288_diag.partial;
#endif
            return 0;
        }
    }
    return 1;
}

static int exchange(S288_Command *cmd, S288_Feedback *feedback)
{
    uint8_t *rx = (uint8_t *)&feedback->motor_recv_data + 2;
    S288_Encode(cmd);
    feedback->correct = 0;
    if (!transfer((uint8_t *)&cmd->motor_send_data, sizeof(ControlData_t),
                  rx, sizeof(RecvData_t) - 2, &feedback->rxlen, 1)) return 0;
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

/* ==================== 电机参数配置 ==================== */
static void put32(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(x >> (8 * i));
}

static int crcOK(const uint8_t *p, size_t n)
{
    uint8_t expected[4];
    put32(expected, crc32_lookup_byte_by_byte(p, n - 4));
    return memcmp(expected, p + n - 4, 4) == 0;
}

static int Config288_Build(Config288Frame *tx, unsigned id, Config288Op op,
                    uint32_t value, const uint8_t *data, size_t dataLen)
{
    if (!tx) return 0;
    tx->len = 0;
    if (id > 14) return 0;
    uint8_t code, addr;
    uint8_t payload[16] = {0};
    switch (op) {
    case CFG288_READ_CONTEXT:
        code = 0x80; addr = 0x20;
        memset(payload, 0xAA, 16);
        break;
    case CFG288_ECHO_CONTEXT:
        if (!data || dataLen != 16) return 0;
        code = 0x81; addr = 0x10;
        memcpy(payload, data, 16);
        break;
    case CFG288_WRITE_ID:
        if (value > 14 || value == id) return 0;
        code = 0x01; addr = 0x04;
        payload[0] = (uint8_t)value;
        break;
    case CFG288_READ_BAUD:
        code = 0; addr = 0x0E;
        memset(payload, 0xAA, 8);
        break;
    case CFG288_WRITE_BAUD:
        if (value != 4000000 && value != 6000000) return 0;
        code = 0x01; addr = 0x0E;
        payload[0] = (uint8_t)(value / 100000);
        break;
    case CFG288_SAVE:
        if (!data || dataLen != 8) return 0;
        code = 0x02; addr = 0;
        memcpy(payload, data, 8);
        break;
    case CFG288_RESTART:
        code = 0x04; addr = 0;
        memset(payload, 0xAA, 8);
        break;
    default:
        return 0;
    }
    const size_t n = (code & 0x80) ? 16 : 8;
    uint8_t *p = tx->bytes;
    p[0] = 0xFE; p[1] = 0xEE;
    p[2] = p[4] = (uint8_t)(0xF0 | id);
    p[3] = p[7] = 0;
    p[5] = code; p[6] = addr;
    memcpy(p + 8, payload, n);
    put32(p + 8 + n, crc32_lookup_byte_by_byte(p, 8 + n));
    tx->len = 12 + n;
    return 1;
}

static int replyOK(unsigned id, const uint8_t *rx, size_t len, size_t expected)
{
    return id <= 14 && rx && len == expected && rx[0] == 0xFC && rx[1] == 0xEE
        && (rx[2] & 15) == id && crcOK(rx + 2, len - 2);
}

static const uint8_t *Config288_Check(const Config288Frame *tx, const uint8_t *rx, size_t len)
{
    if (!tx || (tx->len != 20 && tx->len != 28)) return NULL;
    const uint8_t *p = tx->bytes;
    if (p[0] != 0xFE || p[1] != 0xEE || (p[2] & 0xF0) != 0xF0 ||
        p[2] != p[4] || p[3] || !crcOK(p, tx->len)) return NULL;
    if ((p[5] >> 4) != (tx->len == 28 ? 8 : 0)) return NULL;
    if (!replyOK(p[2] & 15, rx, len, tx->len + 6) || !(rx[2] & 0x80) ||
        memcmp(rx + 3, p + 5, 3) != 0) return NULL;
    if (p[5] == 1 && (p[6] == 4 || p[6] == 14) && rx[6] != p[8]) return NULL;
    return rx + 6;
}

static int Config288_Control(Config288Frame *tx, unsigned id, Config288Control op,
                      unsigned versionTimeoutBit)
{
    if (!tx) return 0;
    tx->len = 0;
    if (id > 15 || (id == 15 && op != CFG288_STOP) || versionTimeoutBit > 1) return 0;
    uint8_t *p = tx->bytes;
    memset(p, 0, 20);
    p[0] = 0xFE; p[1] = 0xEE; p[2] = (uint8_t)id;
    switch (op) {
    case CFG288_STOP:
        break;
    case CFG288_RESET:
        p[2] |= 0x70;
        break;
    case CFG288_VERSION:
        p[2] |= (uint8_t)(0x60 | (versionTimeoutBit << 7));
        p[5] = 0xFE; /* 原始 int16 字段 -512，小端 */
        break;
    default:
        return 0;
    }
    put32(p + 16, crc32_lookup_byte_by_byte(p, 16));
    tx->len = 20;
    return 1;
}

static int Config288_BaudVersionOK(unsigned id, const uint8_t *rx, size_t len)
{
    /* 固件版本在响应中低字节在前，SDK 分别比较四个分量。 */
    return replyOK(id, rx, len, 26) && rx[3] == 0x80 &&
           rx[13] >= 3 && rx[12] >= 0x0A && rx[11] >= 2 && rx[10] >= 0x15;
}

/* 仅由 S288_Task 调用。握手回显先组帧，再复用接收区。 */
static const uint8_t *configExchange(Config288Op op, const uint8_t *data,
                                     size_t size, uint8_t *rx)
{
    Config288Frame tx;
    uint16_t received;
    if (!Config288_Build(&tx, id, op, configValue, data, size)) return NULL;
    if (!transfer(tx.bytes, tx.len, rx, tx.len + 6, &received,
                  op == CFG288_SAVE ? 3000U : 100U)) return NULL;
    return Config288_Check(&tx, rx, received);
}

static int stopped(void)
{
    S288_Command cmd = {0};
    S288_Feedback feedback = {0};
    cmd.id = id;
    return exchange(&cmd, &feedback) && feedback.mode == 0 &&
           !feedback.MError && !feedback.timeout;
}

static int configureMotor(void)
{
    Config288Frame tx;
    uint8_t rx[34];
    uint16_t received;
    const uint8_t *payload;
    unsigned attempt;

    if (!Config288_Control(&tx, 15, CFG288_STOP, 0) ||
        !transfer(tx.bytes, tx.len, NULL, 0, &received, 0)) return 0;
    vTaskDelay(pdMS_TO_TICKS(1));
    if (!stopped()) return 0;
    if (operation == CFG288_WRITE_BAUD) {
        if (!Config288_Control(&tx, id, CFG288_VERSION, 0) ||
            !transfer(tx.bytes, tx.len, rx, 26, &received, 100) ||
            !Config288_BaudVersionOK(id, rx, received)) return 0;
    }
    if (!Config288_Control(&tx, id, CFG288_RESET, 0) ||
        !transfer(tx.bytes, tx.len, NULL, 0, &received, 0)) return 0;
    vTaskDelay(pdMS_TO_TICKS(80));
    payload = configExchange(CFG288_READ_CONTEXT, NULL, 0, rx);
    if (!payload || !configExchange(CFG288_ECHO_CONTEXT, payload, 16, rx)) return 0;

    if (operation == CFG288_WRITE_ID) {
        if (!configExchange(operation, NULL, 0, rx)) return 0;
        /* 写入回包仍用旧 ID，保存和后续轮询都用新 ID。 */
        id = (uint8_t)configValue;
        if (!configExchange(CFG288_SAVE, saveData, sizeof(saveData), rx)) return 0;
    } else {
        payload = configExchange(CFG288_READ_BAUD, NULL, 0, rx);
        if (!payload || (*payload != 40 && *payload != 60)) return 0;
        if (*payload * 100000U != configValue) {
            if (!configExchange(operation, NULL, 0, rx) ||
                !configExchange(CFG288_SAVE, saveData, sizeof(saveData), rx)) return 0;
        }
        if (!configExchange(CFG288_RESTART, NULL, 0, rx)) return 0;
        huart6.Init.BaudRate = configValue;
        if (HAL_HalfDuplex_Init(&huart6) != HAL_OK) return 0;
        vTaskDelay(pdMS_TO_TICKS(80));
    }
    for (attempt = 0; attempt < 20; ++attempt) {
        vTaskDelay(pdMS_TO_TICKS(5));
        if (stopped()) return 1;
    }
    return 0;
}

/* 只切换本机串口，探测期间仅发送单播空闲帧。 */
static int searchMotor(S288_Feedback *feedback)
{
    const uint32_t original = huart6.Init.BaudRate;
    const uint32_t rates[2] = {original, original == 6000000U ? 4000000U : 6000000U};
    S288_Command probe = {0};
    unsigned pass, offset;

    for (pass = 0; pass < 2; ++pass) {
        if (pass) {
            huart6.Init.BaudRate = rates[pass];
            if (HAL_HalfDuplex_Init(&huart6) != HAL_OK) break;
        }
        for (offset = 0; offset < 15; ++offset) {
            probe.id = (id + offset) % 15U;
#if S288_TEST_MODE
            s288_diag.probe_id = probe.id;
            ++s288_diag.attempts;
#endif
            if (exchange(&probe, feedback)) {
                id = (uint8_t)probe.id;
                return 1;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    huart6.Init.BaudRate = original;
    HAL_HalfDuplex_Init(&huart6);
    return 0;
}

/* ==================== 单轮通信 ==================== */
void S288_Transmit(void)
{
    static S288_Feedback feedback;
#if S288_TEST_MODE
    static int found;
#endif
    int valid;
    S288_Command cmd = {0};
    if (searchStatus == S288_SEARCH_BUSY) {
        valid = searchMotor(&feedback);
        taskENTER_CRITICAL();
        if (valid) {
            recordLink(id, huart6.Init.BaudRate);
            s288_feedback = feedback;
            ready = !feedback.MError && !feedback.timeout;
#if S288_TEST_MODE
            found = 1;
#endif
        }
        searchStatus = valid ? S288_SEARCH_FOUND : S288_SEARCH_FAILED;
        taskEXIT_CRITICAL();
        return;
    }
    if (configStatus == S288_CONFIG_BUSY) {
        valid = configureMotor();
        taskENTER_CRITICAL();
        s288_target.enable = 0;
        if (valid) recordLink(id, huart6.Init.BaudRate);
        configStatus = valid ? S288_CONFIG_OK : S288_CONFIG_FAILED;
        taskEXIT_CRITICAL();
        return;
    }
    cmd.id = id;
#if S288_TEST_MODE
    s288_diag.probe_id = id;
    ++s288_diag.attempts;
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
    if (configStatus == S288_CONFIG_BUSY || searchStatus == S288_SEARCH_BUSY) {
        taskEXIT_CRITICAL();
        return;
    }
    if (valid) {
        recordLink(id, huart6.Init.BaudRate);
#if S288_TEST_MODE
        if (!found) {
            /* Stay on this motor until reset, even if the cable drops. */
            s288_target.enable = 0;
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
}
#endif /* S288_PROTOCOL_ONLY */
