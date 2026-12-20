#include "imu.h"
#include "usart.h"

#define RX_SIZE 512U
#define RX_MASK (RX_SIZE - 1U)
#define RX_UART_GAP 0x100U
#define FRAME_SIZE 11U
#define YAW_SAMPLE_COUNT 8U
#define IMU_UART_ERRORS (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)

volatile IMU_Data_t imu_data;
volatile IMU_Debug_t imu_debug;
volatile uint8_t imu_zero_request;

static uint16_t rx_queue[RX_SIZE];
static uint32_t rx_ticks[RX_SIZE];
static uint32_t parsed_uart_errors;
static volatile uint16_t rx_head, rx_tail;
static volatile uint8_t rx_fault;
static uint8_t initialized;
static uint8_t frame[FRAME_SIZE], frame_used;
static uint8_t have_previous;
static float previous_yaw, yaw_zero;
static float yaw_samples[YAW_SAMPLE_COUNT];
static uint8_t yaw_sample_next, yaw_sample_count;

static float wrap_angle(float angle)
{
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static int16_t frame_i16(uint8_t offset)
{
    return (int16_t)((uint16_t)frame[offset] |
                     ((uint16_t)frame[offset + 1U] << 8));
}

HAL_StatusTypeDef IMU_Init(void)
{
    /* No baud scan, EEPROM writes, calibration, or timer initialization. */
    IMU_Data_t empty_data = {0};
    IMU_Debug_t empty_debug = {0};
    imu_data = empty_data;
    imu_debug = empty_debug;
    rx_head = rx_tail = 0U;
    parsed_uart_errors = 0U;
    rx_fault = frame_used = have_previous = 0U;
    yaw_sample_next = yaw_sample_count = 0U;
    yaw_zero = previous_yaw = 0.0f;
    imu_zero_request = 0U;
    initialized = 0U;
    if (huart5.Instance == 0 ||
        (huart5.Instance->CR1 & (USART_CR1_RE | USART_CR1_UE)) != (USART_CR1_RE | USART_CR1_UE)) {
        imu_debug.init_status = HAL_ERROR;
        return HAL_ERROR;
    }
    /* Clear any bytes or errors left since UART5 was enabled. */
    (void)huart5.Instance->SR;
    (void)huart5.Instance->DR;
    initialized = 1U;
    huart5.Instance->CR3 |= USART_CR3_EIE;
    huart5.Instance->CR1 |= USART_CR1_RXNEIE;
    return HAL_OK;
}

void IMU_UART_IRQHandler(void)
{
    uint32_t status;
    uint16_t entry;
    uint16_t head, next;
    if (!initialized) return;
    status = huart5.Instance->SR;
    if ((status & (USART_SR_RXNE | IMU_UART_ERRORS)) == 0U) return;
    /* SR then DR clears RXNE and receive errors without ending reception. */
    entry = (uint8_t)huart5.Instance->DR;
    imu_debug.rx_bytes += (status & USART_SR_RXNE) != 0U;
    if (status & IMU_UART_ERRORS) {
        imu_debug.uart_errors++;
        imu_debug.last_uart_error = status & IMU_UART_ERRORS;
        imu_debug.last_uart_error_tick = HAL_GetTick();
        /* Preserve valid frames already queued on either side of the error. */
        entry = RX_UART_GAP;
    }
    head = rx_head;
    next = (uint16_t)((head + 1U) & RX_MASK);
    if (next == rx_tail) {
        imu_debug.overflows++;
        rx_fault = 1U;
        return;
    }
    rx_queue[head] = entry;
    rx_ticks[head] = HAL_GetTick();
    __DMB();
    rx_head = next;
}

static void accept_frame(uint32_t tick)
{
    uint8_t axis;
    imu_debug.valid_frames++;
    if (frame[1] == 0x51U) {
        for (axis = 0U; axis < 3U; axis++)
            imu_data.acc_g[axis] = frame_i16((uint8_t)(2U + axis * 2U)) * (16.0f / 32768.0f);
        imu_data.acc_tick = tick;
        imu_data.valid_mask |= IMU_VALID_ACC;
    } else if (frame[1] == 0x52U) {
        for (axis = 0U; axis < 3U; axis++)
            imu_data.gyro_dps[axis] = frame_i16((uint8_t)(2U + axis * 2U)) * (2000.0f / 32768.0f);
        imu_data.gyro_tick = tick;
        imu_data.valid_mask |= IMU_VALID_GYRO;
    } else if (frame[1] == 0x53U) {
        float yaw, relative;
        const uint32_t gap = tick - imu_data.angle_tick;
        const uint8_t continuous = have_previous && gap <= IMU_TIMEOUT_MS;
        if (have_previous && gap > imu_debug.max_angle_gap_ms) imu_debug.max_angle_gap_ms = gap;
        for (axis = 0U; axis < 3U; axis++)
            imu_data.angle_deg[axis] = frame_i16((uint8_t)(2U + axis * 2U)) * (180.0f / 32768.0f);
        yaw = imu_data.angle_deg[2];
        if (!continuous) yaw_sample_count = 0U;
        yaw_samples[yaw_sample_next] = yaw;
        yaw_sample_next = (uint8_t)((yaw_sample_next + 1U) % YAW_SAMPLE_COUNT);
        if (yaw_sample_count < YAW_SAMPLE_COUNT) yaw_sample_count++;
        if (imu_zero_request) {
            yaw_zero = yaw;
            imu_zero_request = 0U;
            imu_data.yaw_total_deg = 0.0f;
        } else if (continuous) {
            imu_data.yaw_total_deg += wrap_angle(yaw - previous_yaw);
        } else {
            if (imu_data.angle_count != 0U) imu_debug.continuity_resets++;
            imu_data.yaw_total_deg = wrap_angle(yaw - yaw_zero);
        }
        relative = wrap_angle(yaw - yaw_zero);
        imu_data.yaw_deg = relative;
        previous_yaw = yaw;
        have_previous = 1U;
        imu_data.angle_tick = tick;
        imu_data.angle_count++;
        imu_data.valid_mask |= IMU_VALID_ANGLE;
    }
}

static void parse_byte(uint8_t byte, uint32_t tick)
{
    uint8_t sum = 0U, i, skip;
    if (frame_used == 0U && byte != 0x55U) return;
    frame[frame_used++] = byte;
    if (frame_used < FRAME_SIZE) return;
    for (i = 0U; i < FRAME_SIZE - 1U; i++) sum = (uint8_t)(sum + frame[i]);
    if (sum == frame[10]) {
        accept_frame(tick);
        frame_used = 0U;
    } else {
        imu_debug.checksum_errors++;
        /* Keep a possible next header, including when frames were truncated. */
        for (skip = 1U; skip < FRAME_SIZE; skip++)
            if (frame[skip] == 0x55U) break;
        frame_used = (uint8_t)(FRAME_SIZE - skip);
        for (i = 0U; i < frame_used; i++) frame[i] = frame[i + skip];
    }
}

void IMU_Task(void)
{
    uint16_t processed;
    uint32_t key;
    if (!initialized) return;
    /* Bound each call so this task also has time for other communication. */
    for (processed = 0U; processed < RX_SIZE; processed++) {
        uint8_t fault;
        uint32_t tick;
        uint16_t tail, entry;
        key = __get_PRIMASK();
        __disable_irq();
        fault = rx_fault;
        if (fault) {
            rx_tail = rx_head;
            rx_fault = 0U;
            parsed_uart_errors = imu_debug.uart_errors;
        }
        tail = rx_tail;
        if (tail == rx_head) {
            __set_PRIMASK(key);
            if (fault) {
                /* Flush only the partial frame and average window; keep the
                 * last valid angle so one transient UART glitch does not
                 * emergency-stop the chassis. Real disconnects still trip
                 * IMU_TIMEOUT_MS. */
                frame_used = 0U;
                yaw_sample_count = 0U;
            }
            break;
        }
        entry = rx_queue[tail];
        tick = rx_ticks[tail];
        rx_tail = (uint16_t)((tail + 1U) & RX_MASK);
        __set_PRIMASK(key);
        if (entry == RX_UART_GAP) {
            frame_used = yaw_sample_count = 0U;
            parsed_uart_errors++;
        } else parse_byte((uint8_t)entry, tick);
    }
    imu_data.online = ((imu_data.valid_mask & IMU_VALID_ANGLE) != 0U &&
        (uint32_t)(HAL_GetTick() - imu_data.angle_tick) <= IMU_TIMEOUT_MS) ? 1U : 0U;
}

uint8_t IMU_GetData(IMU_Data_t *out)
{
    uint32_t key;
    if (out == 0) return 0U;
    key = __get_PRIMASK();
    __disable_irq();
    *out = imu_data;
    out->online = ((out->valid_mask & IMU_VALID_ANGLE) != 0U) &&
        ((uint32_t)(HAL_GetTick() - out->angle_tick) <= IMU_TIMEOUT_MS);
    __set_PRIMASK(key);
    return out->online;
}

uint8_t IMU_GetAveragedRawYaw(float *out_yaw_deg)
{
    float samples[YAW_SAMPLE_COUNT], sum = 0.0f, first;
    uint32_t key;
    uint8_t i, index;
    if (out_yaw_deg == 0) return 0U;
    key = __get_PRIMASK();
    __disable_irq();
    if (rx_fault || parsed_uart_errors != imu_debug.uart_errors || yaw_sample_count != YAW_SAMPLE_COUNT ||
        (uint32_t)(HAL_GetTick() - imu_data.angle_tick) > IMU_TIMEOUT_MS) {
        __set_PRIMASK(key);
        return 0U;
    }
    index = yaw_sample_next;
    for (i = 0U; i < YAW_SAMPLE_COUNT; i++) {
        samples[i] = yaw_samples[index];
        index = (uint8_t)((index + 1U) % YAW_SAMPLE_COUNT);
    }
    __set_PRIMASK(key);
    first = samples[0];
    for (i = 1U; i < YAW_SAMPLE_COUNT; i++) sum += wrap_angle(samples[i] - first);
    *out_yaw_deg = wrap_angle(first + sum / (float)YAW_SAMPLE_COUNT);
    return 1U;
}

void IMU_ZeroYaw(void)
{
    imu_zero_request = 1U;
}

void imu_init(void)
{
    (void)IMU_Init();
}

void imu_scan(float *acc, float *gyro, float *angle)
{
    IMU_Data_t data;
    uint8_t axis;
    (void)IMU_GetData(&data);
    for (axis = 0U; axis < 3U; axis++) {
        if (acc) acc[axis] = data.acc_g[axis];
        if (gyro) gyro[axis] = data.gyro_dps[axis];
        if (angle) angle[axis] = data.angle_deg[axis];
    }
}
