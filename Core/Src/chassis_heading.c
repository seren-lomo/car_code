#include "chassis_heading.h"
#include "imu.h"
#include "chassis_path.h"
#include "can.h"
#include "Emm_V5.h"

#define PI_F 3.14159265358979323846f
#define PERIOD_MS 20U
#define RESPONSE_MS 60U
#define PREPARE_MS 2000U
#define TRAVEL_SETTLE_MS 120U
#define FINE_TUNE_SETTLE_MS 250U
#define PATH_FINISH_GRACE_MM 20.0f
#define PATH_FINISH_GRACE_MS 3000U
#define PATH_IMU_PAUSE_BUDGET_MS 600U
#define STALL_MS 1000U
#define FINE_MOVE_DISTANCE_KP 0.40f
#define FINE_XY_AXIS 4U
#define BRAKE_MARGIN 0.8f
#define YAW_INTEGRAL_RATIO 0.6f
#define YAW_HOLD_RAMP_SCALE 4.0f
#define TURN_BRAKE_MARGIN 0.7f
#define TURN_DEG_PER_RPM_MAX 1.5f

volatile ChassisHeadingConfig_t chassis_heading_config = {
    0.55f, 2.5f, 0.12f, 25.0f, 130.0f, 3.0f, 0.5f, 0.15f, 20.0f, -1, 1.5f
};
volatile ChassisHeading_t chassis_heading;
volatile ChassisHeadingFaultSnapshot_t chassis_heading_fault_snapshot;

static ChassisConfig_t wheels;
static ChassisHeadingConfig_t tuning;
static uint8_t have_config, preparing, step, waiting, pending_function;
static uint16_t rpm_limit;
static uint32_t previous_counter, request_tick, started, last_cycle, cycle_started, settle_tick;
static uint8_t settling, fine_move;
static uint8_t imu_paused;
static uint32_t imu_pause_started, imu_pause_used;
static int32_t origin[4], position[4], previous_position[4];
static int16_t measured_speed[4], next_rpm[4];
static uint32_t stalled_ms[4];
static float mm_per_count, correction_factor;
static float translation, rotation, previous_yaw, yaw_rate, yaw_integral, yaw_rpm_remainder;
static float odo_forward, odo_left, previous_odo_theta;
static float fine_forward_rpm, fine_left_rpm;
static uint32_t previous_angle_tick, previous_angle_count;
static IMU_Data_t sample;
static float turn_previous_yaw;
static uint32_t turn_previous_count, turn_previous_tick;

static float absf(float v) { return v < 0.0f ? -v : v; }
static float clamp(float v, float lo, float hi)//限幅函数
{ return v < lo ? lo : (v > hi ? hi : v); }
static float wrap(float v)//角度过零处理函数
{
    while (v >= 180.0f) v -= 360.0f;
    while (v < -180.0f) v += 360.0f;
    return v;
}
static float approach(float current, float target, float limit)//斜坡函数
{ return current + clamp(target - current, -limit, limit); }
static float root(float x)
{
    float r;
    uint8_t i;
    if (x <= 0.0f) return 0.0f;
    r = x > 1.0f ? x : 1.0f;
    for (i = 0U; i < 20U; i++) r = 0.5f * (r + x / r);
    return r;
}
/* Range-reduced degree sine; avoids libm code/stack on Cortex-M3. */
static float sine(float deg)
{
    float x, x2;
    deg = wrap(deg);
    if (deg > 90.0f) deg = 180.0f - deg;
    else if (deg < -90.0f) deg = -180.0f - deg;
    x = deg * (PI_F / 180.0f);
    x2 = x * x;
    return x * (1.0f + x2 * (-1.0f / 6.0f + x2 * (1.0f / 120.0f +
        x2 * (-1.0f / 5040.0f + x2 * (1.0f / 362880.0f)))));
}

static uint8_t send_wheel_stops(void)
{
    uint8_t i, failed_address = 0U;
    /* Immediate stops also cancel any partially queued velocity batch. */
    for (i = 0U; i < 4U; i++) {
        Emm_V5_Stop_Now(wheels.address[i], false);
        if (can_last_tx_status != HAL_OK && failed_address == 0U)
            failed_address = wheels.address[i];
    }
    return failed_address;
}

static void capture_fault(uint32_t fault, uint8_t address)
{
    uint8_t i, addr;
    uint32_t now = HAL_GetTick();
    chassis_heading_fault_snapshot.valid = 0U;
    chassis_heading_fault_snapshot.tick = now;
    chassis_heading_fault_snapshot.fault = fault;
    chassis_heading_fault_snapshot.fault_address = address;
    chassis_heading_fault_snapshot.action = chassis_heading.action;
    chassis_heading_fault_snapshot.pending_address = chassis_heading.pending_address;
    chassis_heading_fault_snapshot.pending_function = chassis_heading.pending_function;
    chassis_heading_fault_snapshot.target_yaw_deg = chassis_heading.target_yaw_deg;
    chassis_heading_fault_snapshot.yaw_deg = chassis_heading.yaw_deg;
    chassis_heading_fault_snapshot.yaw_error_deg = chassis_heading.yaw_error_deg;
    chassis_heading_fault_snapshot.correction_rpm = chassis_heading.correction_rpm;
    chassis_heading_fault_snapshot.imu_yaw_sign = tuning.imu_yaw_sign;
    for (i = 0U; i < 4U; i++) {
        addr = wheels.address[i];
        chassis_heading_fault_snapshot.address[i] = addr;
        chassis_heading_fault_snapshot.forward_sign[i] = wheels.forward_sign[i];
        chassis_heading_fault_snapshot.command_rpm[i] = chassis_heading.wheel_rpm[i];
        chassis_heading_fault_snapshot.feedback_rpm[i] = 0;
        chassis_heading_fault_snapshot.feedback_age_ms[i] = 0xFFFFFFFFU;
        chassis_heading_fault_snapshot.motor_flags[i] = 0U;
        if (addr >= 1U && addr <= 4U) {
            chassis_heading_fault_snapshot.feedback_rpm[i] = motor_feedback[addr].speed_rpm;
            chassis_heading_fault_snapshot.motor_flags[i] = motor_feedback[addr].flags;
            if (motor_feedback[addr].speed_count != 0U)
                chassis_heading_fault_snapshot.feedback_age_ms[i] = now - motor_feedback[addr].speed_tick;
        }
    }
    __DMB();
    chassis_heading_fault_snapshot.valid = 1U;
}

static void stop_wheels(void)//底层急停函数
{
    uint8_t i;
    if (!have_config) return;
    (void)send_wheel_stops();
    translation = rotation = yaw_integral = yaw_rpm_remainder = 0.0f;
    fine_forward_rpm = fine_left_rpm = 0.0f;
    Chassis_PathCancel();
    chassis_heading.translation_rpm = chassis_heading.correction_rpm = 0.0f;
    for (i = 0U; i < 4U; i++) chassis_heading.wheel_rpm[i] = 0;
    waiting = 0U;
    chassis_heading.pending_address = chassis_heading.pending_function = 0U;
}
static void fail(uint32_t fault, uint8_t address)//故障处理
{
    capture_fault(fault, address);
    chassis_motion.fault = fault;
    chassis_motion.fault_address = address;
    chassis_motion.state = CHASSIS_FAULT;
    chassis_heading.phase = 4U;
    stop_wheels();
}
void Chassis_HeadingStop(void)//正常停车
{
    stop_wheels();
    chassis_heading.phase = 4U;
    if (chassis_motion.state != CHASSIS_FAULT) chassis_motion.state = CHASSIS_STOPPED;
}

static uint8_t valid_config(float mm, uint16_t rpm)//参数安全校验
{
    uint8_t i, j;
    if (!(mm >= -CHASSIS_MAX_DISTANCE_MM && mm <= CHASSIS_MAX_DISTANCE_MM) ||
        rpm == 0U || rpm > CHASSIS_MAX_RPM ||
        !(wheels.wheel_diameter_mm >= 20.0f && wheels.wheel_diameter_mm <= 500.0f) ||
        !(wheels.motor_turns_per_wheel_turn >= 0.1f && wheels.motor_turns_per_wheel_turn <= 100.0f) ||
        !(wheels.forward_correction >= 0.1f && wheels.forward_correction <= 10.0f) ||
        !(wheels.left_correction >= 0.1f && wheels.left_correction <= 10.0f) ||
        !(tuning.distance_kp >= 0.01f && tuning.distance_kp <= 2.0f) ||
        !(tuning.yaw_kp > 0.0f && tuning.yaw_kp <= 10.0f) ||
        !(tuning.yaw_kd >= 0.0f && tuning.yaw_kd <= 2.0f) ||
        !(tuning.yaw_ki >= 0.0f && tuning.yaw_ki <= 5.0f) ||
        !(tuning.max_correction_rpm >= 1.0f && tuning.max_correction_rpm <= 45.0f) ||
        !(tuning.ramp_rpm_per_s >= 10.0f && tuning.ramp_rpm_per_s <= 300.0f) ||
        !(tuning.distance_tolerance_mm >= 0.5f && tuning.distance_tolerance_mm <= 20.0f) ||
        !(tuning.yaw_tolerance_deg >= 0.2f && tuning.yaw_tolerance_deg <= 5.0f) ||
        !(tuning.hold_yaw_tolerance_deg > 0.0f && tuning.hold_yaw_tolerance_deg <= 5.0f) ||
        !(tuning.max_yaw_error_deg >= 5.0f && tuning.max_yaw_error_deg <= 45.0f) ||
        tuning.yaw_tolerance_deg >= tuning.max_yaw_error_deg ||
        tuning.hold_yaw_tolerance_deg >= tuning.max_yaw_error_deg ||
        (tuning.imu_yaw_sign != 1 && tuning.imu_yaw_sign != -1)) return 0U;
    for (i = 0U; i < 4U; i++) {
        if (wheels.address[i] < 1U || wheels.address[i] > 4U ||
            (wheels.forward_sign[i] != 1 && wheels.forward_sign[i] != -1)) return 0U;
        for (j = 0U; j < i; j++) if (wheels.address[i] == wheels.address[j]) return 0U;
    }
    return 1U;
}

static ChassisResult_t start_move(float mm, uint16_t rpm, uint8_t axis, uint8_t fine)
{
    float nominal_ms;
    ChassisHeading_t empty = {0};
    if (Chassis_IsBusy()) return CHASSIS_BUSY;
    Chassis_PathCancel();
    if (axis == 2U && !(mm >= -CHASSIS_MAX_TURN_DEG && mm <= CHASSIS_MAX_TURN_DEG)) {
        chassis_motion.fault = CHASSIS_CONFIG_ERROR;
        chassis_motion.fault_address = 0U;
        chassis_motion.state = CHASSIS_FAULT;
        return CHASSIS_INVALID;
    }
    /* Validate using temporary snapshots; failed requests do not change the
     * addresses used to stop an earlier accepted move. */
    {
        ChassisConfig_t old_wheels = wheels;
        wheels = chassis_config;
        tuning = chassis_heading_config;
        if (!valid_config(mm, rpm)) {
            wheels = old_wheels;
            chassis_motion.fault = CHASSIS_CONFIG_ERROR;
            chassis_motion.fault_address = 0U;
            chassis_motion.state = CHASSIS_FAULT;
            return CHASSIS_INVALID;
        }
    }
    fine_move = fine;
    if (fine_move) {
        tuning.distance_tolerance_mm = 1.0f;
        if (axis == 2U) tuning.yaw_tolerance_deg = 0.2f;
        else tuning.distance_kp = FINE_MOVE_DISTANCE_KP;
    }
    have_config = 1U;
    chassis_motion.control_mode = 1U;
    chassis_motion.fault = CHASSIS_NO_FAULT;
    chassis_motion.fault_address = 0U;
    chassis_motion.axis = axis;
    chassis_motion.reached_mask = 0U;
    chassis_motion.elapsed_ms = 0U;
    chassis_motion.requested_forward_mm = axis == 0U ? mm : 0.0f;
    chassis_motion.requested_left_mm = axis == 1U ? mm : 0.0f;
    chassis_motion.target_pulses = 0U; /* Not a motor position command. */
    chassis_motion.pulses_per_mm = 0.0f;
    chassis_heading = empty;
    chassis_heading.action = axis == 2U ? 1U : 0U;
    chassis_heading.target_mm = axis == 2U ? 0.0f : mm;
    chassis_heading.target_turn_deg = axis == 2U ? mm : 0.0f;
    chassis_heading.remaining_turn_deg = chassis_heading.target_turn_deg;
    rpm_limit = rpm;
    correction_factor = axis == 0U ? wheels.forward_correction : wheels.left_correction;
    if (axis == FINE_XY_AXIS && wheels.forward_correction > correction_factor)
        correction_factor = wheels.forward_correction;
    mm_per_count = PI_F * wheels.wheel_diameter_mm /
        (65536.0f * wheels.motor_turns_per_wheel_turn);
    nominal_ms = absf(mm) * correction_factor /
        (PI_F * wheels.wheel_diameter_mm * rpm / (60.0f * wheels.motor_turns_per_wheel_turn)) * 3000.0f + 6000.0f;
    if (axis == 2U) nominal_ms = (float)CHASSIS_TURN_TIMEOUT_MS;
    if (!(nominal_ms <= (float)CHASSIS_MAX_TIMEOUT_MS)) {
        fail(CHASSIS_CONFIG_ERROR, 0U);
        return CHASSIS_INVALID;
    }
    chassis_motion.timeout_ms = (uint32_t)nominal_ms;
    if (!IMU_GetData(&sample)) {
        fail(CHASSIS_IMU_OFFLINE, 0U);
        return CHASSIS_IO_ERROR;
    }
    /* Raw angle makes a software IMU_ZeroYaw() during a move harmless. */
    chassis_heading.target_yaw_deg = sample.angle_deg[2];
    turn_previous_yaw = sample.angle_deg[2];
    turn_previous_count = sample.angle_count;
    turn_previous_tick = sample.angle_tick;
    if (axis == 2U) chassis_heading.target_yaw_deg =
        wrap(sample.angle_deg[2] + mm * tuning.imu_yaw_sign);
    previous_yaw = sample.angle_deg[2];
    previous_angle_tick = sample.angle_tick;
    previous_angle_count = sample.angle_count;
    yaw_rate = translation = rotation = yaw_integral = yaw_rpm_remainder = 0.0f;
    odo_forward = odo_left = previous_odo_theta = 0.0f;
    fine_forward_rpm = fine_left_rpm = 0.0f;
    settling = 0U;
    step = waiting = 0U;
    preparing = 1U;
    imu_paused = 0U;
    imu_pause_used = 0U;
    started = HAL_GetTick();
    last_cycle = started;
    cycle_started = started;
    chassis_heading.phase = 1U;
    chassis_motion.state = CHASSIS_RUNNING;
    return CHASSIS_OK;
}
ChassisResult_t Chassis_FineTune(ChassisFineAxis_t axis, float amount, uint16_t max_rpm)
{
    if (axis!=CHASSIS_FINE_FORWARD && axis!=CHASSIS_FINE_LEFT && axis!=CHASSIS_FINE_YAW)
        return CHASSIS_INVALID;
    return start_move(amount, max_rpm, (uint8_t)axis, 1U);
}
ChassisResult_t Chassis_FineTuneXY(float forward_mm, float left_mm, uint16_t max_rpm)
{
    /* The sum bounds the wheel travel and is used for the motion timeout. */
    ChassisResult_t result = start_move(absf(forward_mm) + absf(left_mm), max_rpm, FINE_XY_AXIS, 1U);
    if (result == CHASSIS_OK) {
        chassis_motion.requested_forward_mm = forward_mm;
        chassis_motion.requested_left_mm = left_mm;
        chassis_heading.target_mm = 0.0f;
    }
    return result;
}
ChassisResult_t Chassis_TrimTranslate(ChassisFineAxis_t axis, float mm, uint16_t rpm, float raw_yaw)
{
    ChassisResult_t result;
    if((axis!=CHASSIS_FINE_FORWARD && axis!=CHASSIS_FINE_LEFT) ||
       !(raw_yaw>=-180.0f && raw_yaw<=180.0f)) return CHASSIS_INVALID;
    result=start_move(mm,rpm,(uint8_t)axis,1U);
    if(result==CHASSIS_OK) Chassis_HeadingSetTargetRawYaw(raw_yaw);
    return result;
}
ChassisResult_t Chassis_MoveForwardHold(float mm, uint16_t max_rpm)
{ return start_move(mm, max_rpm, 0U, 0U); }
ChassisResult_t Chassis_MoveLeftHold(float mm, uint16_t max_rpm)
{ return start_move(mm, max_rpm, 1U, 0U); }
void Chassis_HeadingSetTargetRawYaw(float raw_yaw_deg)
{
    if (chassis_heading.action != 1U) {
        chassis_heading.target_yaw_deg = wrap(raw_yaw_deg);
        yaw_integral = 0.0f;
    }
}
ChassisResult_t Chassis_TurnRelative(float degrees, uint16_t max_rpm)
{ return start_move(degrees, max_rpm, 2U, 0U); }
ChassisResult_t Chassis_TurnAround(uint16_t max_rpm)
{ return Chassis_TurnRelative(180.0f, max_rpm); }

/* No spin-wait for motor ACKs: one outstanding operation, checked on the next
 * RobotTask tick. Polling the key and IMU therefore continues during a timeout. */
static volatile uint32_t *counter(uint8_t addr, uint8_t function)
{
    if (function == 0x36U) return &motor_feedback[addr].position_count;
    if (function == 0x35U) return &motor_feedback[addr].speed_count;
    if (function == 0x3AU) return &motor_feedback[addr].flags_count;
    return &motor_feedback[addr].ack_count;
}
static uint8_t reply_received(uint8_t addr, uint8_t function, uint8_t i)//接收到的位置/速度更新到数组里
{
    if (*counter(addr, function) != previous_counter) {
        if (function == 0x36U) position[i] = motor_feedback[addr].position;
        else if (function == 0x35U) measured_speed[i] = motor_feedback[addr].speed_rpm;
        else if (function == 0x3AU) {
            if ((motor_feedback[addr].flags & 0x0DU) != 0x01U) {
                fail(CHASSIS_MOTOR_ERROR, addr); return 0U;
            }
        } else {
            if (motor_feedback[addr].ack_function != function) return 0U;
            if (motor_feedback[addr].ack_status != 0x02U) {
                fail(CHASSIS_ACK_ERROR, addr); return 0U;
            }
        }
        return 1U;
    }
    return 0U;
}
static void issue(uint8_t i, uint8_t function)//CAN 指令并开始计时
{
    uint8_t addr = wheels.address[i];
    int16_t rpm = next_rpm[i];
    pending_function = function;
    chassis_heading.pending_address = addr;
    chassis_heading.pending_function = function;
    previous_counter = *counter(addr, function);
    request_tick = HAL_GetTick();
    waiting = 1U;
    switch (function) {
    case 0xFEU: Emm_V5_Stop_Now(addr, false); break;
    case 0xF3U: Emm_V5_En_Control(addr, true, false); break;
    case 0x36U: Emm_V5_Read_Sys_Params(addr, S_CPOS); break;
    case 0x35U: Emm_V5_Read_Sys_Params(addr, S_VEL); break;
    case 0x3AU: Emm_V5_Read_Sys_Params(addr, S_FLAG); break;
    default:
        Emm_V5_Vel_Control(addr, rpm < 0 ? 1U : 0U,
            (uint16_t)(rpm < 0 ? -rpm : rpm), 0U, true);
        break;
    }
    if (can_last_tx_status != HAL_OK) fail(CHASSIS_TX_ERROR, addr);
}

static float fine_axis_rpm(float error, float scale)
{
    float rpm;
    if (absf(error) <= tuning.distance_tolerance_mm) return 0.0f;
    /* The motors accept integer RPM, so an axis still outside tolerance
     * needs enough command to take the final step. */
    rpm = tuning.distance_kp * error * scale;
    return error > 0.0f ? clamp(rpm, 1.0f, (float)rpm_limit) :
        clamp(rpm, -(float)rpm_limit, -1.0f);
}

static void fine_xy_velocity(float forward_error, float left_error, float max_change)
{
    float f = fine_axis_rpm(forward_error, wheels.forward_correction);
    float l = fine_axis_rpm(left_error, wheels.left_correction);
    float total = absf(f) + absf(l);
    if (total > rpm_limit) { f *= rpm_limit / total; l *= rpm_limit / total; }
    f -= fine_forward_rpm;
    l -= fine_left_rpm;
    total = absf(f) + absf(l);
    if (total > max_change) { f *= max_change / total; l *= max_change / total; }
    fine_forward_rpm += f;
    fine_left_rpm += l;
}

static uint8_t compute(uint32_t now)
{
    float dq[4], dF, dL, forward, left, error, desired, rotate, max_change, rot_max_change, dt_s;
    float prev_translation, f, l, r, wheel[4], largest = 0.0f;
    float imu_dt_s = 0.0f;
    uint8_t i, stopped = 1U, path_done = 0U, fresh_imu = 0U;
    float path_f = 0.0f, path_l = 0.0f;
    float forward_error = 0.0f, left_error = 0.0f;
    uint16_t wheel_limit;
    uint8_t fine_xy = (uint8_t)(chassis_motion.axis == FINE_XY_AXIS);
    uint8_t turning = (uint8_t)(chassis_heading.action == 1U);
    float yaw_tolerance = turning ? tuning.yaw_tolerance_deg : tuning.hold_yaw_tolerance_deg;
    float yaw_limit = turning ? (float)rpm_limit : tuning.max_correction_rpm;
    float yaw_error = chassis_heading.yaw_error_deg;
    uint32_t dt = now - last_cycle;
    if (dt == 0U) dt = 1U;
    chassis_heading.cycle_ms = dt;
    last_cycle = now;
    for (i = 0U; i < 4U; i++) {
        int64_t delta = (int64_t)position[i] - origin[i];
        int64_t change = (int64_t)position[i] - previous_position[i];
        if (delta < -2147483647LL || delta > 2147483647LL) {
            fail(CHASSIS_FEEDBACK_ERROR, wheels.address[i]); return 0U;
        }
        chassis_motion.measured_delta[i] = (int32_t)delta;
        dq[i] = (float)change * wheels.forward_sign[i] * mm_per_count;
        if (measured_speed[i] < -1 || measured_speed[i] > 1) stopped = 0U;
        if ((next_rpm[i] >= 5 || next_rpm[i] <= -5) &&
            measured_speed[i] >= -1 && measured_speed[i] <= 1 &&
            change > -20 && change < 20) stalled_ms[i] += dt;
        else stalled_ms[i] = 0U;
        previous_position[i] = position[i];
        if (stalled_ms[i] >= STALL_MS) {
            fail(CHASSIS_WHEEL_STALLED, wheels.address[i]); return 0U;
        }
    }
    /* Rotation cancels in these X-mecanum body-frame increments; rotate by IMU
     * heading deviation so lateral drift from transient yaw error is observed. */
    dF = (dq[0] + dq[1] + dq[2] + dq[3]) * 0.25f / wheels.forward_correction;
    dL = (-dq[0] + dq[1] + dq[2] - dq[3]) * 0.25f / wheels.left_correction;
    if (!turning) {
        float theta = -yaw_error;
        float mid_theta = wrap(previous_odo_theta + wrap(theta - previous_odo_theta) * 0.5f);
        float s = sine(mid_theta), c = sine(mid_theta + 90.0f);
        odo_forward += dF * c - dL * s;
        odo_left += dF * s + dL * c;
        previous_odo_theta = theta;
    } else {
        odo_forward += dF;
        odo_left += dL;
    }
    forward = odo_forward;
    left = odo_left;
    chassis_heading.forward_mm = forward;
    chassis_heading.left_mm = left;
    chassis_heading.traveled_mm = chassis_motion.axis == 0U ? forward :
        (chassis_motion.axis == 1U ? left : 0.0f);
    error = chassis_heading.target_mm - chassis_heading.traveled_mm;
    if (fine_xy) {
        forward_error = chassis_motion.requested_forward_mm - forward;
        left_error = chassis_motion.requested_left_mm - left;
        error = absf(forward_error) > absf(left_error) ? absf(forward_error) : absf(left_error);
    }
    chassis_heading.remaining_mm = error;

    /* Use angle-derived rate only on a fresh IMU sample; adapt the low-pass
     * factor to the actual IMU interval so 10 Hz output does not add 400 ms lag. */
    if (sample.angle_count != previous_angle_count) {
        uint32_t elapsed = sample.angle_tick - previous_angle_tick;
        fresh_imu = 1U;
        if (elapsed != 0U && elapsed <= IMU_TIMEOUT_MS) {
            float measured = wrap(sample.angle_deg[2] - previous_yaw) *
                tuning.imu_yaw_sign * (1000.0f / elapsed);
            float alpha = clamp((float)elapsed / 35.0f, 0.25f, 0.85f);
            yaw_rate += alpha * (measured - yaw_rate);
            imu_dt_s = (float)(elapsed > 200U ? 200U : elapsed) * 0.001f;
        }
        previous_yaw = sample.angle_deg[2];
        previous_angle_tick = sample.angle_tick;
        previous_angle_count = sample.angle_count;
    }
    if (turning || fine_xy) desired = 0.0f;
    else if (fine_move) desired = fine_axis_rpm(error, correction_factor);
    else if (absf(error) <= tuning.distance_tolerance_mm) desired = 0.0f;
    else {
        float mm_per_rpm = PI_F * wheels.wheel_diameter_mm /
            (60.0f * wheels.motor_turns_per_wheel_turn * correction_factor);
        float limit = tuning.distance_kp * absf(error) * correction_factor;
        float brake = root(2.0f * BRAKE_MARGIN * tuning.ramp_rpm_per_s * absf(error) / mm_per_rpm);
        if (brake < limit) limit = brake;
        if (limit > (float)rpm_limit) limit = (float)rpm_limit;
        desired = error > 0.0f ? limit : -limit;
    }
    if (chassis_heading.action == 2U) {
        path_done = Chassis_PathCompute(forward, left, dt, &path_f, &path_l);
        error = path_done ? 0.0f : tuning.distance_tolerance_mm + 1.0f;
    }
    /* Limit catch-up after scheduler delays; never create a large velocity jump. */
    dt_s = (float)(dt > 50U ? 50U : dt) * 0.001f;
    max_change = tuning.ramp_rpm_per_s * dt_s;
    prev_translation = translation;
    if (fine_xy) {
        fine_xy_velocity(forward_error, left_error, max_change);
        f = fine_forward_rpm; l = fine_left_rpm;
        translation = absf(f) + absf(l);
    } else if (chassis_heading.action == 2U) {
        f = path_f; l = path_l;
        translation = absf(f) + absf(l);
    } else {
        translation = approach(translation, desired, max_change);
        f = chassis_motion.axis == 0U ? translation : 0.0f;
        l = chassis_motion.axis == 1U ? translation : 0.0f;
    }
    if (!turning && (absf(error) > tuning.distance_tolerance_mm || absf(translation) >= 0.5f)) {
        float pd, i_limit = YAW_INTEGRAL_RATIO * yaw_limit;
        float prev_mag = absf(prev_translation), cur_mag = absf(translation);
        if (prev_translation * translation < 0.0f) {
            yaw_integral = 0.0f;
        } else if (cur_mag < prev_mag && prev_mag > 1.0f) {
            yaw_integral *= cur_mag / prev_mag;
        }
        if (absf(yaw_error) > yaw_tolerance) {
            pd = tuning.yaw_kp * yaw_error - tuning.yaw_kd * yaw_rate;
            if (tuning.yaw_ki > 0.0f && fresh_imu && imu_dt_s > 0.0f &&
                !((pd + yaw_integral >= yaw_limit && yaw_error > 0.0f) ||
                  (pd + yaw_integral <= -yaw_limit && yaw_error < 0.0f))) {
                yaw_integral = clamp(yaw_integral + tuning.yaw_ki * yaw_error * imu_dt_s, -i_limit, i_limit);
            }
        } else {
            pd = -tuning.yaw_kd * yaw_rate;
        }
        rotate = clamp(pd + yaw_integral, -yaw_limit, yaw_limit);
    } else {
        yaw_integral = 0.0f;
        rotate = absf(yaw_error) <= yaw_tolerance ? 0.0f :
            clamp(tuning.yaw_kp * yaw_error - tuning.yaw_kd * yaw_rate, -yaw_limit, yaw_limit);
        if (turning && absf(yaw_error) > yaw_tolerance) {
            float turn_brake = root(2.0f * TURN_BRAKE_MARGIN * tuning.ramp_rpm_per_s *
                absf(yaw_error) / TURN_DEG_PER_RPM_MAX);
            rotate = clamp(rotate, -turn_brake, turn_brake);
            if (absf(rotate) < 1.0f && rotate * yaw_error >= 0.0f)
                rotate = yaw_error < 0.0f ? -1.0f : 1.0f;
        }
    }
    rot_max_change = turning ? max_change : (YAW_HOLD_RAMP_SCALE * max_change);
    rotation = approach(rotation, rotate, rot_max_change);

    if (absf(error) <= tuning.distance_tolerance_mm &&
        absf(yaw_error) <= yaw_tolerance &&
        absf(translation) < 0.5f && absf(rotation) < 0.5f && stopped) {
        if (!settling) { settling = 1U; settle_tick = now; }
        chassis_heading.settled_ms = now - settle_tick;
        if (chassis_heading.settled_ms >= (fine_move ? FINE_TUNE_SETTLE_MS : TRAVEL_SETTLE_MS)) {
            stop_wheels();
            chassis_heading.phase = 3U;
            chassis_motion.state = CHASSIS_DONE;
            chassis_motion.reached_mask = 0x0FU;
            chassis_motion.completed_count++;
            return 0U;
        }
    } else {
        settling = 0U;
        chassis_heading.settled_ms = 0U;
    }

    r = rotation;
    /* Preserve sub-RPM heading corrections across F6 updates. Yielding
     * one RPM occasionally avoids forcing a full RPM for every small error. */
    if (!turning && rotate != 0.0f && absf(r) < 1.0f) {
        yaw_rpm_remainder += r;
        r = (float)(int16_t)yaw_rpm_remainder;
        yaw_rpm_remainder -= r;
    } else {
        yaw_rpm_remainder = 0.0f;
    }
    /* Rotate target-frame translation into the body frame while angled. */
    if (!turning && (f != 0.0f || l != 0.0f)) {
        float s = sine(-yaw_error), c = sine(-yaw_error + 90.0f);
        float fb = f * c + l * s * (wheels.forward_correction / wheels.left_correction);
        float lb = -f * s * (wheels.left_correction / wheels.forward_correction) + l * c;
        f = fb;
        l = lb;
    }
    wheel_limit = chassis_heading.action == 2U ? chassis_path.speed_limit_rpm : rpm_limit;
    /* Preserve full heading correction authority during high-speed translation. */
    if (!turning) {
        float r_abs = absf(r);
        if (r_abs > (float)wheel_limit) {
            r = r > 0.0f ? (float)wheel_limit : -(float)wheel_limit;
            r_abs = (float)wheel_limit;
        }
        {
            float trans_budget = (float)wheel_limit - r_abs;
            float trans_sum = absf(f) + absf(l);
            if (trans_sum > trans_budget && trans_sum > 0.0f) {
                float scale = trans_budget / trans_sum;
                f *= scale;
                l *= scale;
            }
        }
    }
    wheel[0] = f - l - r; wheel[1] = f + l + r;
    wheel[2] = f + l - r; wheel[3] = f - l + r;
    /* Scale the whole vector together so saturation preserves the mixture. */
    for (i = 0U; i < 4U; i++) if (absf(wheel[i]) > largest) largest = absf(wheel[i]);
    for (i = 0U; i < 4U; i++) {
        float command = wheel[i];
        if (largest > wheel_limit) command *= wheel_limit / largest;
        command *= wheels.forward_sign[i];
        next_rpm[i] = (int16_t)(command >= 0.0f ? command + 0.5f : command - 0.5f);
        chassis_heading.wheel_rpm[i] = next_rpm[i];
    }
    chassis_heading.translation_rpm = translation;
    chassis_heading.correction_rpm = rotation;
    chassis_heading.cycles++;
    return 1U;
}

/* Called after the normal motion deadline. The final waypoint still has
 * to pass the same position, heading and settle checks. */
static uint8_t path_finish_grace(void)
{
    return !preparing && chassis_heading.action == 2U && chassis_path.active &&
        chassis_heading.cycles != 0U && chassis_path.node_index + 1U == chassis_path.node_count &&
        chassis_path.remaining_mm <= PATH_FINISH_GRACE_MM &&
        chassis_motion.elapsed_ms < CHASSIS_MAX_TIMEOUT_MS &&
        chassis_motion.elapsed_ms - chassis_motion.timeout_ms < PATH_FINISH_GRACE_MS;
}

static uint8_t path_imu_ready(uint32_t now, uint8_t fresh)
{
    uint32_t paused_ms;
    if (!imu_paused) {
        uint8_t i, failed_address = 0U;
        if (fresh) return 1U;
        if (preparing || chassis_heading.action != 2U || !chassis_path.active ||
            imu_pause_used >= PATH_IMU_PAUSE_BUDGET_MS) {
            fail(CHASSIS_IMU_OFFLINE, 0U);
            return 0U;
        }
        failed_address = send_wheel_stops();
        if (failed_address != 0U) {
            fail(CHASSIS_TX_ERROR, failed_address);
            return 0U;
        }
        imu_paused = 1U;
        imu_pause_started = now;
        step = waiting = settling = 0U;
        chassis_heading.pending_address = chassis_heading.pending_function = 0U;
        chassis_heading.settled_ms = 0U;
        translation = rotation = yaw_integral = yaw_rpm_remainder = yaw_rate = 0.0f;
        chassis_heading.translation_rpm = chassis_heading.correction_rpm = 0.0f;
        for (i = 0U; i < 4U; i++) {
            stalled_ms[i] = 0U;
            next_rpm[i] = chassis_heading.wheel_rpm[i] = 0;
        }
        Chassis_PathResetVelocity();
        return 0U;
    }

    paused_ms = now - imu_pause_started;
    if (paused_ms >= PATH_IMU_PAUSE_BUDGET_MS - imu_pause_used) {
        fail(CHASSIS_IMU_OFFLINE, 0U);
        return 0U;
    }
    if (!fresh || paused_ms < TRAVEL_SETTLE_MS) return 0U;
    imu_pause_used += paused_ms;
    imu_paused = 0U;
    started += paused_ms;
    chassis_motion.elapsed_ms = now - started;
    previous_yaw = sample.angle_deg[2];
    previous_angle_tick = sample.angle_tick;
    previous_angle_count = sample.angle_count;
    last_cycle = cycle_started = now;
    return 1U;
}

void Chassis_HeadingTask(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t i, function;
    if (chassis_motion.state != CHASSIS_RUNNING) return;
    chassis_motion.elapsed_ms = now - started;
    if (!path_imu_ready(now, IMU_GetData(&sample))) return;
    chassis_heading.yaw_deg = sample.angle_deg[2];
    if (chassis_heading.action == 1U) {
        if (sample.angle_count != turn_previous_count) {
            if ((uint32_t)(sample.angle_tick - turn_previous_tick) > IMU_TIMEOUT_MS) {
                fail(CHASSIS_IMU_OFFLINE, 0U); return;
            }
            chassis_heading.turned_deg += wrap(sample.angle_deg[2] - turn_previous_yaw) * tuning.imu_yaw_sign;
            turn_previous_yaw = sample.angle_deg[2];
            turn_previous_count = sample.angle_count;
            turn_previous_tick = sample.angle_tick;
        }
        chassis_heading.remaining_turn_deg = chassis_heading.target_turn_deg - chassis_heading.turned_deg;
        chassis_heading.yaw_error_deg = chassis_heading.remaining_turn_deg;
        /* Planned 90/180-degree motion is valid. Abort substantial wrong-way
         * travel or excessive overshoot instead of applying the translation guard. */
        if ((chassis_heading.target_turn_deg > 0.0f && chassis_heading.turned_deg < -tuning.max_yaw_error_deg) ||
            (chassis_heading.target_turn_deg < 0.0f && chassis_heading.turned_deg > tuning.max_yaw_error_deg) ||
            absf(chassis_heading.turned_deg) > absf(chassis_heading.target_turn_deg) + tuning.max_yaw_error_deg) {
            fail(CHASSIS_HEADING_ERROR, 0U); return;
        }
    } else {
        chassis_heading.yaw_error_deg = wrap(chassis_heading.target_yaw_deg - sample.angle_deg[2]) * tuning.imu_yaw_sign;
        if (absf(chassis_heading.yaw_error_deg) > tuning.max_yaw_error_deg) {
            fail(CHASSIS_HEADING_ERROR, 0U); return;
        }
    }
    if ((preparing && chassis_motion.elapsed_ms >= PREPARE_MS) ||
        (chassis_motion.elapsed_ms >= chassis_motion.timeout_ms && !path_finish_grace())) {
        fail(CHASSIS_MOVE_TIMEOUT, 0U); return;
    }
    if (waiting) {
        i = (uint8_t)(step % 4U);
        if (!reply_received(wheels.address[i], pending_function, i)) {
            if (chassis_motion.state != CHASSIS_RUNNING) return;
            if ((uint32_t)(now - request_tick) >= RESPONSE_MS)
                fail(pending_function == 0xF6U || pending_function == 0xFEU || pending_function == 0xF3U ?
                     CHASSIS_ACK_ERROR : CHASSIS_FEEDBACK_ERROR, wheels.address[i]);
            return;
        }
        waiting = 0U;
        step++;
        chassis_heading.pending_address = chassis_heading.pending_function = 0U;
    }
    if (preparing && step == 16U) {
        for (i = 0U; i < 4U; i++) {
            origin[i] = previous_position[i] = position[i];
            next_rpm[i] = measured_speed[i] = 0;
            stalled_ms[i] = 0U;
            chassis_motion.measured_delta[i] = chassis_motion.expected_delta[i] = 0;
        }
        odo_forward = odo_left = yaw_integral = 0.0f;
        previous_odo_theta = chassis_heading.action == 1U ? 0.0f : -chassis_heading.yaw_error_deg;
        preparing = 0U;
        chassis_heading.phase = 2U;
        last_cycle = now;
        cycle_started = now;
        step = 0U;
    }
    if (preparing) {
        function = step < 4U ? 0xFEU : (step < 8U ? 0xF3U : (step < 12U ? 0x3AU : 0x36U));
        issue((uint8_t)(step % 4U), function);
        return;
    }
    if (step == 0U) {
        if ((uint32_t)(now - cycle_started) < PERIOD_MS) return;
        cycle_started = now;
    }
    if (step == 12U && !compute(now)) return;
    if (step == 16U) {
        /* All four F6 commands were accepted before this broadcast trigger.
         * Broadcast ACK behavior differs by motor configuration: monitor fresh
         * wheel position/speed on the next cycle rather than assume an ACK. */
        Emm_V5_Synchronous_motion(0U);
        if (can_last_tx_status != HAL_OK) { fail(CHASSIS_TX_ERROR, 0U); return; }
        step = 0U;
        return;
    }
    function = step < 4U ? 0x36U : (step < 8U ? 0x35U : (step < 12U ? 0x3AU : 0xF6U));
    issue((uint8_t)(step % 4U), function);
}
