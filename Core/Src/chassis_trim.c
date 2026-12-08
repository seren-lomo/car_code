#include "chassis_trim.h"
#include "arm_config.h"
#include "chassis_heading.h"
#include "imu.h"
#include "route_uart.h"

#if CHASSIS_TRIM_ENABLED
#define TRIM_QUERY 0U
#define TRIM_MOVE 1U
#define TRIM_COMPLETE 2U
#define TRIM_COMMAND_BYTES 17U
#define TRIM_STATUS_BYTES 14U
#define TRIM_MAX_MOVE_MM 150L
#define TRIM_WATCHDOG_MS 2000U
#define TRIM_MAX_MOVES 32U

volatile ChassisTrimStatus_t chassis_trim_status;

typedef struct {
    uint32_t id;
    int32_t dx, dy;
    uint8_t op;
} TrimCommand_t;

/* Retain every accepted command in this session, plus one COMPLETE. */
static TrimCommand_t history[TRIM_MAX_MOVES+1U];
static uint8_t used_commands, active_axis, axis_running, heading_valid, preparing_pose;
#if CHASSIS_ARM_COMBINED_TEST_MODE
static uint8_t arm_claimed;
#endif
static uint16_t event_sequence;
static uint32_t last_contact;
static float raw_heading;

static uint32_t read_u32(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void put16(uint8_t *p,uint16_t n) { p[0]=(uint8_t)n; p[1]=(uint8_t)(n>>8); }
static void put32(uint8_t *p,uint32_t n)
{ p[0]=(uint8_t)n; p[1]=(uint8_t)(n>>8); p[2]=(uint8_t)(n>>16); p[3]=(uint8_t)(n>>24); }

static void report(uint16_t sequence,uint8_t reason)
{
    uint8_t out[TRIM_STATUS_BYTES+10U]={0xA5U,0x5AU,1U,TYPE_TRIM_STATUS};
    put16(out+4,sequence); put16(out+6,TRIM_STATUS_BYTES);
    put32(out+8,chassis_trim_status.session_id); put32(out+12,chassis_trim_status.command_id);
    out[16]=chassis_trim_status.state; out[17]=reason;
    put32(out+18,chassis_trim_status.tick);
    put16(out+22,Route_CRC16(out+2,TRIM_STATUS_BYTES+6U));
    if(!RouteUART_Send(out,sizeof(out))) route_status.tx_drops++;
}
static void set_state(ChassisTrimState_t state,ChassisTrimReason_t reason)
{
    chassis_trim_status.state=(uint8_t)state; chassis_trim_status.reason=(uint8_t)reason;
    chassis_trim_status.tick=HAL_GetTick();
    report(++event_sequence,(uint8_t)reason);
}
void ChassisTrim_Init(void)
{
    ChassisTrimStatus_t empty={0};
    chassis_trim_status=empty;
    used_commands=axis_running=heading_valid=0U;
    event_sequence=0U;
#if CHASSIS_ARM_COMBINED_TEST_MODE
    arm_claimed=0U;
#endif
}
uint8_t ChassisTrim_IsActive(void)
{
    return chassis_trim_status.state==TRIM_WAIT_VISION ||
        chassis_trim_status.state==TRIM_MOVING || chassis_trim_status.state==TRIM_SETTLED;
}

#if CHASSIS_ARM_COMBINED_TEST_MODE
uint8_t ChassisTrim_ClaimArm(void)
{
    if(arm_claimed || chassis_trim_status.state!=TRIM_DONE || Chassis_IsBusy() ||
       chassis_motion.state==CHASSIS_FAULT) return 0U;
    arm_claimed=1U;
    return 1U;
}
#endif

RouteResult_t ChassisTrim_Begin(void)
{
    RouteResult_t result;
    if(ChassisTrim_IsActive() || Chassis_IsBusy()) return ROUTE_BUSY;
#if CHASSIS_ARM_COMBINED_TEST_MODE
    arm_claimed=0U;
#endif
    if(++chassis_trim_status.session_id==0U) chassis_trim_status.session_id=1U;
    chassis_trim_status.command_id=0U;
    chassis_trim_status.forward_mm=0.0f; chassis_trim_status.left_mm=0.0f;
    used_commands=axis_running=heading_valid=0U;
    last_contact=HAL_GetTick();
    if(chassis_motion.state==CHASSIS_FAULT) {
        set_state(TRIM_FAULT,TRIM_REASON_CHASSIS);
        return ROUTE_BAD_STATE;
    }
    result=Route_PrepareTrimPose();
    if(result!=ROUTE_OK) {
        set_state(TRIM_FAULT,TRIM_REASON_ARM);
        return result;
    }
    preparing_pose=(uint8_t)(Route_CheckTrimPose()==ROUTE_BUSY);
    set_state(TRIM_WAIT_VISION,TRIM_REASON_NONE);
    return ROUTE_OK;
}

static void save_axis_odometry(void)
{
    if(!axis_running) return;
    chassis_trim_status.forward_mm+=chassis_heading.forward_mm;
    chassis_trim_status.left_mm+=chassis_heading.left_mm;
    axis_running=0U;
}
static void abort_trim(ChassisTrimReason_t reason)
{
    save_axis_odometry();
    if(Chassis_IsBusy()) Chassis_Stop();
    set_state(TRIM_FAULT,reason);
}
void ChassisTrim_Stop(void)
{
    if(ChassisTrim_IsActive()
#if CHASSIS_ARM_COMBINED_TEST_MODE
       || (chassis_trim_status.state==TRIM_DONE && !arm_claimed)
#endif
       ) abort_trim(TRIM_REASON_STOP);
    else if(Chassis_IsBusy()) Chassis_Stop();
}

static uint8_t watchdog_expired(void)
{
    if(!ChassisTrim_IsActive() || (uint32_t)(HAL_GetTick()-last_contact)<TRIM_WATCHDOG_MS)
        return 0U;
    abort_trim(TRIM_REASON_WATCHDOG);
    return 1U;
}

RouteResult_t ChassisTrim_Command(const uint8_t *p,uint16_t length,uint16_t sequence)
{
    uint32_t session;
    uint8_t i;
    TrimCommand_t command;
    RouteResult_t safe;
    IMU_Data_t imu;
    (void)watchdog_expired();
    if(length!=TRIM_COMMAND_BYTES) return ROUTE_BAD_LENGTH;
    session=read_u32(p); command.id=read_u32(p+4); command.op=p[8];
    command.dx=(int32_t)read_u32(p+9); command.dy=(int32_t)read_u32(p+13);
    if(command.op>TRIM_COMPLETE || (command.op!=TRIM_MOVE && (command.dx || command.dy)))
        return ROUTE_BAD_VALUE;
    if(session!=chassis_trim_status.session_id && !(command.op==TRIM_QUERY && !session)) return ROUTE_BAD_ID;
    if(command.op==TRIM_QUERY) {
        if(command.id) return ROUTE_BAD_VALUE;
        if(session && ChassisTrim_IsActive()) last_contact=HAL_GetTick();
        report(sequence,chassis_trim_status.reason);
        return ROUTE_OK;
    }
    if(!session || !command.id) return ROUTE_BAD_ID;
    if(chassis_trim_status.state==TRIM_FAULT) return ROUTE_BAD_STATE;
    for(i=0U;i<used_commands;i++) {
        const TrimCommand_t *old=&history[i];
        if(old->id!=command.id) continue;
        if(old->op!=command.op || old->dx!=command.dx || old->dy!=command.dy) return ROUTE_CONFLICT;
        if(ChassisTrim_IsActive()) last_contact=HAL_GetTick();
        report(sequence,chassis_trim_status.reason);
        return ROUTE_OK;
    }
    if(chassis_trim_status.state==TRIM_MOVING || Chassis_IsBusy()) return ROUTE_BUSY;
    if(!ChassisTrim_IsActive() || chassis_motion.state==CHASSIS_FAULT) return ROUTE_BAD_STATE;
    if(command.id<chassis_trim_status.command_id) return ROUTE_BAD_ID;
    if(command.dx < -TRIM_MAX_MOVE_MM || command.dx>TRIM_MAX_MOVE_MM ||
       command.dy < -TRIM_MAX_MOVE_MM || command.dy>TRIM_MAX_MOVE_MM) {
        report(sequence,TRIM_REASON_RANGE);
        return ROUTE_BAD_VALUE;
    }
    if(command.op==TRIM_MOVE && used_commands>=TRIM_MAX_MOVES) {
        report(sequence,TRIM_REASON_SESSION_LIMIT);
        return ROUTE_BAD_STATE;
    }
    safe=Route_CheckTrimPose();
    if(safe!=ROUTE_OK) { report(sequence,TRIM_REASON_ARM); return safe; }
    if(command.op==TRIM_MOVE && !IMU_GetData(&imu)) {
        report(sequence,TRIM_REASON_IMU);
        return ROUTE_BAD_STATE;
    }
    history[used_commands++]=command;
    chassis_trim_status.command_id=command.id;
    last_contact=HAL_GetTick();
    if(command.op==TRIM_COMPLETE) set_state(TRIM_DONE,TRIM_REASON_NONE);
    else if(!command.dx && !command.dy) set_state(TRIM_SETTLED,TRIM_REASON_NONE);
    else {
        if(!heading_valid) { raw_heading=imu.angle_deg[2]; heading_valid=1U; }
        active_axis=CHASSIS_FINE_FORWARD;
        set_state(TRIM_MOVING,TRIM_REASON_NONE);
    }
    return ROUTE_OK;
}

void ChassisTrim_Task(void)
{
    IMU_Data_t imu;
    const TrimCommand_t *command;
    ChassisResult_t result;
    RouteResult_t safe;
    if(!ChassisTrim_IsActive() || watchdog_expired()) return;
    if(chassis_motion.state==CHASSIS_FAULT) { abort_trim(TRIM_REASON_CHASSIS); return; }
    safe=Route_CheckTrimPose();
    if(preparing_pose && safe==ROUTE_BUSY) return;
    if(safe!=ROUTE_OK) { abort_trim(TRIM_REASON_ARM); return; }
    preparing_pose=0U;
    if(chassis_trim_status.state!=TRIM_MOVING) return;
    if(!IMU_GetData(&imu)) { abort_trim(TRIM_REASON_IMU); return; }
    if(axis_running) {
        Chassis_Task();
        if(chassis_motion.state==CHASSIS_FAULT) { abort_trim(TRIM_REASON_CHASSIS); return; }
        if(chassis_motion.state==CHASSIS_STOPPED) { abort_trim(TRIM_REASON_STOP); return; }
        if(chassis_motion.state!=CHASSIS_DONE) return;
        save_axis_odometry();
        active_axis++;
    }
    command=&history[used_commands-1U];
    while(active_axis<=CHASSIS_FINE_LEFT) {
        int32_t distance=active_axis==CHASSIS_FINE_FORWARD ? command->dx : command->dy;
        if(!distance) { active_axis++; continue; }
        result=Chassis_TrimTranslate((ChassisFineAxis_t)active_axis,(float)distance,CHASSIS_FINE_MOVE_RPM,raw_heading);
        if(result!=CHASSIS_OK) { abort_trim(TRIM_REASON_CHASSIS); return; }
        axis_running=1U;
        return;
    }
    set_state(TRIM_SETTLED,TRIM_REASON_NONE);
}
#endif
