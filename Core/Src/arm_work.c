#include "arm_work.h"
#include "chassis_trim.h"
#include "arm_config.h"
#include "route_uart.h"
#include "chassis_motion.h"
#include "tim.h"

#define TYPE_ARM_COMMAND 0x31U
#define TYPE_ARM_STATUS  0x32U
#define TYPE_ARM_EVENT   0x83U
#define ARM_COMMAND_BYTES 32U
#define ARM_STATUS_BYTES 52U
#define CMD_ZERO 1U
#define CMD_ALIGN 2U
#define CMD_PICK 3U
#define CMD_GRIP_DONE 4U
#define CMD_FINISH 5U
#define CMD_TEST_BEGIN 6U
#define CMD_TRAY_PLACE 7U
#define CMD_TRAY_RELOAD_PICK 8U
#define CMD_GRIP_ABORT 9U
#define CMD_ALIGN_PICK 10U

#if ARM_TRAY_ENABLED
#define TRAY_CAPACITY 3U
typedef enum {
    TRAY_PARK, TRAY_PICK_ORIGIN, TRAY_PICK_TURN, TRAY_PICK_LOWER, TRAY_GRIP, TRAY_MOVE_TO_SLOT,
    TRAY_RELEASE, TRAY_ADVANCE, TRAY_COMPLETE,
    TRAY_LOAD_TURN, TRAY_LOAD_REACH, TRAY_LOAD_SWEEP, TRAY_LOAD_LOWER, TRAY_LOAD_LIFT, TRAY_LOAD_RETURN
} TrayAction_t;
static const TrayAction_t tray_load_actions[]={                                         
    TRAY_LOAD_TURN,TRAY_LOAD_REACH,TRAY_LOAD_LOWER,TRAY_RELEASE,
    TRAY_LOAD_LIFT,TRAY_LOAD_RETURN,TRAY_COMPLETE
};
static const TrayAction_t tray_processing_load_actions[]={
    TRAY_LOAD_SWEEP,TRAY_LOAD_LOWER,TRAY_RELEASE,TRAY_LOAD_LIFT,TRAY_LOAD_RETURN,TRAY_COMPLETE
};
static const TrayAction_t tray_unload_actions[]={
    TRAY_PICK_ORIGIN,TRAY_PICK_TURN,TRAY_PICK_LOWER,TRAY_GRIP,TRAY_MOVE_TO_SLOT,TRAY_RELEASE,
    TRAY_PARK,TRAY_ADVANCE,TRAY_COMPLETE
};
static const TrayAction_t tray_departure_actions[]={
    TRAY_PARK,TRAY_ADVANCE,TRAY_PICK_ORIGIN,TRAY_COMPLETE
};
#define TRAY_OVERLAP_FLAG 0x80U
static const TrayAction_t *tray_actions;
static uint8_t storage_departure;
static uint8_t tray_step, tray_count, tray_head, tray_index, tray_pwm_started;
static uint8_t transfer_pending;
static uint8_t tray_index_pick, tray_turn_started;
static uint8_t tray_waiting, tray_uncertain, claw_holding, destination_slot, destination_mask;
static uint32_t tray_wait_at, tray_index_at, tray_turn_tx_before;
static int32_t destination_pose[3];
static uint8_t placed_slots[TRAY_CAPACITY], placed_count, reloaded_count;
#endif

volatile ArmWorkStatus_t arm_work_status;
volatile ArmWorkDebug_t arm_work_debug;
#define AXIS_BIT(axis) ((uint8_t)(1U<<(axis)))
typedef struct {
    uint8_t axis_mask;
    int32_t target[ARM_AXIS_COUNT];
} ArmPlanStep_t;

static uint8_t managed, plan_count, plan_index, moving, origin_index;
static uint8_t saved[ARM_COMMAND_BYTES], have_saved;
static uint32_t highest_command, debug_trigger;
#if ARM_STANDALONE_ENABLED
static uint32_t last_test_session;
#endif
static ArmPlanStep_t plan_steps[5];
static int32_t aligned_z;
static uint32_t plan_done_state, claw_closed_at;
static uint8_t grip_abort_pending;
enum {
    ALIGN_YAW_CLEARANCE, ALIGN_YAW_MICRO, ALIGN_YAW_MATERIAL,
    ALIGN_YAW_TRAY_RETURN, ALIGN_YAW_TRAY_PICK, ALIGN_YAW_PROCESSING_PARK, ALIGN_YAW_TRAY_TRANSFER,
    ALIGN_YAW_DEPARTURE
};
static uint8_t plan_align_yaw;
static uint16_t event_sequence;

static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static uint32_t u32(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void put16(uint8_t *p,uint16_t n) {p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);}
static void put32(uint8_t *p,uint32_t n)
{p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8);p[2]=(uint8_t)(n>>16);p[3]=(uint8_t)(n>>24);}
static uint8_t work_known(uint16_t w)
{ return w>=ROUTE_WORK_MATERIAL_1 && w<=ROUTE_WORK_STORAGE_2; }
static uint8_t material_work(void)
{
    return arm_work_status.work_id == ROUTE_WORK_MATERIAL_1 ||
        arm_work_status.work_id == ROUTE_WORK_MATERIAL_2;
}

#if ARM_TRAY_ENABLED
static uint8_t processing_work(void)
{
    return arm_work_status.work_id==ROUTE_WORK_PROCESSING_1 ||
        arm_work_status.work_id==ROUTE_WORK_PROCESSING_2;
}
static int32_t tray_pick_yaw_target(void)
{
    if(arm_work_status.work_id==ROUTE_WORK_STORAGE_1 || arm_work_status.work_id==ROUTE_WORK_STORAGE_2)
        return ARM_STORAGE_TRAY_PICK_YAW_CDEG;
    return processing_work() ? ARM_PROCESSING_TRAY_YAW_CDEG : ARM_TRAY_YAW_CDEG;
}
static int32_t tray_load_yaw_target(void)
{
    return processing_work() ? ARM_PROCESSING_TRAY_LOAD_YAW_CDEG : ARM_TRAY_YAW_CDEG;
}
static uint8_t tray_loading_work(void)
{
    return material_work() || (processing_work() && placed_count==TRAY_CAPACITY && reloaded_count<placed_count);
}
#endif

static void claw_set_compare(uint16_t compare)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, compare);
}
static void claw_open_to(uint16_t compare)
{
    claw_set_compare(compare);
#if ARM_TRAY_ENABLED
    claw_holding=0U;
#endif
}
static void claw_open(void)
{
    claw_open_to(ARM_CLAW_OPEN_COMPARE);
}
static void claw_close(void)
{
    claw_set_compare(ARM_CLAW_CLOSED_COMPARE);
#if ARM_TRAY_ENABLED
    claw_holding=1U;
#endif
}
static void cancel_claw(void)
{
#if ARM_TRAY_ENABLED
    if(tray_actions || claw_holding) tray_uncertain=1U;
    tray_actions=0;
    storage_departure=0U;
    if(claw_holding) return;
#endif
    claw_open();
}

static uint8_t origins(void)
{
    uint8_t i;
    for(i=0;i<3U;i++) if(!arm_motor_status[i].homed || arm_motor_status[i].state==ARM_MOTOR_FAULT) return 0U;
    return 1U;
}
static uint8_t axis_target_ok(uint8_t axis,int32_t value)
{
    return value>=arm_motor_config[axis].min_cdeg && value<=arm_motor_config[axis].max_cdeg &&
        (axis!=ARM_Z || value<=ARM_Z_MAX_CDEG);
}
static uint8_t pose_ok(uint8_t axis,int32_t value)
{
    return axis_target_ok(axis,value) && (axis!=ARM_YAW || value<=ARM_YAW_MAX_CDEG);
}
static void report(void)
{
    uint8_t out[ARM_STATUS_BYTES+10U]={0xA5U,0x5AU,1U,TYPE_ARM_EVENT},i;
    uint16_t flags=0U;
    put16(out+4,++event_sequence); put16(out+6,ARM_STATUS_BYTES);
    put32(out+8,arm_work_status.route_id); put16(out+12,arm_work_status.point_index);
    put16(out+14,arm_work_status.work_id); put32(out+16,arm_work_status.command_id);
    put32(out+20,arm_work_status.aligned_command_id);
    out[24]=(uint8_t)arm_work_status.state; out[25]=(uint8_t)arm_work_status.fault;
    out[26]=arm_work_status.active_axis; out[27]=arm_work_status.opcode;
    if(origins()) flags|=1U;
    if(arm_work_status.state==ARM_WORK_READY_LEAVE || arm_work_status.state==ARM_WORK_READY) flags|=2U;
    /* Bit 2 marks the external GRIP_DONE handshake, including at material stations. */
    flags|=4U;
    if(ARM_STANDALONE_ENABLED) flags|=8U;
#if ARM_TRAY_ENABLED
    flags|=16U;
    if(tray_uncertain) flags|=32U;
    if(tray_actions==tray_departure_actions) flags|=64U;
    out[30]=tray_count;
    out[31]=destination_slot;
#endif
    if(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_MOTOR &&
       arm_work_status.active_axis<ARM_AXIS_COUNT) {
        const volatile ArmCANDiag_t *diag=&arm_can_diag[arm_work_status.active_axis];
        if(diag->fault_code!=ARM_MOTOR_OK) {
            const uint16_t driver_flags=diag->fault_flags;
            /* Bits 6..8: motor fault. Bits 9..12: CAN stage.
             * Bits 13..15: captured driver status bits 0, 2 and 3.
             */
            flags|=(uint16_t)(((diag->fault_code&7U)<<6) | ((diag->fault_stage&15U)<<9) |
                ((driver_flags&1U)<<13) | ((driver_flags&0x0CU)<<12));
        }
    }
    put16(out+28,flags);
    for(i=0;i<3U;i++) {
        put32(out+32+4U*i,(uint32_t)arm_motor_status[i].position_cdeg);
        put32(out+44+4U*i,(uint32_t)arm_work_status.target_cdeg[i]);
    }
    put32(out+56,HAL_GetTick()); put16(out+60,Route_CRC16(out+2,58U));
    if(!RouteUART_Send(out,sizeof(out))) route_status.tx_drops++;
}
static void state(uint32_t value)
{
    arm_work_status.state=value; arm_work_status.tick=HAL_GetTick(); report();
}
static void fail(uint32_t fault,uint8_t axis)
{
    uint8_t was_managed=managed;
#if ARM_TRAY_ENABLED
    const uint8_t traveling_while_parking=(uint8_t)(tray_actions==tray_departure_actions &&
        route_status.state==ROUTE_RUNNING);
#endif
    uint32_t id=arm_work_status.route_id; uint16_t index=arm_work_status.point_index;
    arm_work_status.fault=fault; arm_work_status.active_axis=axis;
    plan_count=plan_index=moving=0U; managed=0U;
    grip_abort_pending=0U;
    ArmCAN_StopAll();
    cancel_claw();
    state(ARM_WORK_FAULT);
    if(!ARM_STANDALONE_ENABLED && was_managed && route_status.state==ROUTE_WAIT_WORK)
        Route_CompleteWork(id,index,0U);
#if ARM_TRAY_ENABLED
    else if(traveling_while_parking) Route_Stop();
#endif
}
HAL_StatusTypeDef ArmWork_Init(void)
{
    uint8_t i;
    ArmWorkStatus_t empty={0}; ArmWorkDebug_t debug={0};
    arm_work_status=empty; arm_work_debug=debug;
#if ARM_TRAY_ENABLED
    tray_actions=0;
    storage_departure=0U;
    tray_count=tray_head=tray_pwm_started=tray_uncertain=0U;
    tray_index=TRAY_CAPACITY; /* Unindexed until safely parked on the first transfer. */
    destination_slot=destination_mask=0U;
#endif
    managed=plan_count=plan_index=moving=origin_index=have_saved=0U;
    grip_abort_pending=0U;
    highest_command=debug_trigger=event_sequence=0U;
#if ARM_STANDALONE_ENABLED
    last_test_session=0U;
#endif
    arm_work_status.active_axis=255U;
    for(i=0;i<3U;i++) {
        arm_motor_config[i].pulses_per_rev=ARM_PULSES_PER_REV;
        arm_motor_config[i].acceleration=ARM_ACCELERATION;
        arm_motor_config[i].tolerance_cdeg=ARM_TOLERANCE_CDEG;
    }
    arm_motor_config[ARM_Z].rpm=ARM_Z_RPM;
    arm_motor_config[ARM_Z].min_cdeg=ARM_Z_MIN_CDEG; arm_motor_config[ARM_Z].max_cdeg=ARM_Z_MAX_CDEG;
#if ARM_TRAY_ENABLED && ARM_PROCESSING_PARK_Z_CDEG > ARM_Z_MAX_CDEG
    arm_motor_config[ARM_Z].max_cdeg=ARM_PROCESSING_PARK_Z_CDEG;
#endif
    arm_motor_config[ARM_YAW].rpm=ARM_YAW_RPM;
    arm_motor_config[ARM_YAW].min_cdeg=ARM_YAW_MIN_CDEG; arm_motor_config[ARM_YAW].max_cdeg=ARM_YAW_TRAVEL_MAX_CDEG;
    arm_motor_config[ARM_REACH].rpm=ARM_REACH_RPM;
    arm_motor_config[ARM_REACH].acceleration=ARM_REACH_ACCELERATION;
    arm_motor_config[ARM_REACH].min_cdeg=ARM_REACH_MIN_CDEG; arm_motor_config[ARM_REACH].max_cdeg=ARM_REACH_MAX_CDEG;
    claw_open();
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK) return HAL_ERROR;
    return ArmCAN_Init();
}
static void start_plan(uint32_t after)
{
    plan_count=plan_index=moving=0U;
    plan_align_yaw=ALIGN_YAW_CLEARANCE; plan_done_state=after;
#if ARM_TRAY_ENABLED
    transfer_pending=0U;
#endif
}
static void plan_axis(uint8_t axis,int32_t target)
{
    ArmPlanStep_t *step=&plan_steps[plan_count++];
    step->axis_mask=AXIS_BIT(axis);
    step->target[axis]=target;
}
static void plan_linear_axes(int32_t z,int32_t reach)
{
    ArmPlanStep_t *step=&plan_steps[plan_count++];
    step->axis_mask=AXIS_BIT(ARM_Z)|AXIS_BIT(ARM_REACH);
    step->target[ARM_Z]=z;
    step->target[ARM_REACH]=reach;
}
static void plan_pose_axes(uint8_t mask,const int32_t *pose)
{
    ArmPlanStep_t *step=&plan_steps[plan_count++];
    uint8_t axis;
    step->axis_mask=mask;
    for(axis=0U;axis<ARM_AXIS_COUNT;axis++) step->target[axis]=pose[axis];
}
static void lift_after_grip_abort(void)
{
    grip_abort_pending=0U;
    claw_open();
    arm_work_status.aligned_command_id=0U;
    arm_work_status.target_cdeg[ARM_Z]=aligned_z;
    start_plan(ARM_WORK_WAIT_VISION);
    plan_axis(ARM_Z,aligned_z);
    state(ARM_WORK_LIFTING);
}
/* Full-pose yaw moves use clearance; ALIGN micro moves have a separate gate. */
static uint8_t clearance_ok(void)
{
    return pose_ok(ARM_Z,ARM_CLEAR_Z_CDEG) &&
        ARM_CLEAR_Z_CDEG>=ARM_YAW_MIN_Z_CDEG &&
        pose_ok(ARM_REACH,ARM_CLEAR_REACH_CDEG);
}
static uint8_t yaw_clear_now(void)
{
    return clearance_ok() && arm_motor_status[ARM_Z].position_cdeg>=ARM_YAW_MIN_Z_CDEG &&
        ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG);
}
static uint8_t parallel_retract_ok(void)
{
    return ARM_PARALLEL_RETRACT_ENABLE &&
        arm_motor_status[ARM_Z].position_cdeg>=ARM_PARALLEL_RETRACT_MIN_Z_CDEG;
}
static uint8_t pose_plan(const int32_t *pose,uint32_t after)
{
    uint8_t i,move_clear_reach=1U;
    if(!clearance_ok()) return 0U;
    for(i=0U;i<ARM_AXIS_COUNT;i++) if(!axis_target_ok(i,pose[i])) return 0U;
    /* Material alignment normally reuses clearance left by a tray operation.
     * An explicit return to the photo origin after an empty grip may use clearance. */
    if(after==ARM_WORK_ALIGNED) {
        if(ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG)) {
            move_clear_reach=0U;
        } else if(material_work() &&
#if ARM_TRAY_ENABLED
                  !storage_departure &&
#endif
                  (arm_work_status.state!=ARM_WORK_WAIT_VISION ||
                   arm_work_status.opcode!=CMD_GRIP_ABORT ||
                   pose[ARM_Z] || pose[ARM_YAW] || pose[ARM_REACH])) return 0U;
    }
    start_plan(after);
    if(move_clear_reach && parallel_retract_ok()) {
        plan_linear_axes(ARM_CLEAR_Z_CDEG,ARM_CLEAR_REACH_CDEG);
    } else {
        plan_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
        if(move_clear_reach) plan_axis(ARM_REACH,ARM_CLEAR_REACH_CDEG);
    }
    plan_axis(ARM_YAW,pose[ARM_YAW]);
    plan_linear_axes(pose[ARM_Z],pose[ARM_REACH]);
    for(i=0U;i<ARM_AXIS_COUNT;i++) arm_work_status.target_cdeg[i]=pose[i];
    return 1U;
}
static int64_t distance_cdeg(int32_t a,int32_t b)
{
    int64_t d=(int64_t)a-b;return d<0?-d:d;
}
static uint8_t direct_align_yaw_ok(int32_t target,uint8_t yaw_mode,uint8_t after_clear_lift)
{
    const int32_t reach=arm_motor_status[ARM_REACH].position_cdeg;
    const int32_t reach_max=arm_motor_config[ARM_REACH].max_cdeg;
    const int32_t yaw=arm_motor_status[ARM_YAW].position_cdeg;
    const int64_t step=distance_cdeg(target,yaw);
    /* At the material camera's upper position, allow a wider correction
     * inside the work-origin sector. Keep the normal micro limit elsewhere.
     */
    if(step>ARM_ALIGN_MICRO_YAW_STEP_CDEG &&
       (yaw_mode!=ALIGN_YAW_MATERIAL || !material_work() || step>ARM_MATERIAL_ALIGN_YAW_STEP_CDEG ||
        distance_cdeg(yaw,0)>ARM_MATERIAL_ALIGN_YAW_LIMIT_CDEG ||
        distance_cdeg(target,0)>ARM_MATERIAL_ALIGN_YAW_LIMIT_CDEG ||
        (!after_clear_lift && !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG)))) return 0U;
    /* Use the visual reach move's arrival tolerance at both direct yaw boundaries. */
    return pose_ok(ARM_YAW,target) &&
        (after_clear_lift || arm_motor_status[ARM_Z].position_cdeg>=ARM_ALIGN_MICRO_MIN_Z_CDEG) &&
        (reach>=ARM_ALIGN_MICRO_MIN_REACH_CDEG ||
         ArmCAN_PositionWithinCustomTolerance(ARM_REACH,ARM_ALIGN_MICRO_MIN_REACH_CDEG,
                                             ARM_ALIGN_REACH_TOLERANCE_CDEG)) &&
        (reach<=reach_max || ArmCAN_PositionWithinCustomTolerance(ARM_REACH,reach_max,
                                                                 ARM_ALIGN_REACH_TOLERANCE_CDEG));
}
static uint8_t align_plan(const int32_t *pose,uint8_t align_pick)
{
    uint8_t i,move[ARM_AXIS_COUNT],mask=0U,lift_for_yaw=0U;
    const int32_t current_z=arm_motor_status[ARM_Z].position_cdeg;
    uint8_t lift_first,clear_low_reach,retract_first,parallel_material,parallel_linear,parallel_descent,yaw_mode;
    for(i=0U;i<ARM_AXIS_COUNT;i++) {
        move[i]=(uint8_t)(distance_cdeg(pose[i],arm_motor_status[i].position_cdeg)>arm_motor_config[i].tolerance_cdeg);
        if(move[i]) mask|=AXIS_BIT(i);
    }
    yaw_mode=distance_cdeg(pose[ARM_YAW],arm_motor_status[ARM_YAW].position_cdeg)>ARM_ALIGN_MICRO_YAW_STEP_CDEG ?
        ALIGN_YAW_MATERIAL : ALIGN_YAW_MICRO;
    if(move[ARM_YAW] && !direct_align_yaw_ok(pose[ARM_YAW],yaw_mode,0U)) {
        if(align_pick && current_z<ARM_ALIGN_MICRO_MIN_Z_CDEG &&
           direct_align_yaw_ok(pose[ARM_YAW],yaw_mode,1U)) lift_for_yaw=1U;
        else return pose_plan(pose,ARM_WORK_ALIGNED);
    }

    /* Lift before horizontal alignment and lower after it. When extending
     * from below the visual clearance height, first clear it without a reach detour.
     */
    clear_low_reach=(uint8_t)(move[ARM_REACH] && current_z<ARM_ALIGN_MICRO_MIN_Z_CDEG &&
        (!move[ARM_Z] || pose[ARM_Z]<ARM_ALIGN_MICRO_MIN_Z_CDEG));
    lift_first=(uint8_t)(move[ARM_Z] && pose[ARM_Z]>current_z);
    /* Use the vision-requested retraction to shorten the arm before a
     * wider turn when the requested reach is still in the direct yaw zone.
     */
    retract_first=(uint8_t)(move[ARM_REACH] && move[ARM_YAW] && yaw_mode==ALIGN_YAW_MATERIAL &&
        pose[ARM_REACH]<arm_motor_status[ARM_REACH].position_cdeg &&
        pose[ARM_REACH]>=ARM_ALIGN_MICRO_MIN_REACH_CDEG);
    if((clear_low_reach || lift_for_yaw) && !pose_ok(ARM_Z,ARM_CLEAR_Z_CDEG)) return 0U;
    /* Concurrent yaw is limited to the material envelope at both ends. */
    parallel_material=material_work() && move[ARM_YAW] && !lift_for_yaw &&
        current_z>=ARM_ALIGN_MICRO_MIN_Z_CDEG && pose[ARM_Z]>=ARM_ALIGN_MICRO_MIN_Z_CDEG &&
        pose[ARM_REACH]>=ARM_ALIGN_MICRO_MIN_REACH_CDEG &&
        distance_cdeg(arm_motor_status[ARM_YAW].position_cdeg,0)<=ARM_MATERIAL_ALIGN_YAW_LIMIT_CDEG &&
        distance_cdeg(pose[ARM_YAW],0)<=ARM_MATERIAL_ALIGN_YAW_LIMIT_CDEG;
    /* Keep both ends within the visual clearance band. For a wide turn,
     * preserve the requested retraction before yaw if the Z move is a lift. */
    parallel_linear=move[ARM_Z] && move[ARM_REACH] &&
        current_z>=ARM_ALIGN_MICRO_MIN_Z_CDEG && pose[ARM_Z]>=ARM_ALIGN_MICRO_MIN_Z_CDEG &&
        (!retract_first || lift_first);
    /* Overlap reach and downward Z above horizontal clearance, then finish vertically. */
    parallel_descent=(uint8_t)(move[ARM_Z] && move[ARM_REACH] && !lift_first &&
        !clear_low_reach && !lift_for_yaw && !retract_first &&
        current_z>=ARM_ALIGN_MICRO_MIN_Z_CDEG && pose[ARM_Z]<ARM_ALIGN_MICRO_MIN_Z_CDEG);
    start_plan(ARM_WORK_ALIGNED);plan_align_yaw=yaw_mode;
    if(parallel_material) {
        plan_pose_axes(mask,pose);
    } else if(parallel_linear) {
        if(retract_first) plan_linear_axes(pose[ARM_Z],pose[ARM_REACH]);
        if(move[ARM_YAW]) plan_axis(ARM_YAW,pose[ARM_YAW]);
        if(!retract_first) plan_linear_axes(pose[ARM_Z],pose[ARM_REACH]);
    } else if(parallel_descent) {
        if(move[ARM_YAW]) plan_axis(ARM_YAW,pose[ARM_YAW]);
        plan_linear_axes(ARM_ALIGN_MICRO_MIN_Z_CDEG,pose[ARM_REACH]);
        plan_axis(ARM_Z,pose[ARM_Z]);
    } else {
        if(clear_low_reach || lift_for_yaw) plan_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
        else if(lift_first) plan_axis(ARM_Z,pose[ARM_Z]);
        if(retract_first) plan_axis(ARM_REACH,pose[ARM_REACH]);
        if(move[ARM_YAW]) plan_axis(ARM_YAW,pose[ARM_YAW]);
        if(move[ARM_REACH] && !retract_first) plan_axis(ARM_REACH,pose[ARM_REACH]);
        if(clear_low_reach || lift_for_yaw || (move[ARM_Z] && !lift_first)) plan_axis(ARM_Z,pose[ARM_Z]);
    }
    for(i=0U;i<ARM_AXIS_COUNT;i++) arm_work_status.target_cdeg[i]=pose[i];
    if(!move[ARM_Z] && !clear_low_reach && !lift_for_yaw) arm_work_status.target_cdeg[ARM_Z]=current_z;
    return 1U;
}
static uint8_t finish_station_plan(void)
{
    uint8_t yaw_mode=ALIGN_YAW_CLEARANCE;
    const uint8_t turn=(uint8_t)!ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG);
    if(!pose_ok(ARM_Z,ARM_CLEAR_Z_CDEG) || ARM_CLEAR_Z_CDEG<ARM_YAW_MIN_Z_CDEG ||
       !pose_ok(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) ||
       (ARM_RETURN_TO_PHOTO_ORIGIN && !pose_ok(ARM_REACH,0L))) return 0U;
    if(turn && (!clearance_ok() || !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG))) {
        yaw_mode=material_work() ? ALIGN_YAW_MATERIAL : ALIGN_YAW_MICRO;
        if(!direct_align_yaw_ok(ARM_TRANSPORT_YAW_CDEG,yaw_mode,1U)) return 0U;
    }

    start_plan(ARM_WORK_READY_LEAVE);
    plan_align_yaw=yaw_mode;
    plan_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
    if(turn) plan_axis(ARM_YAW,ARM_TRANSPORT_YAW_CDEG);
    if(ARM_RETURN_TO_PHOTO_ORIGIN && !ArmCAN_PositionWithinTolerance(ARM_REACH,0L)) plan_axis(ARM_REACH,0L);
    arm_work_status.target_cdeg[ARM_Z]=ARM_CLEAR_Z_CDEG;
    arm_work_status.target_cdeg[ARM_YAW]=ARM_TRANSPORT_YAW_CDEG;
    arm_work_status.target_cdeg[ARM_REACH]=ARM_RETURN_TO_PHOTO_ORIGIN ? 0L : arm_motor_status[ARM_REACH].position_cdeg;
    return 1U;
}

#if ARM_TRAY_ENABLED
static uint8_t transport_plan(uint32_t after)
{
    int32_t pose[3]={ARM_CLEAR_Z_CDEG,ARM_TRANSPORT_YAW_CDEG,ARM_CLEAR_REACH_CDEG};
    return pose_plan(pose,after);
}
static uint8_t tray_slot_at_tail(void)
{
    return (uint8_t)((tray_head+tray_count)%TRAY_CAPACITY);
}
static int32_t tray_load_reach_target(void)
{
    if(processing_work()) return ARM_PROCESSING_TRAY_LOAD_REACH_CDEG;
    return material_work() ? ARM_MATERIAL_TRAY_LOAD_REACH_CDEG : ARM_TRAY_REACH_CDEG;
}
static uint8_t tray_load_reach_ok(void)
{
    const int32_t target=tray_load_reach_target();
    return material_work() ?
        ArmCAN_PositionWithinCustomTolerance(ARM_REACH,target,ARM_MATERIAL_TRAY_LOAD_TOLERANCE_CDEG) :
        ArmCAN_PositionWithinTolerance(ARM_REACH,target);
}
static uint8_t tray_pose_ok(int32_t z,int32_t yaw,int32_t reach)
{
    return clearance_ok() && pose_ok(ARM_Z,z) && axis_target_ok(ARM_YAW,yaw) &&
        pose_ok(ARM_REACH,reach) && pose_ok(ARM_YAW,ARM_TRANSPORT_YAW_CDEG);
}
static void tray_begin(const TrayAction_t *actions, ArmWorkState_t next_state)
{
    tray_actions=actions;
    tray_step=tray_waiting=0U;
    state(next_state);
}
static void tray_wait(void)
{
    tray_wait_at=HAL_GetTick();
    tray_waiting=1U;
}
static uint8_t tray_index_matches(uint8_t index,uint8_t picking)
{
    return tray_index==index && tray_index_pick==picking;
}
static uint8_t tray_set_index(uint8_t index,uint8_t picking)
{
    const uint16_t compare[TRAY_CAPACITY]={ARM_TRAY_FIRST_COMPARE,ARM_TRAY_SECOND_COMPARE,ARM_TRAY_THIRD_COMPARE};
    int32_t pulse=compare[index];
   if(picking) {
    pulse += (int32_t)ARM_TRAY_PICK_COMPARE_OFFSET;
    if(index == 0U) pulse += ARM_TRAY_FIRST_PICK_EXTRA_COMPARE;
    else if(index == 1U) pulse += ARM_TRAY_SECOND_PICK_EXTRA_COMPARE;
     }
    __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_2,(uint32_t)pulse);
    if(!tray_pwm_started && HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2)!=HAL_OK) {
        fail(ARM_WORK_TRAY_PWM,255U);return 0U;
    }
    tray_pwm_started=1U;
    tray_index=index;
    tray_index_pick=picking;
    tray_index_at=HAL_GetTick();
    return 1U;
}
static uint8_t can_depart_while_parking(void)
{
    return CHASSIS_ROUTE_MODE &&
        (Route_CanReturnWhileParking() ||
         (route_status.state==ROUTE_WAIT_WORK &&
          route_status.point_index+1U<route_status.point_count)) &&
        clearance_ok() &&
        pose_ok(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) &&
        pose_ok(ARM_REACH,0L);
}
static uint8_t tray_park(void)
{
    if(tray_actions==tray_unload_actions && tray_count>0U) {
        /* More items remain in the tray: clear the placed block vertically and
         * keep reach inside the yaw corridor without returning to [0,0,0]. */
        const uint8_t retract=(uint8_t)(arm_motor_status[ARM_REACH].position_cdeg>ARM_CLEAR_REACH_CDEG &&
            !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG));
        if(!clearance_ok()) return 0U;
        start_plan(ARM_WORK_TRAY_UNLOADING);
        if(retract && parallel_retract_ok()) {
            plan_linear_axes(ARM_CLEAR_Z_CDEG,ARM_CLEAR_REACH_CDEG);
        } else {
            if(!ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG))
                plan_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
            if(retract) plan_axis(ARM_REACH,ARM_CLEAR_REACH_CDEG);
        }
        arm_work_status.target_cdeg[ARM_Z]=ARM_CLEAR_Z_CDEG;
        arm_work_status.target_cdeg[ARM_REACH]=retract ? ARM_CLEAR_REACH_CDEG :
            arm_motor_status[ARM_REACH].position_cdeg;
        return 1U;
    }
    if(storage_departure && tray_actions==tray_unload_actions) {
        /* Leave the stack vertically and retract before allowing chassis motion. */
        if(!clearance_ok()) return 0U;
        start_plan(ARM_WORK_TRAY_UNLOADING);
        plan_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
        plan_axis(ARM_REACH,ARM_CLEAR_REACH_CDEG);
        arm_work_status.target_cdeg[ARM_Z]=ARM_CLEAR_Z_CDEG;
        arm_work_status.target_cdeg[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
        return 1U;
    }
    if(tray_actions==tray_departure_actions) {
        const uint8_t need_yaw=(uint8_t)!ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG);
        const uint8_t need_reach=(uint8_t)(arm_motor_status[ARM_REACH].position_cdeg<ARM_CLEAR_REACH_CDEG &&
            !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG));
        start_plan(ARM_WORK_READY_LEAVE);
        plan_align_yaw=ALIGN_YAW_DEPARTURE;
        if(need_yaw && need_reach) {
            const int32_t pose[ARM_AXIS_COUNT]={ARM_CLEAR_Z_CDEG,ARM_TRANSPORT_YAW_CDEG,ARM_CLEAR_REACH_CDEG};
            plan_pose_axes(AXIS_BIT(ARM_YAW)|AXIS_BIT(ARM_REACH),pose);
            arm_work_status.target_cdeg[ARM_YAW]=ARM_TRANSPORT_YAW_CDEG;
            arm_work_status.target_cdeg[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
        } else {
            if(need_yaw) {
                plan_axis(ARM_YAW,ARM_TRANSPORT_YAW_CDEG);
                arm_work_status.target_cdeg[ARM_YAW]=ARM_TRANSPORT_YAW_CDEG;
            }
            if(need_reach) {
                plan_axis(ARM_REACH,ARM_CLEAR_REACH_CDEG);
                arm_work_status.target_cdeg[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
            }
        }
        return 1U;
    }
    if(!processing_work()) return transport_plan(arm_work_status.state);
    if(!clearance_ok() || !pose_ok(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) ||
       ARM_PROCESSING_PARK_Z_CDEG>arm_motor_config[ARM_Z].max_cdeg ||
       ARM_PROCESSING_PARK_Z_CDEG<ARM_CLEAR_Z_CDEG) return 0U;

    start_plan(ARM_WORK_TRAY_UNLOADING);
    plan_align_yaw=ALIGN_YAW_PROCESSING_PARK;
    plan_axis(ARM_Z,ARM_PROCESSING_PARK_Z_CDEG);
    plan_axis(ARM_REACH,ARM_CLEAR_REACH_CDEG);
    plan_axis(ARM_YAW,ARM_TRANSPORT_YAW_CDEG);
    arm_work_status.target_cdeg[ARM_Z]=ARM_PROCESSING_PARK_Z_CDEG;
    arm_work_status.target_cdeg[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
    arm_work_status.target_cdeg[ARM_YAW]=ARM_TRANSPORT_YAW_CDEG;
    return 1U;
}
static void tray_home(void)
{
    const int32_t park_z=processing_work() ? ARM_PROCESSING_PARK_Z_CDEG : ARM_CLEAR_Z_CDEG;
    if(tray_index_matches(0U,0U)) {tray_step++;return;}
    /* Return to the loading index after the last item, in the transport pose. */
    if(!ArmCAN_PositionWithinTolerance(ARM_Z,park_z) ||
       !ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) ||
       !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG)) {
        fail(ARM_WORK_POSE,255U);return;
    }
    if(tray_set_index(0U,0U)) tray_wait();
}
static void tray_move_axis(uint8_t axis,int32_t target)
{
    start_plan(arm_work_status.state);
    plan_axis(axis,target);
    arm_work_status.target_cdeg[axis]=target;
}
static uint8_t tray_pick_origin(void)
{
    const uint8_t move_z=(uint8_t)!ArmCAN_PositionWithinTolerance(ARM_Z,0L);
    const uint8_t move_reach=(uint8_t)!ArmCAN_PositionWithinTolerance(ARM_REACH,0L);
    const int32_t origin[ARM_AXIS_COUNT]={0L,0L,0L};

    if(!ArmCAN_PositionWithinTolerance(ARM_YAW,0L))
        return pose_plan(origin,ARM_WORK_TRAY_UNLOADING);
    if(!pose_ok(ARM_Z,0L) || !pose_ok(ARM_REACH,0L)) return 0U;

    start_plan(ARM_WORK_TRAY_UNLOADING);
    if(move_z && move_reach && arm_motor_status[ARM_Z].position_cdeg>=0L) {
        plan_linear_axes(0L,0L);
    } else {
        if(move_z) plan_axis(ARM_Z,0L);
        if(move_reach) plan_axis(ARM_REACH,0L);
    }
    arm_work_status.target_cdeg[ARM_Z]=0L;
    arm_work_status.target_cdeg[ARM_YAW]=0L;
    arm_work_status.target_cdeg[ARM_REACH]=0L;
    return 1U;
}
static uint8_t tray_transfer_height_ok(void)
{
    return arm_motor_status[ARM_Z].position_cdeg>=ARM_YAW_MIN_Z_CDEG &&
        (arm_motor_status[ARM_Z].position_cdeg>=ARM_TRAY_TRANSFER_MIN_Z_CDEG ||
         ArmCAN_PositionWithinTolerance(ARM_Z,ARM_TRAY_TRANSFER_MIN_Z_CDEG));
}
static uint8_t tray_transfer_clear_now(void)
{
    return clearance_ok() && tray_transfer_height_ok() &&
        (arm_motor_status[ARM_REACH].position_cdeg<=ARM_CLEAR_REACH_CDEG ||
         ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG));
}
static uint8_t tray_transfer_plan(const int32_t *pose)
{
    int32_t sweep[ARM_AXIS_COUNT]={ARM_CLEAR_Z_CDEG,pose[ARM_YAW],pose[ARM_REACH]};
    uint8_t axis;
    if(!clearance_ok() || ARM_TRAY_TRANSFER_MIN_Z_CDEG>ARM_CLEAR_Z_CDEG) return 0U;
    for(axis=0U;axis<ARM_AXIS_COUNT;axis++) if(!axis_target_ok(axis,pose[axis])) return 0U;
    /* During yaw, keep the claw within the retracted corridor. */
    if(sweep[ARM_REACH]>ARM_CLEAR_REACH_CDEG) sweep[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
    start_plan(arm_work_status.state);
    plan_align_yaw=ALIGN_YAW_TRAY_TRANSFER;
    plan_pose_axes(AXIS_BIT(ARM_Z)|AXIS_BIT(ARM_YAW)|AXIS_BIT(ARM_REACH),sweep);
    /* Finish horizontal positioning at clearance, then descend in one move. */
    if(pose[ARM_REACH]!=sweep[ARM_REACH]) plan_axis(ARM_REACH,pose[ARM_REACH]);
    if(pose[ARM_Z]!=sweep[ARM_Z]) plan_axis(ARM_Z,pose[ARM_Z]);
    for(axis=0U;axis<ARM_AXIS_COUNT;axis++) arm_work_status.target_cdeg[axis]=pose[axis];
    return 1U;
}
static void tray_prepare_turn(void)
{
    tray_turn_started=0U;
    tray_turn_tx_before=arm_can_diag[ARM_YAW].tx_completed;
}
static uint8_t tray_start_turn_servos(void)
{
    const uint8_t picking=(uint8_t)(tray_actions==tray_unload_actions);
    const uint8_t index=picking ? tray_head : tray_slot_at_tail();
    const uint8_t safe=picking ? ArmCAN_PositionWithinTolerance(ARM_Z,0L) :
        (processing_work() ? tray_transfer_clear_now() :
         (ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) && yaw_clear_now()));
    if(!safe) {
        fail(ARM_WORK_POSE,ARM_YAW);return 0U;
    }
    if(!tray_index_matches(index,picking) && !tray_set_index(index,picking)) return 0U;
    if(picking) claw_open_to(ARM_TRAY_CLAW_OPEN_COMPARE);
    tray_turn_started=1U;
    return 1U;
}
static uint8_t tray_preindex_next(void)
{
    const uint8_t next=(uint8_t)((tray_head+1U)%TRAY_CAPACITY);
    if(tray_count<=1U || tray_index_matches(next,1U)) return 1U;
    /* Index only after the raised, loaded claw has left the tray's yaw sector. */
    if(!ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) ||
       arm_motor_status[ARM_YAW].position_cdeg>ARM_YAW_MAX_CDEG) return 1U;
    return tray_set_index(next,1U);
}
static uint8_t tray_pick_turn_ok(void)
{
    const int32_t yaw=arm_motor_status[ARM_YAW].position_cdeg;
    if(arm_work_status.state!=ARM_WORK_TRAY_UNLOADING ||
       !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG)) return 0U;
    if(ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
       ArmCAN_PositionWithinTolerance(ARM_REACH,0L)) return 1U;
    return clearance_ok() &&
        (yaw>=ARM_YAW_MIN_CDEG || ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_YAW_MIN_CDEG)) &&
        (yaw<=ARM_YAW_MAX_CDEG || ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_YAW_MAX_CDEG)) &&
        (arm_motor_status[ARM_REACH].position_cdeg<=ARM_CLEAR_REACH_CDEG ||
         ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG));
}
static uint8_t tray_return_yaw_ok(void)
{
    return arm_work_status.state==ARM_WORK_TRAY_LOADING && clearance_ok() &&
        pose_ok(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) &&
        ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) &&
        ArmCAN_PositionWithinTolerance(ARM_YAW,tray_load_yaw_target()) && tray_load_reach_ok();
}
static void tray_task(void)
{
    TrayAction_t action=tray_actions[tray_step];
    uint8_t loading=(uint8_t)(arm_work_status.state==ARM_WORK_TRAY_LOADING);
    const uint8_t returning=(uint8_t)(tray_actions==tray_departure_actions);
    uint32_t wait_ms;
    if(tray_waiting) {
        wait_ms=ARM_TRAY_SETTLE_MS;
        if(action==TRAY_GRIP) wait_ms=ARM_CLAW_CLOSE_MS;
        else if(action==TRAY_RELEASE) wait_ms=loading ? ARM_CLAW_RELEASE_MS : ARM_TRAY_UNLOAD_RELEASE_MS;
        if((uint32_t)(HAL_GetTick()-tray_wait_at)<wait_ms) return;
        if(action==TRAY_RELEASE) {
            /* Count completed station transfers, excluding standalone trials. */
            if(managed && route_status.state==ROUTE_WAIT_WORK &&
               arm_work_status.route_id==route_status.route_id) {
                if(loading) route_status.picks++;
                else route_status.places++;
            }
            if(loading) {
                tray_count++;
                if(processing_work()) reloaded_count++;
            } else {
                tray_count--;
                tray_head=tray_count ? (uint8_t)((tray_head+1U)%TRAY_CAPACITY) : 0U;
                destination_mask|=(uint8_t)(1U<<(destination_slot-1U));
                placed_slots[placed_count++]=destination_slot;
            }
        }
        tray_waiting=0U;tray_step++;return;
    }
    switch(action) {
    case TRAY_LOAD_TURN:
        tray_prepare_turn();
        tray_move_axis(ARM_YAW,tray_load_yaw_target());
        break;
    case TRAY_LOAD_REACH:
        if(!tray_turn_started || !tray_index_matches(tray_slot_at_tail(),0U)) {
            fail(ARM_WORK_TRAY_PWM,255U);return;
        }
        if((uint32_t)(HAL_GetTick()-tray_index_at)<ARM_TRAY_SETTLE_MS) return;
        tray_move_axis(ARM_REACH,tray_load_reach_target());
        break;
    case TRAY_LOAD_SWEEP: {
        const int32_t pose[ARM_AXIS_COUNT]={ARM_CLEAR_Z_CDEG,tray_load_yaw_target(),tray_load_reach_target()};
        tray_prepare_turn();
        if(!tray_transfer_plan(pose)) {fail(ARM_WORK_POSE,255U);return;}
        state(ARM_WORK_TRAY_LOADING);
        break;
    }
    case TRAY_LOAD_LOWER:
        if(processing_work()) {
            if(!tray_turn_started || !tray_index_matches(tray_slot_at_tail(),0U)) {
                fail(ARM_WORK_TRAY_PWM,255U);return;
            }
            if((uint32_t)(HAL_GetTick()-tray_index_at)<ARM_TRAY_SETTLE_MS) return;
        }
        if(!tray_load_reach_ok()) {fail(ARM_WORK_POSE,ARM_REACH);return;}
        tray_move_axis(ARM_Z,ARM_TRAY_PLACE_Z_CDEG);
        break;
    case TRAY_LOAD_LIFT:
        tray_move_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
        break;
    case TRAY_LOAD_RETURN: {
        const uint8_t return_to_origin=ARM_RETURN_TO_PHOTO_ORIGIN && tray_count==TRAY_CAPACITY;
        const int32_t pose[ARM_AXIS_COUNT]={ARM_CLEAR_Z_CDEG,ARM_TRANSPORT_YAW_CDEG,
            return_to_origin ? 0L : ARM_CLEAR_REACH_CDEG};
        if(return_to_origin && can_depart_while_parking()) {
            /* Keep the arm safely retracted over the tray; return to [0,0,0] while driving. */
            storage_departure=1U;
            break;
        }
        start_plan(ARM_WORK_TRAY_LOADING);
        if(return_to_origin) {
            /* Finish the tray sweep at the current retraction before extending to the origin. */
            plan_axis(ARM_YAW,pose[ARM_YAW]);
            plan_axis(ARM_REACH,pose[ARM_REACH]);
        } else plan_pose_axes(AXIS_BIT(ARM_YAW)|AXIS_BIT(ARM_REACH),pose);
        plan_align_yaw=ALIGN_YAW_TRAY_RETURN;
        arm_work_status.target_cdeg[ARM_YAW]=pose[ARM_YAW];
        arm_work_status.target_cdeg[ARM_REACH]=pose[ARM_REACH];
        break;
    }
    case TRAY_PARK:
        if(!tray_park()) {fail(ARM_WORK_POSE,255U);return;}
        break;
    case TRAY_PICK_ORIGIN:
        if(returning) {
            if(!tray_pick_origin()) {fail(ARM_WORK_POSE,255U);return;}
        } else if(tray_count && !tray_pick_turn_ok() && !tray_pick_origin()) {
            fail(ARM_WORK_POSE,255U);return;
        }
        break;
    case TRAY_PICK_TURN: {
        /* Keep reach at or behind the 60 mm yaw clearance corridor during the
         * yaw sweep; finish the final retraction to -115 mm once aligned over the tray. */
        const uint8_t need_clear=(uint8_t)(arm_motor_status[ARM_REACH].position_cdeg>ARM_CLEAR_REACH_CDEG &&
            !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG));
        const int32_t sweep[ARM_AXIS_COUNT]={0L,tray_pick_yaw_target(),ARM_CLEAR_REACH_CDEG};
        tray_prepare_turn();
        start_plan(ARM_WORK_TRAY_UNLOADING);
        if(need_clear) plan_pose_axes(AXIS_BIT(ARM_YAW)|AXIS_BIT(ARM_REACH),sweep);
        else plan_axis(ARM_YAW,sweep[ARM_YAW]);
        plan_axis(ARM_REACH,ARM_TRAY_REACH_CDEG);
        plan_align_yaw=ALIGN_YAW_TRAY_PICK;
        arm_work_status.target_cdeg[ARM_Z]=0L;
        arm_work_status.target_cdeg[ARM_YAW]=sweep[ARM_YAW];
        arm_work_status.target_cdeg[ARM_REACH]=ARM_TRAY_REACH_CDEG;
        break;
    }
    case TRAY_PICK_LOWER:
        if(!ArmCAN_PositionWithinTolerance(ARM_YAW,tray_pick_yaw_target())) {
            fail(ARM_WORK_POSE,ARM_YAW);return;
        }
        if(!ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_TRAY_REACH_CDEG)) {
            fail(ARM_WORK_POSE,ARM_REACH);return;
        }
        if(!tray_turn_started || !tray_index_matches(tray_head,1U)) {
            fail(ARM_WORK_TRAY_PWM,255U);return;
        }
        if((uint32_t)(HAL_GetTick()-tray_index_at)<ARM_TRAY_SETTLE_MS) return;
        tray_move_axis(ARM_Z,ARM_TRAY_PICK_Z_CDEG);
        break;
    case TRAY_MOVE_TO_SLOT:
        if(!tray_transfer_plan(destination_pose)) {fail(ARM_WORK_POSE,255U);return;}
        break;
    case TRAY_ADVANCE:
        if(!tray_count && (!storage_departure || returning)) {tray_home();return;}
        break;
    case TRAY_GRIP:
        claw_close();tray_wait();return;
    case TRAY_RELEASE:
        if(loading) claw_open_to(ARM_TRAY_CLAW_RELEASE_COMPARE);
        else claw_open();
        tray_wait();return;
    case TRAY_COMPLETE:
        tray_actions=0;
        if(returning) {
            storage_departure=0U;
            state(ARM_WORK_READY_LEAVE);
        } else state(loading ? ARM_WORK_PICKED : ARM_WORK_PLACED);
        return;
    }
    tray_step++;
}
#endif

static void lift_after_grip(void)
{
    start_plan(ARM_WORK_PICKED);
#if ARM_TRAY_ENABLED
    if(processing_work()) {
        tray_begin(tray_processing_load_actions,ARM_WORK_LIFTING);
        return;
    }
    plan_linear_axes(ARM_CLEAR_Z_CDEG,ARM_CLEAR_REACH_CDEG);
    arm_work_status.target_cdeg[ARM_Z]=ARM_CLEAR_Z_CDEG;
    arm_work_status.target_cdeg[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
#else
    plan_axis(ARM_Z,aligned_z);
    arm_work_status.target_cdeg[ARM_Z]=aligned_z;
#endif
    state(ARM_WORK_LIFTING);
}

static void finish_plan(void)
{
    plan_count=0U;arm_work_status.active_axis=255U;
    if(plan_done_state==ARM_WORK_WAIT_GRIP && grip_abort_pending) {
        lift_after_grip_abort();
        return;
    }
#if ARM_TRAY_ENABLED
    if(tray_actions) return;
    if(plan_done_state==ARM_WORK_PICKED) {
        tray_begin(tray_load_actions,ARM_WORK_TRAY_LOADING);return;
    }
#endif
    if(plan_done_state==ARM_WORK_ALIGNED)arm_work_status.aligned_command_id=arm_work_status.command_id;
    if(plan_done_state==ARM_WORK_WAIT_GRIP) {
#if !ARM_TRAY_ENABLED
        if(material_work())
#endif
        {
            claw_close();
            claw_closed_at=HAL_GetTick();
        }
#if ARM_TRAY_ENABLED
        if(arm_work_status.opcode==CMD_ALIGN_PICK && saved[13]==1U) {
            lift_after_grip();
            return;
        }
#endif
    }
    state(plan_done_state);
}

/* Strong application hooks. Route and arm functions all run in RobotTask. */
uint8_t Route_AuxIsBusy(void)
{ return managed || plan_count || arm_work_status.state==ARM_WORK_ZEROING || ArmCAN_Busy(); }
RouteResult_t Route_CheckStart(void)
{
    if(Route_AuxIsBusy()) return ROUTE_BUSY;
#if ARM_TRAY_ENABLED
    if(tray_uncertain) return ROUTE_BAD_STATE;
#endif
    if(!origins() || arm_work_status.state!=ARM_WORK_READY) return ROUTE_BAD_STATE;
    return ROUTE_OK;
}
RouteResult_t Route_CheckFineTune(void)
{
    if(ArmCAN_Busy() || plan_count) return ROUTE_BUSY;
#if ARM_TRAY_ENABLED
    if(tray_actions || claw_holding) return ROUTE_BUSY;
#endif
    switch(arm_work_status.state) {
    case ARM_WORK_READY: case ARM_WORK_WAIT_VISION: case ARM_WORK_ALIGNED:
    case ARM_WORK_PICKED: case ARM_WORK_PLACED: case ARM_WORK_READY_LEAVE:
        break;
    default: return ROUTE_BAD_STATE;
    }
    return origins() && ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) ?
        ROUTE_OK : ROUTE_BAD_STATE;
}
#if CHASSIS_TRIM_ENABLED
RouteResult_t Route_CheckTrimPose(void)
{
    RouteResult_t safe=Route_CheckFineTune();
    if(safe!=ROUTE_OK) return safe;
#if CHASSIS_ARM_COMBINED_TEST_MODE && ARM_TRAY_ENABLED
    if(tray_uncertain || tray_count) return ROUTE_BAD_STATE;
#endif
    if(!ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) ||
       !ArmCAN_PositionWithinTolerance(ARM_REACH,0L)) return ROUTE_BAD_STATE;
    return ROUTE_OK;
}
RouteResult_t Route_PrepareTrimPose(void)
{
    /* The first physical key confirms the manually positioned photo origin.
     * Later keys cannot redefine it if the arm has moved. */
    if(arm_work_status.state==ARM_WORK_NEED_ORIGIN ||
       (CHASSIS_ARM_COMBINED_TEST_MODE && arm_work_status.state==ARM_WORK_STOPPED))
        return Route_PrepareStartPose();
#if CHASSIS_ARM_COMBINED_TEST_MODE
    if(managed && arm_work_status.state!=ARM_WORK_READY_LEAVE) return ROUTE_BUSY;
    if(arm_work_status.state==ARM_WORK_READY_LEAVE && Route_CheckTrimPose()==ROUTE_OK) {
        managed=0U;
        state(ARM_WORK_READY);
    }
#endif
    return Route_CheckTrimPose();
}
#endif

uint8_t Route_WorkMayComplete(uint32_t id,uint16_t index,uint8_t success)
{
    if(!success || !work_known(route_status.work_id)) return 1U;
    if(!managed || id!=arm_work_status.route_id || index!=arm_work_status.point_index ||
       arm_work_status.state!=ARM_WORK_READY_LEAVE || !origins()) return 0U;
#if ARM_TRAY_ENABLED
    if(tray_actions==tray_departure_actions) return 1U;
#endif
    return !ArmCAN_Busy() &&
        ArmCAN_PositionWithinTolerance(ARM_Z,0L) &&
        ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
        ArmCAN_PositionWithinTolerance(ARM_REACH,0L);
}
static void begin_work(uint32_t id,uint16_t index,uint16_t work)
{
    uint8_t axis;
    if(!work_known(work)) return; /* QR and home keep the existing Pi work gate */
    managed=1U; highest_command=0U; have_saved=0U;
    grip_abort_pending=0U;
#if ARM_TRAY_ENABLED
    storage_departure=0U;
    destination_slot=destination_mask=placed_count=reloaded_count=0U;
#endif
    arm_work_status.route_id=id;arm_work_status.point_index=index;arm_work_status.work_id=work;
    arm_work_status.command_id=arm_work_status.aligned_command_id=0U;
    arm_work_status.opcode=0U;arm_work_status.fault=ARM_WORK_NO_FAULT;
    if (!origins()) {
        fail(ARM_WORK_POSE, 255U);
        return;
    }

    /* Hold the current pose until vision sends a target. */
    arm_work_status.active_axis = 255U;
    for (axis = 0U; axis < ARM_AXIS_COUNT; axis++) {
        arm_work_status.target_cdeg[axis] = arm_motor_status[axis].position_cdeg;
    }
    state(ARM_WORK_WAIT_VISION);
}
void Route_OnWork(uint32_t id,uint16_t index,uint16_t work)
{
    if(CHASSIS_ROUTE_MODE) begin_work(id,index,work);
}
static uint8_t context_valid(uint32_t id,uint16_t index,uint16_t work)
{
    if(!managed || id!=arm_work_status.route_id || index!=arm_work_status.point_index ||
       work!=arm_work_status.work_id) return 0U;
#if ARM_STANDALONE_ENABLED
    return !Route_IsActive() && !Chassis_IsBusy();
#else
    return route_status.state==ROUTE_WAIT_WORK && id==route_status.route_id &&
        index==route_status.point_index && work==route_status.work_id;
#endif
}
void Route_OnStop(void)
{
    if(!Route_AuxIsBusy() || arm_work_status.state==ARM_WORK_FAULT) return;
    managed=0U;plan_count=plan_index=moving=0U;
    grip_abort_pending=0U;
    ArmCAN_StopAll();
    cancel_claw();
    arm_work_status.fault=ARM_WORK_CANCELLED;
    state(ARM_WORK_STOPPED);
}

static uint8_t same_command(const uint8_t *p)
{uint8_t i;for(i=0;i<ARM_COMMAND_BYTES;i++)if(saved[i]!=p[i])return 0U;return 1U;}
static void remember(const uint8_t *p)
{
    uint8_t i;
    for(i=0;i<ARM_COMMAND_BYTES;i++)saved[i]=p[i];
    have_saved=1U;highest_command=u32(p+8);
    arm_work_status.command_id=highest_command;arm_work_status.opcode=p[12];
}
static RouteResult_t zero(void)
{
    if(Route_IsActive() || Chassis_IsBusy() || Route_AuxIsBusy()) return ROUTE_BUSY;
    managed=0U;origin_index=0U;
    arm_work_status.route_id=0U;arm_work_status.point_index=arm_work_status.work_id=0U;
    arm_work_status.aligned_command_id=0U;arm_work_status.fault=0U;
    arm_work_status.active_axis=ARM_Z;
    if(!ArmCAN_RecordOrigin(ARM_Z)) return ROUTE_BUSY;
    state(ARM_WORK_ZEROING); return ROUTE_OK;
}
RouteResult_t Route_PrepareStartPose(void)
{
    uint8_t i;
    RouteResult_t result=zero();
    if(result!=ROUTE_OK) return result;
    /* A physical key confirms a NEW manual pose, even after debug tests.
     * Never reuse a stale homed bit or a previous Pi ZERO command ID. */
    for(i=0U;i<ARM_AXIS_COUNT;i++) arm_motor_status[i].homed=0U;
    have_saved=0U;highest_command=0U;
    arm_work_status.command_id=0U;arm_work_status.opcode=CMD_ZERO;
    return ROUTE_OK;
}
RouteResult_t Route_OnAuxCommand(uint8_t type,const uint8_t *p,uint16_t length)
{
    uint32_t id,command,reference; uint16_t index,work;
    uint8_t opcode,i; int32_t pose[3]; int64_t lower;
#if ARM_TRAY_ENABLED
    uint8_t overlap=0U,slot=0U;
#endif
    if(type==TYPE_ARM_STATUS) {
        if(length) return ROUTE_BAD_LENGTH;
        report();return ROUTE_OK;
    }
    if(type!=TYPE_ARM_COMMAND) return ROUTE_BAD_TYPE;
    if(length!=ARM_COMMAND_BYTES) return ROUTE_BAD_LENGTH;
    if(route_status.phase==ROUTE_PHASE_FINE_TUNE) return ROUTE_BUSY;
#if CHASSIS_TRIM_ENABLED
    if(ChassisTrim_IsActive()) return ROUTE_BUSY;
#endif
    id=u32(p);index=u16(p+4);work=u16(p+6);command=u32(p+8);opcode=p[12];reference=u32(p+28);
    if(!command || u16(p+14)) return ROUTE_BAD_VALUE;
    for(i=0;i<3U;i++)pose[i]=(int32_t)u32(p+16+4U*i);
    if(opcode<CMD_ZERO || opcode>CMD_ALIGN_PICK) return ROUTE_BAD_VALUE;
    if(opcode==CMD_TRAY_PLACE || opcode==CMD_TRAY_RELOAD_PICK) {
#if ARM_TRAY_ENABLED
        overlap=(uint8_t)((p[13] & TRAY_OVERLAP_FLAG)!=0U);
        slot=(uint8_t)(p[13] & ~TRAY_OVERLAP_FLAG);
        if(slot<1U || slot>TRAY_CAPACITY) return ROUTE_BAD_VALUE;
        if(opcode==CMD_TRAY_RELOAD_PICK && (pose[ARM_YAW] || (!overlap && pose[ARM_REACH]))) return ROUTE_BAD_VALUE;
#else
        if(p[13]<1U || p[13]>3U) return ROUTE_BAD_VALUE;
        if(opcode==CMD_TRAY_RELOAD_PICK && (pose[ARM_YAW] || pose[ARM_REACH])) return ROUTE_BAD_VALUE;
#endif
    } else if(opcode==CMD_ALIGN_PICK) {
        if(p[13]>1U) return ROUTE_BAD_VALUE;
    } else if(p[13] || (opcode!=CMD_ALIGN && (pose[0] || pose[1] || pose[2]))) return ROUTE_BAD_VALUE;
    if(opcode!=CMD_PICK && opcode!=CMD_GRIP_DONE &&
       opcode!=CMD_TRAY_RELOAD_PICK && opcode!=CMD_GRIP_ABORT && reference) return ROUTE_BAD_VALUE;
    if(opcode==CMD_TEST_BEGIN) {
        /* New opcode is deliberately unavailable in the complete-vehicle build.
         * route_id is a monotonic nonzero test session, index=0, command=1. */
#if !ARM_STANDALONE_ENABLED
        return ROUTE_BAD_STATE;
#else
        if(!id || index || command!=1U || !work_known(work)) return ROUTE_BAD_VALUE;
        if(id<=last_test_session) {
            if(id==last_test_session && context_valid(id,index,work)) {report();return ROUTE_OK;}
            return ROUTE_CONFLICT;
        }
        if(Route_IsActive() || Chassis_IsBusy() || ArmCAN_Busy() || plan_count)
            return ROUTE_BUSY;
#if ARM_TRAY_ENABLED
        if(tray_uncertain) return ROUTE_BAD_STATE;
#endif
        if(!origins() || (arm_work_status.state!=ARM_WORK_READY &&
           arm_work_status.state!=ARM_WORK_READY_LEAVE)) return ROUTE_BAD_STATE;
#if CHASSIS_ARM_COMBINED_TEST_MODE
        if(work!=ROUTE_WORK_MATERIAL_1 && work!=ROUTE_WORK_MATERIAL_2) return ROUTE_BAD_VALUE;
#if ARM_TRAY_ENABLED
        if(tray_count) return ROUTE_BAD_STATE;
#endif
        if(Route_CheckTrimPose()!=ROUTE_OK || !ChassisTrim_ClaimArm()) return ROUTE_BAD_STATE;
#elif ARM_TRAY_ENABLED
        /* Standalone ring tests start with three blocks manually loaded. */
        if(!tray_count && (work==ROUTE_WORK_PROCESSING_1 || work==ROUTE_WORK_STORAGE_1))
            tray_count=TRAY_CAPACITY;
#endif
        last_test_session=id;
        begin_work(id,index,work);
        remember(p);report();return ROUTE_OK;
#endif
    }
    /* Validate identity before matching duplicate commands. A command from an
     * earlier station must never operate on the new station's object. */
    if(opcode==CMD_ZERO) {
        if(id || index || work) return ROUTE_BAD_ID;
        if(have_saved && saved[12]==CMD_ZERO && u32(saved+8)==command) {
            if(!same_command(p))return ROUTE_CONFLICT;
            report();return ROUTE_OK;
        }
    } else {
        if(!context_valid(id,index,work))
            return ROUTE_BAD_STATE;
        if(have_saved && command==highest_command) {
            if(!same_command(p))return ROUTE_CONFLICT;
            report();return ROUTE_OK;
        }
        if(command<=highest_command) return ROUTE_CONFLICT;
    }
    if(opcode==CMD_ZERO) {
        RouteResult_t result=zero();
        if(result!=ROUTE_OK)return result;
        remember(p);report();return ROUTE_OK;
    }
    if(!origins()) return ROUTE_BAD_STATE;
    if(opcode==CMD_TRAY_PLACE) {
#if ARM_TRAY_ENABLED
        const int32_t z_min=arm_motor_config[ARM_Z].min_cdeg;
        const int32_t place_z_min=z_min>ARM_WORK_PLACE_MIN_Z_CDEG ? z_min : ARM_WORK_PLACE_MIN_Z_CDEG;
        const int32_t reach_max=arm_motor_config[ARM_REACH].max_cdeg;
        if(material_work() || !tray_count || tray_uncertain ||
           (arm_work_status.state!=ARM_WORK_WAIT_VISION && arm_work_status.state!=ARM_WORK_PLACED)) return ROUTE_BAD_STATE;
        if(destination_mask & (1U<<(slot-1U))) return ROUTE_CONFLICT;
        if(overlap && (!CHASSIS_ROUTE_MODE || work!=ROUTE_WORK_STORAGE_2 || tray_count!=1U ||
           placed_count!=TRAY_CAPACITY-1U || !Route_CanReturnWhileParking() || !clearance_ok() ||
           !pose_ok(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) || !pose_ok(ARM_REACH,0L))) return ROUTE_BAD_STATE;
        if(!tray_pose_ok(ARM_TRAY_PICK_Z_CDEG,tray_pick_yaw_target(),ARM_TRAY_REACH_CDEG)) return ROUTE_BAD_VALUE;
        if(pose[ARM_Z]<place_z_min) pose[ARM_Z]=place_z_min;
        if(processing_work() && pose[ARM_REACH]>reach_max &&
           (int64_t)pose[ARM_REACH]-reach_max<=ARM_PROCESSING_PLACE_REACH_CLAMP_CDEG)
            pose[ARM_REACH]=reach_max;
        for(i=0U;i<3U;i++) if(!pose_ok(i,pose[i])) return ROUTE_BAD_VALUE;
        for(i=0U;i<3U;i++) destination_pose[i]=pose[i];
        destination_slot=slot;
        storage_departure=(uint8_t)(overlap ||
            (!processing_work() && tray_count==1U && placed_count==TRAY_CAPACITY-1U &&
             can_depart_while_parking()));
        remember(p);tray_begin(tray_unload_actions,ARM_WORK_TRAY_UNLOADING);
        return ROUTE_OK;
#else
        return ROUTE_BAD_STATE;
#endif
    }
#if ARM_TRAY_ENABLED
    if(opcode!=CMD_FINISH && !tray_loading_work()) return ROUTE_BAD_STATE;
#else
    if(opcode==CMD_TRAY_RELOAD_PICK) return ROUTE_BAD_STATE;
#endif
    if(opcode==CMD_ALIGN || opcode==CMD_ALIGN_PICK) {
        if(arm_work_status.state!=ARM_WORK_WAIT_VISION && arm_work_status.state!=ARM_WORK_ALIGNED &&
           arm_work_status.state!=ARM_WORK_PICKED && arm_work_status.state!=ARM_WORK_PLACED) return ROUTE_BAD_STATE;
        for(i=0;i<3U;i++) if(!pose_ok(i,pose[i]))return ROUTE_BAD_VALUE;
        if(opcode==CMD_ALIGN_PICK) {
            if(!material_work()) return ROUTE_BAD_STATE;
#if ARM_TRAY_ENABLED
            if(tray_count>=TRAY_CAPACITY || tray_uncertain) return ROUTE_BAD_STATE;
            if(!tray_pose_ok(ARM_TRAY_PLACE_Z_CDEG,tray_load_yaw_target(),tray_load_reach_target())) return ROUTE_BAD_VALUE;
#else
            if(p[13]) return ROUTE_BAD_STATE;
            if(!pose_ok(ARM_Z,ARM_CLEAR_Z_CDEG)) return ROUTE_BAD_VALUE;
#endif
        }
        if(!align_plan(pose,opcode==CMD_ALIGN_PICK))return ROUTE_BAD_VALUE;
#if ARM_TRAY_ENABLED
        storage_departure=0U;
        claw_open();
#else
        if (material_work() && arm_work_status.state == ARM_WORK_PICKED) claw_open();
#endif
        remember(p);
        arm_work_status.aligned_command_id=0U;
        if(opcode==CMD_ALIGN_PICK) {
            aligned_z=ARM_CLEAR_Z_CDEG;
            arm_work_status.aligned_command_id=command;
            plan_done_state=ARM_WORK_WAIT_GRIP;
        }
        state(ARM_WORK_ALIGNING);
        if(!plan_count) finish_plan();
    } else if(opcode==CMD_PICK || opcode==CMD_TRAY_RELOAD_PICK) {
        int32_t lift_z;
        const int32_t z_min = arm_motor_config[ARM_Z].min_cdeg;
        const int32_t z_max = arm_motor_config[ARM_Z].max_cdeg<ARM_Z_MAX_CDEG ?
            arm_motor_config[ARM_Z].max_cdeg : ARM_Z_MAX_CDEG;
        const uint16_t tolerance = arm_motor_config[ARM_Z].tolerance_cdeg;
        if(arm_work_status.state!=ARM_WORK_ALIGNED || !reference ||
           reference!=arm_work_status.aligned_command_id) return ROUTE_BAD_STATE;

#if ARM_TRAY_ENABLED
        if(tray_count>=TRAY_CAPACITY || tray_uncertain ||
           (opcode==CMD_TRAY_RELOAD_PICK)!=processing_work()) return ROUTE_BAD_STATE;
        if(opcode==CMD_TRAY_RELOAD_PICK && slot!=placed_slots[reloaded_count]) return ROUTE_CONFLICT;
        if(overlap && (!pose_ok(ARM_REACH,pose[ARM_REACH]) ||
           arm_motor_status[ARM_Z].position_cdeg<ARM_ALIGN_MICRO_MIN_Z_CDEG)) return ROUTE_BAD_VALUE;
        if(!tray_pose_ok(ARM_TRAY_PLACE_Z_CDEG,tray_load_yaw_target(),tray_load_reach_target())) return ROUTE_BAD_VALUE;
#endif
        /* Settled encoder feedback can lie just outside the legal target range. */
        lift_z = arm_motor_status[ARM_Z].position_cdeg;
        if (lift_z > z_max) {
            if (distance_cdeg(lift_z, z_max) > tolerance) return ROUTE_BAD_VALUE;
            lift_z = z_max;
        } else if (lift_z < z_min) {
            if (distance_cdeg(lift_z, z_min) > tolerance) return ROUTE_BAD_VALUE;
            lift_z = z_min;
        }

        lower = (int64_t)lift_z + ARM_Z_DOWN_SIGN * ARM_PICK_DROP_CDEG;
#if ARM_TRAY_ENABLED
        if(opcode==CMD_TRAY_RELOAD_PICK) {
            lower=pose[ARM_Z];
            if(lower>=lift_z) return ROUTE_BAD_VALUE;
        }
#endif
        if (lower < z_min || lower > z_max) return ROUTE_BAD_VALUE;
        aligned_z = lift_z;
        start_plan(ARM_WORK_WAIT_GRIP);
#if ARM_TRAY_ENABLED
        if(overlap && !ArmCAN_PositionWithinCustomTolerance(ARM_REACH,pose[ARM_REACH],ARM_ALIGN_REACH_TOLERANCE_CDEG)) {
            /* Finish reach before the final descent below the horizontal clearance. */
            const int32_t approach_z=lower<ARM_ALIGN_MICRO_MIN_Z_CDEG ? ARM_ALIGN_MICRO_MIN_Z_CDEG : (int32_t)lower;
            plan_linear_axes(approach_z,pose[ARM_REACH]);
            if(lower<approach_z) plan_axis(ARM_Z,(int32_t)lower);
        } else
#endif
        plan_axis(ARM_Z,(int32_t)lower);
#if ARM_TRAY_ENABLED
        if(overlap) arm_work_status.target_cdeg[ARM_REACH]=pose[ARM_REACH];
#endif
        remember(p);arm_work_status.target_cdeg[ARM_Z]=(int32_t)lower;state(ARM_WORK_LOWERING);
    } else if(opcode==CMD_GRIP_DONE) {
        if(arm_work_status.state!=ARM_WORK_WAIT_GRIP || !reference ||
           reference!=arm_work_status.aligned_command_id)return ROUTE_BAD_STATE;
        remember(p);lift_after_grip();
    } else if(opcode==CMD_GRIP_ABORT) {
        if((arm_work_status.state!=ARM_WORK_LOWERING && arm_work_status.state!=ARM_WORK_WAIT_GRIP) ||
           !reference || reference!=arm_work_status.aligned_command_id) return ROUTE_BAD_STATE;
        remember(p);
        if(arm_work_status.state==ARM_WORK_LOWERING) {
            /* Complete the current Z move before reversing, with the claw open. */
            grip_abort_pending=1U;
            report();
        } else lift_after_grip_abort();
    } else {
        if(arm_work_status.state!=ARM_WORK_WAIT_VISION && arm_work_status.state!=ARM_WORK_ALIGNED &&
           arm_work_status.state!=ARM_WORK_PICKED && arm_work_status.state!=ARM_WORK_PLACED) return ROUTE_BAD_STATE;
#if ARM_TRAY_ENABLED
        if(material_work() ? tray_count!=TRAY_CAPACITY :
           (processing_work() ? reloaded_count!=TRAY_CAPACITY : placed_count!=TRAY_CAPACITY))
            return ROUTE_BAD_STATE;
        if(storage_departure) {
            if(tray_uncertain || ArmCAN_Busy() || !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) ||
               !tray_transfer_clear_now()) return ROUTE_BAD_STATE;
            for(i=0U;i<ARM_AXIS_COUNT;i++) arm_work_status.target_cdeg[i]=0L;
            remember(p);tray_begin(tray_departure_actions,ARM_WORK_READY_LEAVE);
            return ROUTE_OK;
        }
#endif
        if(!finish_station_plan())return ROUTE_BAD_VALUE;
#if !ARM_TRAY_ENABLED
        claw_open();
#endif
        remember(p);state(ARM_WORK_PARKING);
    }
    return ROUTE_OK;
}

static RouteResult_t debug_move(uint32_t selected,int32_t target,uint8_t return_zero)
{
    uint8_t axis,i;
    int32_t pose[3]={0,0,0};
    if(Route_IsActive() || Chassis_IsBusy() || Route_AuxIsBusy()) return ROUTE_BUSY;
    if(!origins() || (arm_work_status.state!=ARM_WORK_READY &&
       arm_work_status.state!=ARM_WORK_DEBUG_HOLD)) return ROUTE_BAD_STATE;
    if(return_zero) {
        if(!pose_plan(pose,ARM_WORK_READY)) return ROUTE_BAD_VALUE;
        state(ARM_WORK_PARKING);
    } else {
        if(selected>=ARM_AXIS_COUNT) return ROUTE_BAD_VALUE;
        axis=(uint8_t)selected;
        if(!pose_ok(axis,target)) return ROUTE_BAD_VALUE;
        if(axis==ARM_YAW && !clearance_ok()) return ROUTE_BAD_VALUE;
        start_plan(ARM_WORK_DEBUG_HOLD);
        for(i=0;i<ARM_AXIS_COUNT;i++)
            arm_work_status.target_cdeg[i]=arm_motor_status[i].position_cdeg;
        arm_work_status.target_cdeg[axis]=target;
        if(axis==ARM_YAW) {
            arm_work_status.target_cdeg[ARM_Z]=ARM_CLEAR_Z_CDEG;
            arm_work_status.target_cdeg[ARM_REACH]=ARM_CLEAR_REACH_CDEG;
            plan_axis(ARM_Z,ARM_CLEAR_Z_CDEG);
            plan_axis(ARM_REACH,ARM_CLEAR_REACH_CDEG);
        }
        plan_axis(axis,target);
        state(ARM_WORK_DEBUG_MOVING);
    }
    return ROUTE_OK;
}

#if ARM_TRAY_ENABLED
/* Let Z keep rising while the horizontal axes start as clearance becomes available. */
static uint8_t start_transfer_axes(const ArmPlanStep_t *step)
{
    uint8_t axis;
    uint8_t allowed=AXIS_BIT(ARM_Z);
    /* Retract with the lift after a processing pickup. Extension still waits for clearance. */
    if(tray_transfer_height_ok() || (tray_actions==tray_processing_load_actions &&
       step->target[ARM_REACH]<=arm_motor_status[ARM_REACH].position_cdeg))
        allowed|=AXIS_BIT(ARM_REACH);
    if(tray_transfer_clear_now()) allowed|=AXIS_BIT(ARM_YAW);
    for(axis=0U;axis<ARM_AXIS_COUNT;axis++) {
        const uint8_t bit=AXIS_BIT(axis);
        if(!(transfer_pending & allowed & bit)) continue;
        if(!ArmCAN_MoveWithTolerance(axis,step->target[axis],0U)) {
            fail(ARM_WORK_POSE,axis);return 0U;
        }
        if(arm_work_status.active_axis==255U) arm_work_status.active_axis=axis;
        transfer_pending&=(uint8_t)~bit;
    }
    if(transfer_pending && !ArmCAN_AxisBusy(ARM_Z) && !ArmCAN_AxisBusy(ARM_REACH)) {
        fail(ARM_WORK_POSE,(transfer_pending & AXIS_BIT(ARM_REACH)) ? ARM_REACH : ARM_YAW);
        return 0U;
    }
    return 1U;
}
#endif

void ArmWork_Task(void)
{
    uint8_t axis;
    const ArmPlanStep_t *step;
    ArmCAN_Task();
    if(arm_work_debug.trigger!=debug_trigger) {
        debug_trigger=arm_work_debug.trigger;
        if(arm_work_debug.command==0U) {Route_Stop();arm_work_debug.result=ROUTE_OK;}
#if CHASSIS_TRIM_ENABLED
        else if(ChassisTrim_IsActive()) arm_work_debug.result=ROUTE_BUSY;
#endif
        else if(arm_work_debug.command==1U) {
            arm_work_debug.result=zero();
            if(arm_work_debug.result==ROUTE_OK) {have_saved=0U;highest_command=0U;}
        } else if(arm_work_debug.command==2U || arm_work_debug.command==3U) {
            arm_work_debug.result=debug_move(arm_work_debug.axis,arm_work_debug.target_cdeg,
                (uint8_t)(arm_work_debug.command==3U));
        } else if(arm_work_debug.command==4U) {
            if(arm_work_debug.axis>=ARM_AXIS_COUNT) arm_work_debug.result=ROUTE_BAD_VALUE;
            else if(Route_IsActive() || Chassis_IsBusy() || Route_AuxIsBusy())
                arm_work_debug.result=ROUTE_BUSY;
            else arm_work_debug.result=ArmCAN_Probe((uint8_t)arm_work_debug.axis)?ROUTE_OK:ROUTE_BUSY;
#if ARM_TRAY_ENABLED
        } else if(arm_work_debug.command==5U) {
            if(Route_IsActive() || Chassis_IsBusy() || Route_AuxIsBusy()) arm_work_debug.result=ROUTE_BUSY;
            else {
                tray_count=tray_head=tray_uncertain=destination_slot=0U;
                tray_index=TRAY_CAPACITY;
                claw_open();
                arm_work_debug.result=ROUTE_OK;
                report();
            }
#endif
        } else arm_work_debug.result=ROUTE_BAD_VALUE;
    }
    if(managed && !context_valid(arm_work_status.route_id,arm_work_status.point_index,
       arm_work_status.work_id)) {
#if ARM_TRAY_ENABLED
        if(tray_actions==tray_departure_actions && route_status.state==ROUTE_RUNNING &&
           route_status.route_id==arm_work_status.route_id && route_status.point_index>arm_work_status.point_index) {
            /* The route owns the chassis while this arm plan finishes. */
        } else
#endif
        if(arm_work_status.state==ARM_WORK_READY_LEAVE && !ArmCAN_Busy()) {
            managed=0U;arm_work_status.active_axis=255U;state(ARM_WORK_READY);
        } else {fail(ARM_WORK_CONTEXT,255U);return;}
    }
    if((managed || plan_count) && !origins()) {
        uint8_t failed_axis=ARM_AXIS_COUNT;
        for(axis=0U;axis<ARM_AXIS_COUNT;axis++) {
            if(arm_motor_status[axis].state==ARM_MOTOR_FAULT) {
                failed_axis=axis;
                break;
            }
            if(!arm_motor_status[axis].homed && failed_axis==ARM_AXIS_COUNT) failed_axis=axis;
        }
        fail(ARM_WORK_MOTOR,failed_axis);return;
    }
    if(arm_work_status.state==ARM_WORK_ZEROING) {
        axis=origin_index;
        if(arm_motor_status[axis].state==ARM_MOTOR_FAULT) {fail(ARM_WORK_MOTOR,axis);return;}
        if(ArmCAN_Busy())return;
        if(!arm_motor_status[axis].homed) {fail(ARM_WORK_MOTOR,axis);return;}
        origin_index++;
        if(origin_index<3U) {
            arm_work_status.active_axis=origin_index;
            if(!ArmCAN_RecordOrigin(origin_index))fail(ARM_WORK_MOTOR,origin_index);
        } else {arm_work_status.active_axis=255U;state(ARM_WORK_READY);}
        return;
    }
    if (arm_work_status.state == ARM_WORK_LIFTING &&
#if ARM_TRAY_ENABLED
        claw_holding &&
#else
        material_work() && plan_done_state==ARM_WORK_PICKED &&
#endif
        (uint32_t)(HAL_GetTick() - claw_closed_at) < ARM_CLAW_CLOSE_MS) return;
    if(!plan_count) {
#if ARM_TRAY_ENABLED
        if(tray_actions) tray_task();
#endif
        return;
    }
    if(moving) {
        uint8_t busy=0U;
#if ARM_TRAY_ENABLED
        /* Start the PWM in the same task pass that transmits the outbound yaw move. */
        if(tray_actions && !tray_turn_started &&
           (tray_actions[tray_step]==TRAY_LOAD_REACH || tray_actions[tray_step]==TRAY_PICK_LOWER ||
            (tray_actions==tray_processing_load_actions && tray_actions[tray_step]==TRAY_LOAD_LOWER)) &&
           arm_can_diag[ARM_YAW].tx_completed!=tray_turn_tx_before &&
           arm_can_diag[ARM_YAW].tx_raw[1]==0xFDU && arm_can_diag[ARM_YAW].last_hal_status==(uint32_t)HAL_OK) {
            if(!tray_start_turn_servos()) return;
        }
        if(tray_actions==tray_unload_actions && tray_actions[tray_step]==TRAY_RELEASE &&
           plan_align_yaw==ALIGN_YAW_TRAY_TRANSFER && plan_index==0U &&
           !tray_preindex_next()) return;
#endif
        step=&plan_steps[plan_index];
#if ARM_TRAY_ENABLED
        if(transfer_pending) {
            if(!start_transfer_axes(step)) return;
            busy=(uint8_t)(transfer_pending!=0U);
        }
#endif
        for(axis=0U;axis<ARM_AXIS_COUNT;axis++) {
            if(!(step->axis_mask & AXIS_BIT(axis))) continue;
#if ARM_TRAY_ENABLED
            if(transfer_pending & AXIS_BIT(axis)) continue;
#endif
            if(ArmCAN_AxisBusy(axis)) busy=1U;
            else if(arm_motor_status[axis].state!=ARM_MOTOR_DONE) {fail(ARM_WORK_MOTOR,axis);return;}
        }
        if(busy) return;
        moving=0U;plan_index++;
    }
    if(plan_index==plan_count) {
        finish_plan();
        return;
    }
    step=&plan_steps[plan_index];
    arm_work_status.active_axis=255U;
#if ARM_TRAY_ENABLED
    if(plan_align_yaw==ALIGN_YAW_TRAY_TRANSFER && plan_index==0U) {
        moving=1U;
        transfer_pending=step->axis_mask;
        (void)start_transfer_axes(step);
        return;
    }
#endif
    for(axis=0U;axis<ARM_AXIS_COUNT;axis++) {
        uint16_t tolerance=0U;
        if(!(step->axis_mask & AXIS_BIT(axis))) continue;
        if(arm_work_status.active_axis==255U) arm_work_status.active_axis=axis;
        if(axis==ARM_YAW) {
            uint8_t allowed;
#if ARM_TRAY_ENABLED
            if(plan_align_yaw==ALIGN_YAW_PROCESSING_PARK)
                allowed=step->target[axis]==ARM_TRANSPORT_YAW_CDEG && yaw_clear_now() &&
                    ArmCAN_PositionWithinTolerance(ARM_Z,ARM_PROCESSING_PARK_Z_CDEG);
            else if(plan_align_yaw==ALIGN_YAW_TRAY_RETURN)
                allowed=step->target[axis]==ARM_TRANSPORT_YAW_CDEG && tray_return_yaw_ok();
            else if(plan_align_yaw==ALIGN_YAW_TRAY_PICK)
                allowed=step->target[axis]==tray_pick_yaw_target() && tray_pick_turn_ok();
            else if(plan_align_yaw==ALIGN_YAW_DEPARTURE)
                allowed=step->target[axis]==ARM_TRANSPORT_YAW_CDEG &&
                    ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) &&
                    tray_transfer_clear_now();
            else if(tray_actions && !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG)) allowed=0U;
            else
#endif
            allowed=plan_align_yaw==ALIGN_YAW_CLEARANCE ? yaw_clear_now() :
                direct_align_yaw_ok(step->target[axis],plan_align_yaw,0U);
            if(!allowed) {fail(ARM_WORK_POSE,axis);return;}
        }
        if(axis==ARM_REACH && arm_work_status.state==ARM_WORK_ALIGNING &&
           step->target[axis]!=ARM_CLEAR_REACH_CDEG) tolerance=ARM_ALIGN_REACH_TOLERANCE_CDEG;
#if ARM_TRAY_ENABLED
        if(axis==ARM_REACH && plan_align_yaw==ALIGN_YAW_TRAY_PICK && step->target[axis]==ARM_TRAY_REACH_CDEG) {
            if(!ArmCAN_MoveTrayPickupReach(step->target[axis])) {fail(ARM_WORK_POSE,axis);return;}
            continue;
        }
        if(axis==ARM_REACH && arm_work_status.state==ARM_WORK_LOWERING && arm_work_status.opcode==CMD_TRAY_RELOAD_PICK)
            tolerance=ARM_ALIGN_REACH_TOLERANCE_CDEG;
        if(axis==ARM_REACH && arm_work_status.state==ARM_WORK_TRAY_LOADING &&
           material_work() && step->target[axis]==ARM_MATERIAL_TRAY_LOAD_REACH_CDEG)
            tolerance=ARM_MATERIAL_TRAY_LOAD_TOLERANCE_CDEG;
#endif
        if(!ArmCAN_MoveWithTolerance(axis,step->target[axis],tolerance)) {
            fail(ARM_WORK_POSE,axis);return;
        }
    }
    moving=1U;
}
