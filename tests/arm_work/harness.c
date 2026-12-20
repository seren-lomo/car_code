#include "arm_work.h"
#include "arm_config.h"
#include "route_keys.h"
#include "chassis_debug.h"
#include "tim.h"
#if CHASSIS_ARM_COMBINED_TEST_MODE
#include "chassis_trim.h"
#include "chassis_heading.h"
#include "imu.h"
#endif

TIM_HandleTypeDef htim3;
static uint32_t pwm_compare, claw_ch3_compare, pwm_close_count, pwm_bad_channel, tick;
static uint32_t axis_moves[ARM_AXIS_COUNT];
#if ARM_TRAY_ENABLED
static uint32_t tray_pwm_log[16], tray_pwm_writes, tray_pwm_starts, tray_changed_at;
static uint32_t tray_timing_errors, tray_pick_index[6], tray_picks, tray_z_moves, z_moves_at_tray_yaw;
static uint32_t load_yaw_at,load_yaw_done_at,load_reach_at,load_release_at,load_return_moves;
static uint32_t pick_yaw_at,pick_lower_count,pick_open_count;
static uint32_t pick_start_reach_moves,pick_expect_reach_moves,pick_sweep_overlap_ticks;
static uint32_t processing_park_yaw_count;
static uint32_t load_lift_at, load_early_retracts, load_clear_extensions;
static uint32_t unload_sweep_ticks, preindex_count;
static uint8_t preindexed;
static int32_t material_tray_residual_counts;
static uint8_t simulate_processing_z_ceiling;
static int32_t placed_z[6], placed_yaw[6], placed_reach[6];
static uint32_t placements;
static uint8_t processing_station(uint16_t work)
{
    return work==ROUTE_WORK_PROCESSING_1 || work==ROUTE_WORK_PROCESSING_2;
}
static int32_t expected_tray_yaw(uint8_t loading)
{
    const uint16_t work=arm_work_status.work_id;
    if(!loading && (work==ROUTE_WORK_STORAGE_1 || work==ROUTE_WORK_STORAGE_2))
        return ARM_STORAGE_TRAY_PICK_YAW_CDEG;
    if(!processing_station(work)) return ARM_TRAY_YAW_CDEG;
    return loading ? ARM_PROCESSING_TRAY_LOAD_YAW_CDEG : ARM_PROCESSING_TRAY_YAW_CDEG;
}
static int32_t expected_tray_load_reach(void)
{
    const uint16_t work=arm_work_status.work_id;
    if(processing_station(work)) return ARM_PROCESSING_TRAY_LOAD_REACH_CDEG;
    return work==ROUTE_WORK_MATERIAL_1 || work==ROUTE_WORK_MATERIAL_2 ?
        ARM_MATERIAL_TRAY_LOAD_REACH_CDEG : ARM_TRAY_REACH_CDEG;
}
static uint8_t at_tray_load_reach(void)
{
    const int32_t reach=expected_tray_load_reach();
    if(reach==ARM_MATERIAL_TRAY_LOAD_REACH_CDEG)
        return ArmCAN_PositionWithinCustomTolerance(ARM_REACH,reach,ARM_MATERIAL_TRAY_LOAD_TOLERANCE_CDEG);
    return ArmCAN_PositionWithinTolerance(ARM_REACH,reach);
}
static uint8_t tray_pick_target(void)
{
    return arm_work_status.state==ARM_WORK_TRAY_UNLOADING &&
        arm_work_status.target_cdeg[ARM_YAW]==expected_tray_yaw(0U);
}
#endif
#if ARM_TRAY_ENABLED
static uint8_t transfer_height_ok(void)
{
    return arm_motor_status[ARM_Z].position_cdeg>=ARM_TRAY_TRANSFER_MIN_Z_CDEG ||
        ArmCAN_PositionWithinTolerance(ARM_Z,ARM_TRAY_TRANSFER_MIN_Z_CDEG);
}
static uint8_t carry_to_slot(void)
{
    return arm_work_status.state==ARM_WORK_TRAY_UNLOADING &&
        !tray_pick_target() && pwm_compare==ARM_CLAW_CLOSED_COMPARE;
}
#endif
void mock_tim_set_compare(TIM_HandleTypeDef *timer,uint32_t channel,uint32_t value)
{
    if(timer==&htim3 && channel==TIM_CHANNEL_3) {
        claw_ch3_compare=value;
        if(value!=pwm_compare) pwm_bad_channel++;
        return;
    }
#if ARM_TRAY_ENABLED
    if(timer==&htim3 && channel==TIM_CHANNEL_2) {
        const uint8_t loading=(uint8_t)(arm_work_status.state==ARM_WORK_TRAY_LOADING);
        const uint8_t picking=tray_pick_target();
        const int32_t park_z=!loading && processing_station(arm_work_status.work_id) ?
            ARM_PROCESSING_PARK_Z_CDEG : ARM_CLEAR_Z_CDEG;
        if(tray_pwm_writes<16) tray_pwm_log[tray_pwm_writes]=value;
        tray_pwm_writes++;
        tray_changed_at=tick;
        preindexed=carry_to_slot();
        if(picking) {
            if(pick_yaw_at!=tick || !ArmCAN_AxisBusy(ARM_YAW)) tray_timing_errors++;
        } else if(preindexed) {
            preindex_count++;
            if(!ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) ||
               arm_motor_status[ARM_YAW].position_cdeg>ARM_YAW_MAX_CDEG) tray_timing_errors++;
        } else if(loading && processing_station(arm_work_status.work_id)) {
            if(load_yaw_at!=tick || !ArmCAN_AxisBusy(ARM_YAW) || !transfer_height_ok()) tray_timing_errors++;
        } else if(!ArmCAN_PositionWithinTolerance(ARM_Z,park_z) ||
                  !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG) ||
                  (loading ? (load_yaw_at!=tick || !ArmCAN_AxisBusy(ARM_YAW)) :
                   (ArmCAN_Busy() || !ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG)))) {
            tray_timing_errors++;
        }
        return;
    }
    if(value==ARM_TRAY_CLAW_OPEN_COMPARE) {
        pick_open_count++;
        if(!tray_pick_target() || pick_yaw_at!=tick || !ArmCAN_AxisBusy(ARM_YAW)) tray_timing_errors++;
    }
    if(value==ARM_CLAW_CLOSED_COMPARE && arm_work_status.state==ARM_WORK_TRAY_UNLOADING && tray_picks<6U) {
        tray_pick_index[tray_picks++]=tray_pwm_log[tray_pwm_writes-1U];
        if(pwm_compare!=ARM_TRAY_CLAW_OPEN_COMPARE || claw_ch3_compare!=ARM_TRAY_CLAW_OPEN_COMPARE ||
           !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_TRAY_PICK_Z_CDEG) ||
           !ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(0U)) ||
           !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_TRAY_REACH_CDEG) ||
           axis_moves[ARM_REACH]!=pick_start_reach_moves+pick_expect_reach_moves) tray_timing_errors++;
    }
    if(pwm_compare==ARM_CLAW_CLOSED_COMPARE) {
        if(arm_work_status.state==ARM_WORK_TRAY_LOADING && value==ARM_TRAY_CLAW_RELEASE_COMPARE) {
            load_release_at=tick;
            if(ArmCAN_Busy() || !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_TRAY_PLACE_Z_CDEG) ||
               !ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(1U)) ||
               !at_tray_load_reach() || tray_z_moves!=z_moves_at_tray_yaw+1U) tray_timing_errors++;
        }
        if(arm_work_status.state==ARM_WORK_TRAY_UNLOADING && value==ARM_CLAW_OPEN_COMPARE && placements<6U) {
            placed_z[placements]=arm_motor_status[ARM_Z].position_cdeg;
            placed_yaw[placements]=arm_motor_status[ARM_YAW].position_cdeg;
            placed_reach[placements++]=arm_motor_status[ARM_REACH].position_cdeg;
        }
    }
#endif
    if (timer!=&htim3 || channel!=TIM_CHANNEL_1) pwm_bad_channel++;
    pwm_compare=value;
    if (value==ARM_CLAW_CLOSED_COMPARE) pwm_close_count++;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer,uint32_t channel)
{
#if ARM_TRAY_ENABLED
    if(timer==&htim3 && channel==TIM_CHANNEL_2) {
        const int32_t first_pick_trim=(int32_t)ARM_TRAY_PICK_COMPARE_OFFSET+
            ARM_TRAY_FIRST_PICK_EXTRA_COMPARE;
        const uint32_t expected=(uint32_t)((int32_t)ARM_TRAY_FIRST_COMPARE+
            (tray_pick_target()?first_pick_trim:0L));
        tray_pwm_starts++;
        return tray_pwm_writes==1 && tray_pwm_log[0]==expected ? HAL_OK : HAL_ERROR;
    }
#endif
    return timer==&htim3 &&
        ((channel==TIM_CHANNEL_1 && pwm_compare==ARM_CLAW_OPEN_COMPARE) ||
         (channel==TIM_CHANNEL_3 && claw_ch3_compare==ARM_CLAW_OPEN_COMPARE)) ? HAL_OK : HAL_ERROR;
}
CAN_HandleTypeDef hcan={0};
volatile HAL_StatusTypeDef can_last_tx_status=HAL_OK;
static uint32_t mask,tx_count,stop_count,move_count;
static uint8_t response[3][8],response_n[3];
static uint32_t response_at[3];
static int32_t pos[3],target[3];
static int32_t motion_counts_per_tick[3];
static uint8_t moving[3],drop_function,drop_address,reject_function,stop_reject,tx_fail;
static uint8_t flags=1;
static uint8_t reply_delay_ms=2;
volatile ChassisDebug_t chassis_debug;
volatile uint32_t key0_level,key0_press_count;
static uint8_t key_levels[2]={1,1};
static uint32_t area_signals,selected_area,motion_inhibit;
GPIO_PinState HAL_GPIO_ReadPin(void *port,uint16_t pin)
{(void)pin;return key_levels[port==GPIOC?0:1]?GPIO_PIN_SET:GPIO_PIN_RESET;}
void Route_SetMotionInhibit(uint8_t inhibit) {motion_inhibit=inhibit;}
RouteResult_t Route_RequestStartArea(uint8_t area)
{
    if(Route_AuxIsBusy())return ROUTE_BUSY;
    if(Route_CheckStart()!=ROUTE_OK)return ROUTE_BAD_STATE;
    selected_area=area;area_signals++;route_status.state=ROUTE_EMPTY;
    return ROUTE_OK;
}

static uint32_t yaw_clearance_violations;
static uint32_t linear_overlap_ticks,linear_ticks_at_yaw,yaw_overlap_errors;
static uint32_t yaw_reach_overlap_ticks,three_axis_ticks,tray_yaw_overlap_errors;
static uint8_t yaw_preflight_rpm;
static uint8_t reproduce_reach_clearance, drift_after_clearance;
static int32_t align_reach_feedback_counts;
uint32_t HAL_GetTick(void) {return tick;}
uint32_t __get_PRIMASK(void) {return mask;}
void __disable_irq(void) {mask=1;}
void __set_PRIMASK(uint32_t m) {mask=m;}
void __DMB(void) {}
void *__aeabi_memclr4(void *out,uint32_t n)
{uint8_t *p=out;while(n--) *p++=0;return out;}
void *__aeabi_memclr(void *out,uint32_t n) {return __aeabi_memclr4(out,n);}
void *__aeabi_memcpy(void *out,const void *in,uint32_t n)
{uint8_t *p=out;const uint8_t *q=in;while(n--) *p++=*q++;return out;}
void *__aeabi_memcpy4(void *out,const void *in,uint32_t n)
{return __aeabi_memcpy(out,in,n);}
/* Python CPU harness implements the ARM EABI signed 64-bit division contract. */
__attribute__((naked)) void __aeabi_ldivmod(void) {__asm volatile("bx lr");}
__attribute__((naked)) void __aeabi_uldivmod(void) {__asm volatile("bx lr");}
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *u) {return u->ErrorCode;}
void can_SendCmd(volatile uint8_t *f,uint8_t n)
{
    uint8_t i,*r,function=f[1];
    uint32_t v,pulses,rpm;
    tx_count++;
    can_last_tx_status=HAL_ERROR;
    if(tx_fail || f[0]<5 || f[0]>7 || f[n-1]!=0x6B)return;
    i=(uint8_t)(f[0]-5);r=response[i];
    r[0]=f[0];r[1]=function;r[2]=2;r[3]=0x6B;response_n[i]=4;
    if(function==0xFE) {stop_count++;moving[i]=0;target[i]=pos[i];if(stop_reject)r[2]=0xE2;}
    if(function==0xFD) {
        uint8_t returning=0U,pick_sweep=0U,carrying=0U;
        if(n!=13 || f[10]!=2 || f[11]!=0)return;
        move_count++;axis_moves[i]++;
#if ARM_TRAY_ENABLED
        if(arm_work_status.state==ARM_WORK_TRAY_LOADING) {
            returning=(uint8_t)(arm_work_status.target_cdeg[ARM_YAW]==ARM_TRANSPORT_YAW_CDEG);
            carrying=(uint8_t)(!returning && processing_station(arm_work_status.work_id));
            if(i==ARM_YAW && !returning) {
                load_yaw_at=tick;load_yaw_done_at=load_reach_at=load_release_at=0U;
            } else if(i==ARM_REACH && !returning) {
                const uint32_t settle_at=tray_changed_at+ARM_TRAY_SETTLE_MS;
                const uint32_t ready_at=load_yaw_done_at>settle_at ? load_yaw_done_at : settle_at;
                load_reach_at=tick;
                if(arm_work_status.target_cdeg[ARM_REACH]!=expected_tray_load_reach()) tray_timing_errors++;
                if(carrying) {
                    if(f[2] && !transfer_height_ok()) {
                        load_early_retracts++;
                        if(tick!=load_lift_at || !ArmCAN_AxisBusy(ARM_Z)) tray_timing_errors++;
                    } else if(!f[2]) {
                        load_clear_extensions++;
                        if(!transfer_height_ok()) tray_timing_errors++;
                    }
                } else if(!load_yaw_done_at || tick<ready_at || tick-ready_at>40U ||
                          !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) ||
                          !ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(1U))) tray_timing_errors++;
            } else if(i==ARM_Z && carrying && pwm_compare==ARM_CLAW_CLOSED_COMPARE &&
                      arm_work_status.target_cdeg[ARM_Z]==ARM_CLEAR_Z_CDEG) {
                load_lift_at=tick;
            } else if(i==ARM_Z) {
                if(ArmCAN_AxisBusy(ARM_REACH) || ArmCAN_AxisBusy(ARM_YAW) ||
                   !at_tray_load_reach()) tray_timing_errors++;
                if(carrying && arm_work_status.target_cdeg[ARM_Z]==ARM_TRAY_PLACE_Z_CDEG &&
                   (!ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(1U)) ||
                    (uint32_t)(tick-tray_changed_at)<ARM_TRAY_SETTLE_MS)) tray_timing_errors++;
                if(arm_work_status.target_cdeg[ARM_Z]==ARM_CLEAR_Z_CDEG &&
                   (!load_release_at || tick-load_release_at<ARM_CLAW_RELEASE_MS ||
                    tick-load_release_at>=ARM_TRAY_UNLOAD_RELEASE_MS)) tray_timing_errors++;
            } else if(returning) {
                const uint8_t other=i==ARM_YAW ? ARM_REACH : ARM_YAW;
                const uint8_t to_origin=ARM_RETURN_TO_PHOTO_ORIGIN &&
                    arm_work_status.target_cdeg[ARM_REACH]==0L;
                if(!ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG)) tray_timing_errors++;
                if(to_origin) {
                    if(ArmCAN_AxisBusy(other) || (i==ARM_YAW ? !at_tray_load_reach() :
                       !ArmCAN_PositionWithinTolerance(ARM_YAW,0L)))
                        tray_timing_errors++;
                } else if(!ArmCAN_AxisBusy(other)) tray_timing_errors++;
                if(i==ARM_YAW) load_return_moves++;
            }
        } else if(tray_pick_target()) {
            const int32_t cur_yaw=arm_motor_status[ARM_YAW].position_cdeg;
            const uint8_t from_origin=(uint8_t)(ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
                ArmCAN_PositionWithinTolerance(ARM_REACH,0L));
            const uint8_t from_clear=(uint8_t)(cur_yaw>=ARM_YAW_MIN_CDEG-(int32_t)ARM_TOLERANCE_CDEG &&
                cur_yaw<=ARM_YAW_MAX_CDEG+(int32_t)ARM_TOLERANCE_CDEG &&
                (arm_motor_status[ARM_REACH].position_cdeg<=ARM_CLEAR_REACH_CDEG ||
                 ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG)));
            pick_sweep=(uint8_t)(i!=ARM_Z);
            if(i==ARM_REACH) {
                const int64_t rel_target=arm_motor_status[i].target_counts-arm_motor_status[i].origin_counts;
                if(ArmCAN_AxisBusy(ARM_YAW)) {
                    /* During the yaw sweep, reach may only retract to the 60 mm clearance corridor. */
                    if(ArmCAN_AxisBusy(ARM_Z) || !ArmCAN_PositionWithinTolerance(ARM_Z,0L) ||
                       !from_origin || rel_target!=ARM_CLEAR_REACH_CDEG*65536LL/36000) tray_timing_errors++;
                } else {
                    /* Final retraction to -115 mm happens only after yaw arrives over the tray. */
                    if(ArmCAN_AxisBusy(ARM_Z) || !ArmCAN_PositionWithinTolerance(ARM_Z,0L) ||
                       !ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(0U)) ||
                       (arm_motor_status[ARM_REACH].position_cdeg>ARM_CLEAR_REACH_CDEG &&
                        !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG)) ||
                       rel_target!=ARM_TRAY_REACH_CDEG*65536LL/36000) tray_timing_errors++;
                }
            } else if(i==ARM_YAW) {
                pick_yaw_at=tick;
                pick_start_reach_moves=axis_moves[ARM_REACH];
                pick_expect_reach_moves=from_origin ? 2U : 1U;
                if(ArmCAN_AxisBusy(ARM_Z) || !ArmCAN_PositionWithinTolerance(ARM_Z,0L) ||
                   (from_origin ? !ArmCAN_AxisBusy(ARM_REACH) :
                    (!from_clear || ArmCAN_AxisBusy(ARM_REACH)))) tray_timing_errors++;
            } else {
                pick_lower_count++;
                if(ArmCAN_AxisBusy(ARM_REACH) || ArmCAN_AxisBusy(ARM_YAW) ||
                   !ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(0U)) ||
                   !ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_TRAY_REACH_CDEG) ||
                   (uint32_t)(tick-tray_changed_at)<ARM_TRAY_SETTLE_MS ||
                   pwm_compare!=ARM_TRAY_CLAW_OPEN_COMPARE) tray_timing_errors++;
            }
        } else if(carry_to_slot()) {
            carrying=1U;
            if(i==ARM_REACH && !transfer_height_ok()) tray_timing_errors++;
            if(i==ARM_REACH && ArmCAN_AxisBusy(ARM_YAW) &&
               arm_motor_status[i].target_counts-arm_motor_status[i].origin_counts>
                   ARM_CLEAR_REACH_CDEG*65536LL/36000) tray_timing_errors++;
            if(i==ARM_Z && arm_motor_status[i].target_counts<arm_motor_status[i].origin_counts) {
                const int64_t final_counts=arm_motor_status[i].origin_counts+
                    (int64_t)arm_work_status.target_cdeg[ARM_Z]*65536/36000;
                if(arm_motor_status[i].target_counts!=final_counts) tray_timing_errors++;
                if(ArmCAN_AxisBusy(ARM_YAW) ||
                   !ArmCAN_PositionWithinTolerance(ARM_YAW,arm_work_status.target_cdeg[ARM_YAW]))
                    tray_timing_errors++;
                if(ArmCAN_AxisBusy(ARM_REACH) ||
                   !ArmCAN_PositionWithinTolerance(ARM_REACH,arm_work_status.target_cdeg[ARM_REACH]))
                    tray_timing_errors++;
            }
        } else if(!preindexed && tray_pwm_writes && (uint32_t)(tick-tray_changed_at)<ARM_TRAY_SETTLE_MS)
            tray_timing_errors++;
        if(i==ARM_Z) tray_z_moves++;
        if(i==ARM_YAW && arm_work_status.state==ARM_WORK_TRAY_UNLOADING &&
           processing_station(arm_work_status.work_id) &&
           arm_work_status.target_cdeg[ARM_YAW]==ARM_TRANSPORT_YAW_CDEG &&
           arm_work_status.target_cdeg[ARM_Z]==ARM_PROCESSING_PARK_Z_CDEG) {
            processing_park_yaw_count++;
            if(ArmCAN_AxisBusy(ARM_Z) ||
               !ArmCAN_PositionWithinTolerance(ARM_Z,ARM_PROCESSING_PARK_Z_CDEG)) tray_timing_errors++;
        }
        if(i==ARM_YAW && arm_motor_status[i].target_counts-arm_motor_status[i].origin_counts==
            (int64_t)expected_tray_yaw(arm_work_status.state==ARM_WORK_TRAY_LOADING)*65536/36000)
            z_moves_at_tray_yaw=tray_z_moves;
#endif
        if(i==ARM_YAW) {
            int32_t z=(int32_t)(((int64_t)pos[ARM_Z]-arm_motor_status[ARM_Z].origin_counts)*36000/65536);
            int32_t reach=pos[ARM_REACH]-arm_motor_status[ARM_REACH].origin_counts;
            int32_t error=reach-(int32_t)(ARM_CLEAR_REACH_CDEG*65536LL/36000);
            int32_t tolerance=(int32_t)(ARM_TOLERANCE_CDEG*65536U/36000U+
                32768U/ARM_PULSES_PER_REV+1U);
            const uint8_t departing=(uint8_t)(arm_work_status.state==ARM_WORK_READY_LEAVE);
            if(error<0 && !carrying && !departing)error=-error;
#if ARM_TRAY_ENABLED
            if(carrying && !transfer_height_ok()) tray_timing_errors++;
#endif
            if(z<ARM_YAW_MIN_Z_CDEG || (!returning && !pick_sweep && error>tolerance))
                yaw_clearance_violations++;
            if(ArmCAN_AxisBusy(ARM_Z) || ArmCAN_AxisBusy(ARM_REACH)) {
                yaw_overlap_errors++;
                if(!carrying && ((arm_work_status.state==ARM_WORK_TRAY_LOADING && !returning) ||
                   (arm_work_status.state==ARM_WORK_TRAY_UNLOADING && !pick_sweep))) tray_yaw_overlap_errors++;
            }
            linear_ticks_at_yaw=linear_overlap_ticks;
            yaw_preflight_rpm=0U;
        } else if(ArmCAN_AxisBusy(ARM_YAW)) {
            yaw_overlap_errors++;
            if(!carrying && ((arm_work_status.state==ARM_WORK_TRAY_LOADING && !returning) ||
               (arm_work_status.state==ARM_WORK_TRAY_UNLOADING && !pick_sweep))) tray_yaw_overlap_errors++;
        }
        pulses=((uint32_t)f[6]<<24)|((uint32_t)f[7]<<16)|((uint32_t)f[8]<<8)|f[9];
        rpm=((uint32_t)f[3]<<8)|f[4];
        motion_counts_per_tick[i]=(int32_t)((rpm*65536U+59999U)/60000U);
        target[i]=pos[i]+(f[2]?-1:1)*(int32_t)(pulses*65536U/3200U);moving[i]=1;
#if ARM_TRAY_ENABLED
        if(material_tray_residual_counts && i==ARM_REACH &&
           arm_work_status.state==ARM_WORK_TRAY_LOADING &&
           arm_work_status.target_cdeg[ARM_YAW]==expected_tray_yaw(1U) &&
           arm_work_status.target_cdeg[ARM_REACH]==ARM_MATERIAL_TRAY_LOAD_REACH_CDEG)
            target[i]=arm_motor_status[i].target_counts+material_tray_residual_counts;
        if(simulate_processing_z_ceiling && i==ARM_Z) {
            /* Reproduce the latest logged stop at +924 cdeg relative to the origin. */
            const int32_t ceiling=arm_motor_status[i].origin_counts+1683;
            if(target[i]>ceiling) target[i]=ceiling;
        }
#endif
        if(reproduce_reach_clearance && i==ARM_REACH &&
           arm_motor_status[i].target_counts-arm_motor_status[i].origin_counts==ARM_CLEAR_REACH_CDEG*65536LL/36000) {
            /* Recorded feedback: -34866 encoder counts relative to origin = -19152 cdeg. */
            target[i]=arm_motor_status[i].origin_counts-34866;
        }
        if(align_reach_feedback_counts && i==ARM_REACH &&
           arm_motor_status[i].target_counts-arm_motor_status[i].origin_counts==-7029LL*65536/36000)
            target[i]=arm_motor_status[i].origin_counts+align_reach_feedback_counts;
    }
    if(function==0x36) {
        v=(uint32_t)(pos[i]<0?-pos[i]:pos[i]);r[2]=(uint8_t)(pos[i]<0);
        r[3]=(uint8_t)(v>>24);r[4]=(uint8_t)(v>>16);r[5]=(uint8_t)(v>>8);r[6]=(uint8_t)v;
        r[7]=0x6B;response_n[i]=8;
    } else if(function==0x35) {
        r[2]=(uint8_t)(target[i]<pos[i]);r[3]=0;r[4]=moving[i]?10:(i==ARM_YAW?yaw_preflight_rpm:0);
        r[5]=0x6B;response_n[i]=6;
    } else if(function==0x3A)r[2]=flags;
    if(function==reject_function) {r[2]=0xE2;response_n[i]=4;}
    if(function==drop_function && (!drop_address || f[0]==drop_address))response_n[i]=0;
    response_at[i]=tick+reply_delay_ms;
    can_last_tx_status=HAL_OK;
}
static void step(uint32_t ms)
{
    uint8_t i,n;
    while(ms--) {
        tick++;
        for(i=0;i<3;i++) {
            if(moving[i]) {
                const int32_t counts_per_tick=motion_counts_per_tick[i];
                if(target[i]-pos[i]>counts_per_tick)pos[i]+=counts_per_tick;
                else if(pos[i]-target[i]>counts_per_tick)pos[i]-=counts_per_tick;
                else {pos[i]=target[i];moving[i]=0;}
            }
            if(response_n[i] && tick>=response_at[i]) {
                n=response_n[i];response_n[i]=0;
                ArmCAN_RxFrame((uint32_t)(5U+i)<<8,response[i]+1,(uint8_t)(n-1U));
            }
        }
        if(moving[ARM_Z] && moving[ARM_REACH]) linear_overlap_ticks++;
#if ARM_TRAY_ENABLED
        if(moving[ARM_Z] && moving[ARM_YAW] && moving[ARM_REACH] && carry_to_slot())
            unload_sweep_ticks++;
        if(tray_pick_target() && moving[ARM_YAW] && moving[ARM_REACH] && !moving[ARM_Z])
            pick_sweep_overlap_ticks++;
#endif
        if(moving[ARM_YAW] && moving[ARM_REACH]) {
            yaw_reach_overlap_ticks++;
            if(moving[ARM_Z]) three_axis_ticks++;
        }
        RouteKeys_Task();
#if CHASSIS_ARM_COMBINED_TEST_MODE
        ChassisTrim_Task();
#endif
        if(drift_after_clearance && ArmCAN_AxisBusy(ARM_REACH)) {
            ArmCAN_Task();
            if(arm_motor_status[ARM_REACH].state==ARM_MOTOR_DONE) {
                /* Simulate fresh position feedback outside tolerance before enabling yaw. */
                pos[ARM_REACH]-=10;
                arm_motor_status[ARM_REACH].position_counts=pos[ARM_REACH];
                arm_motor_status[ARM_REACH].position_cdeg=(int32_t)(
                    (pos[ARM_REACH]-arm_motor_status[ARM_REACH].origin_counts)*36000LL/65536);
                drift_after_clearance=0;
            }
        }
        ArmWork_Task();
#if ARM_TRAY_ENABLED
        if(load_yaw_at && !load_yaw_done_at && arm_work_status.state==ARM_WORK_TRAY_LOADING &&
           !ArmCAN_AxisBusy(ARM_YAW) &&
           ArmCAN_PositionWithinTolerance(ARM_YAW,expected_tray_yaw(1U))) load_yaw_done_at=tick;
#endif
    }
}

volatile RouteStatus_t route_status;
static uint32_t report_count, work_failed;
static uint8_t report_bytes[62];
#if CHASSIS_ARM_COMBINED_TEST_MODE
__attribute__((naked)) void __aeabi_fadd(void) {__asm volatile("bx lr");}
__attribute__((naked)) void __aeabi_i2f(void) {__asm volatile("bx lr");}
volatile ChassisMotion_t chassis_motion;
volatile ChassisHeading_t chassis_heading;
uint8_t Chassis_IsBusy(void) {return chassis_motion.state==CHASSIS_RUNNING;}
void Chassis_Stop(void) {chassis_motion.state=CHASSIS_STOPPED;}
void Chassis_Task(void) {}
uint8_t IMU_GetData(IMU_Data_t *out) {out->angle_deg[2]=0.0f;return 1U;}
ChassisResult_t Chassis_TrimTranslate(ChassisFineAxis_t axis,float mm,uint16_t rpm,float yaw)
{
    (void)axis;(void)mm;(void)rpm;(void)yaw;
    chassis_motion.state=CHASSIS_RUNNING;
    return CHASSIS_OK;
}
void Route_Stop(void) {ChassisTrim_Stop();Route_OnStop();}
#else
uint8_t Chassis_IsBusy(void) {return 0U;}
void Route_Stop(void) {Route_OnStop();route_status.state=ROUTE_STOPPED;}
#endif
uint8_t Route_IsActive(void) {return route_status.state==ROUTE_RUNNING || route_status.state==ROUTE_WAIT_WORK;}
#if ARM_TRAY_ENABLED
static uint8_t route_has_return;
uint8_t Route_CanReturnWhileParking(void) {return route_has_return;}
#endif
RouteResult_t Route_CompleteWork(uint32_t id,uint16_t index,uint8_t success)
{
    if(!Route_WorkMayComplete(id,index,success))return ROUTE_BUSY;
    if(!success) {work_failed++;Route_OnStop();route_status.state=ROUTE_FAULT;}
    else {route_status.state=ROUTE_RUNNING;route_status.point_index++;}
    return ROUTE_OK;
}
uint16_t Route_CRC16(const uint8_t *p,uint16_t n)
{uint16_t crc=0xffff;uint8_t b;while(n--){crc^=(uint16_t)*p++<<8;for(b=0;b<8;b++)crc=(crc&0x8000)?(crc<<1)^0x1021:crc<<1;}return crc;}
uint8_t RouteUART_Send(const uint8_t *p,uint16_t n)
{uint16_t i;if(n!=62)return 0;for(i=0;i<n;i++)report_bytes[i]=p[i];report_count++;return 1;}
static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put32(uint8_t *p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}
static uint8_t packet[32];
static RouteResult_t command(uint32_t id,uint8_t op,int32_t z,int32_t yaw,int32_t reach,uint32_t ref)
{
    uint8_t i;for(i=0;i<32;i++)packet[i]=0;
    if(op!=1){put32(packet,route_status.route_id);put16(packet+4,route_status.point_index);put16(packet+6,route_status.work_id);}
    put32(packet+8,id);packet[12]=op;put32(packet+16,(uint32_t)z);put32(packet+20,(uint32_t)yaw);
    put32(packet+24,(uint32_t)reach);put32(packet+28,ref);
    return Route_OnAuxCommand(0x31,packet,32);
}
static uint8_t until(uint32_t state)
{uint32_t i;for(i=0;i<90000;i++){if(arm_work_status.state==state)return 1;if(arm_work_status.state==ARM_WORK_FAULT)return 0;step(1);}return 0;}
static uint8_t home(void)
{return command(1,1,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY);}
static uint8_t station(uint16_t work)
{
    uint32_t before=tx_count;
    route_status.route_id=99;route_status.point_index=2;route_status.work_id=work;route_status.state=ROUTE_WAIT_WORK;
    Route_OnWork(99,2,work);
    if (arm_work_status.state!=ARM_WORK_WAIT_VISION || report_bytes[24]!=ARM_WORK_WAIT_VISION) return 0;
    step(250);
    return arm_work_status.state==ARM_WORK_WAIT_VISION && tx_count==before;
}
static uint8_t align(void)
{return command(10,2,-1000,200,-3000,0)==ROUTE_OK && until(ARM_WORK_ALIGNED);}
#define CHECK(c,n) do {if(!(c))return n;}while(0)
static RouteResult_t test_command(uint32_t session,uint16_t work,uint32_t cmd,uint8_t op,
                                 int32_t z,int32_t yaw,int32_t reach,uint32_t ref)
{
    uint8_t i;for(i=0;i<32;i++)packet[i]=0;
    put32(packet,session);put16(packet+4,0);put16(packet+6,work);
    put32(packet+8,cmd);packet[12]=op;put32(packet+16,(uint32_t)z);
    put32(packet+20,(uint32_t)yaw);put32(packet+24,(uint32_t)reach);put32(packet+28,ref);
    return Route_OnAuxCommand(0x31,packet,32);
}
static int test_standalone(uint32_t test)
{
    uint32_t before;uint16_t work;
    if(test==50 || test==51) {
        uint8_t key=test==50?1U:0U;
        key_levels[key]=0;step(100);
        CHECK(!tx_count && !area_signals,500);
        key_levels[key]=1;step(600);
        CHECK(arm_work_status.state==ARM_WORK_READY && !area_signals && !move_count,501);
        CHECK(route_keys_debug.arm_test_ready_count==1 && (report_bytes[28]&8),502);
        return 0;
    }
    if(test==52) {
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BAD_STATE,520);
        CHECK(test_command(1,101,1,6,0,0,0,0)==ROUTE_BAD_VALUE,521);
        Route_OnWork(99,0,102);step(100);
        CHECK(!move_count && arm_work_status.state==ARM_WORK_NEED_ORIGIN,522);return 0;
    }
    CHECK(home(),530);
    if(test==59) {
        route_status.state=ROUTE_RUNNING;
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BUSY,590);
        route_status.state=ROUTE_EMPTY;
    }
    before=tx_count;
    CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_OK,531);
    CHECK(arm_work_status.state==ARM_WORK_WAIT_VISION && report_bytes[24]==ARM_WORK_WAIT_VISION,5340);
    step(250);
    CHECK(tx_count==before,5341);
    if(test==54) {
        before=move_count;
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_OK && move_count==before,540);
    }
    CHECK(until(ARM_WORK_WAIT_VISION),532);
    CHECK(route_status.state==ROUTE_EMPTY && !area_signals,533);
    if(test==58) {
        CHECK(test_command(2,103,1,6,0,0,0,0)==ROUTE_BAD_STATE,580);
        CHECK(arm_work_status.route_id==1 && arm_work_status.work_id==102,581);return 0;
    }
    if(test==59) {
        CHECK(command(2,1,0,0,0,0)==ROUTE_BUSY,591);
        arm_work_debug.command=2;arm_work_debug.axis=0;arm_work_debug.target_cdeg=-900;
        arm_work_debug.trigger++;step(1);
        CHECK(arm_work_debug.result==ROUTE_BUSY,592);return 0;
    }
    if(test==55) {
        key_levels[0]=0;step(100);key_levels[0]=1;step(300);
        CHECK(arm_work_status.state==ARM_WORK_STOPPED && !work_failed,550);
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_CONFLICT,551);
        key_levels[1]=0;step(100);key_levels[1]=1;step(600);
        CHECK(arm_work_status.state==ARM_WORK_READY && !area_signals,552);
        CHECK(test_command(2,103,1,6,0,0,0,0)==ROUTE_OK,553);
        CHECK(until(ARM_WORK_WAIT_VISION),554);
        CHECK(test_command(1,102,2,2,0,0,0,0)==ROUTE_BAD_STATE,555);return 0;
    }
    if(test==57) {
        before=move_count;
        CHECK(test_command(1,102,2,2,ARM_Z_MIN_CDEG-1,0,0,0)==ROUTE_BAD_VALUE,570);
        CHECK(test_command(1,103,2,2,0,0,0,0)==ROUTE_BAD_STATE,571);
        put16(packet+4,1);
        CHECK(Route_OnAuxCommand(0x31,packet,32)==ROUTE_BAD_STATE,572);
        CHECK(move_count==before,573);return 0;
    }
    CHECK(test_command(1,102,2,2,-1000,200,-3000,0)==ROUTE_OK,534);
    if(test==56) {
        drop_function=0x36;step(1000);
        CHECK(arm_work_status.state==ARM_WORK_FAULT && !work_failed,560);
        CHECK(route_status.state==ROUTE_EMPTY,561);return 0;
    }
    CHECK(until(ARM_WORK_ALIGNED),535);
    if(test==54) {
        before=move_count;
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_OK,541);step(100);
        CHECK(move_count==before && arm_work_status.state==ARM_WORK_ALIGNED,542);
        CHECK(test_command(1,102,2,2,-1000,200,-3000,0)==ROUTE_OK,543);
        CHECK(test_command(1,102,2,2,-1001,200,-3000,0)==ROUTE_CONFLICT,544);
        CHECK(test_command(1,102,3,3,0,0,0,1)==ROUTE_BAD_STATE,545);return 0;
    }
    CHECK(test_command(1,102,3,3,0,0,0,2)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),536);
    before=move_count;step(500);
    CHECK(move_count==before && arm_work_status.state==ARM_WORK_WAIT_GRIP,537);
    CHECK(test_command(1,102,4,4,0,0,0,2)==ROUTE_OK && until(ARM_WORK_PICKED),538);
    CHECK(test_command(1,102,5,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),539);
    for(work=103;work<=107;work++) {
        int32_t parked_reach=arm_motor_status[ARM_REACH].position_cdeg;
        before=tx_count;
        CHECK(test_command(work,work,1,6,0,0,0,0)==ROUTE_OK,546);
        CHECK(arm_work_status.state==ARM_WORK_WAIT_VISION,547);
        step(250);
        CHECK(tx_count==before && arm_work_status.target_cdeg[ARM_REACH]==parked_reach,5500);
        CHECK(arm_motor_status[ARM_REACH].position_cdeg==parked_reach,5501);
        CHECK(test_command(work,work,2,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),548);
    }
    CHECK(route_status.state==ROUTE_EMPTY && !work_failed,549);return 0;
}
static RouteResult_t micro_command(uint32_t id,int32_t z,int32_t yaw,int32_t reach)
{
#if ARM_VISION_TEST_MODE
    return test_command(1,102,id,2,z,yaw,reach,0);
#else
    return command(id,2,z,yaw,reach,0);
#endif
}
static RouteResult_t claw_command(uint16_t work,uint32_t id,uint8_t op,uint32_t ref)
{
#if ARM_VISION_TEST_MODE
    return test_command(1,work,id,op,0,0,0,ref);
#else
    (void)work;
    return command(id,op,0,0,0,ref);
#endif
}

static int grip_abort_case(uint32_t test)
{
    const uint16_t work=ROUTE_WORK_MATERIAL_1;
    const int32_t pickup_reach=test==111 ? -25000 : -9000;
    const uint8_t abort_while_lowering=(uint8_t)(test==112);
    uint32_t id=2U,z_before,yaw_before,reach_before,closes_before,stops_before,overlap_before,yaw_overlaps_before;
    int32_t photo_z,lower_z;
#if ARM_TRAY_ENABLED
    uint32_t pwm_before;
#endif

    CHECK(home(),1100);
#if ARM_VISION_TEST_MODE
    CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_OK,1101);
#else
    CHECK(station(work),1101);
#endif
#if ARM_TRAY_ENABLED
    CHECK(claw_command(work,id,2,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),1102);
    CHECK(claw_command(work,id+1U,3,id)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1103);
    CHECK(claw_command(work,id+2U,4,id)==ROUTE_OK && until(ARM_WORK_PICKED),1104);
    CHECK(report_bytes[30]==1U,1105);
    pwm_before=tray_pwm_writes;
    id+=3U;
#endif
    CHECK(micro_command(id,-900,1200,pickup_reach)==ROUTE_OK && until(ARM_WORK_ALIGNED),1106);
    photo_z=arm_motor_status[ARM_Z].position_cdeg;
    CHECK(claw_command(work,id+2U,9,id)==ROUTE_BAD_STATE,1107);
    CHECK(claw_command(work,id+1U,3,id)==ROUTE_OK,1108);
    lower_z=arm_work_status.target_cdeg[ARM_Z];
    if(abort_while_lowering) {
        uint32_t elapsed;
        for(elapsed=0U;elapsed<10000U && arm_work_status.state==ARM_WORK_LOWERING &&
            arm_motor_status[ARM_Z].position_cdeg>-54000;elapsed++) step(1);
        CHECK(arm_work_status.state==ARM_WORK_LOWERING && arm_work_status.active_axis==ARM_Z &&
              arm_motor_status[ARM_Z].position_cdeg<=-54000 &&
              arm_motor_status[ARM_Z].position_cdeg>lower_z,1130);
    } else CHECK(until(ARM_WORK_WAIT_GRIP),1108);
    CHECK(claw_command(work,id+2U,9,id+1U)==ROUTE_BAD_STATE,1109);
    put32(packet+28,id);
    packet[13]=1U;
    CHECK(Route_OnAuxCommand(0x31,packet,32)==ROUTE_BAD_VALUE,1110);
    packet[13]=0U;
    put32(packet+16,1U);
    CHECK(Route_OnAuxCommand(0x31,packet,32)==ROUTE_BAD_VALUE,1111);
    CHECK(pwm_compare==(abort_while_lowering ? ARM_CLAW_OPEN_COMPARE : ARM_CLAW_CLOSED_COMPARE),1112);
    z_before=axis_moves[ARM_Z];yaw_before=axis_moves[ARM_YAW];reach_before=axis_moves[ARM_REACH];
    closes_before=pwm_close_count;stops_before=stop_count;
    CHECK(claw_command(work,id+2U,9,id)==ROUTE_OK && pwm_compare==ARM_CLAW_OPEN_COMPARE,1113);
    CHECK(claw_command(work,id+2U,9,id)==ROUTE_OK,1115);
    if(abort_while_lowering) {
        CHECK(report_bytes[24]==ARM_WORK_LOWERING && report_bytes[27]==9U &&
              arm_work_status.target_cdeg[ARM_Z]==lower_z && arm_work_status.aligned_command_id==id,1131);
        CHECK(claw_command(work,id+3U,4,id)==ROUTE_BAD_STATE,1132);
        CHECK(until(ARM_WORK_LIFTING) && ArmCAN_PositionWithinTolerance(ARM_Z,lower_z),1133);
    }
    CHECK(arm_work_status.state==ARM_WORK_LIFTING && !arm_work_status.aligned_command_id &&
          arm_work_status.target_cdeg[ARM_Z]==photo_z,1114);
    step(1);
    CHECK(ArmCAN_Busy() && arm_work_status.active_axis==ARM_Z,1116);
    CHECK(until(ARM_WORK_WAIT_VISION) && ArmCAN_PositionWithinTolerance(ARM_Z,photo_z),1117);
    CHECK(claw_command(work,id+2U,9,id)==ROUTE_OK,1118);
    step(600);
    CHECK(arm_work_status.state==ARM_WORK_WAIT_VISION && pwm_compare==ARM_CLAW_OPEN_COMPARE &&
          axis_moves[ARM_Z]==z_before+1U && axis_moves[ARM_YAW]==yaw_before &&
          axis_moves[ARM_REACH]==reach_before,1119);
    CHECK(pwm_close_count==closes_before && stop_count==stops_before && (report_bytes[28]&1U) &&
          arm_motor_status[ARM_Z].homed && arm_motor_status[ARM_YAW].homed &&
          arm_motor_status[ARM_REACH].homed,1134);
#if ARM_TRAY_ENABLED
    CHECK(tray_pwm_writes==pwm_before && report_bytes[30]==1U && !(report_bytes[28]&32U),1120);
#endif
    CHECK(claw_command(work,id+3U,4,id)==ROUTE_BAD_STATE,1121);
    if(test==111) {
        CHECK(micro_command(id+3U,0,200,-2000)==ROUTE_BAD_VALUE,1122);
        yaw_preflight_rpm=4U;
    }
    overlap_before=linear_overlap_ticks;
    yaw_overlaps_before=yaw_overlap_errors;
    CHECK(micro_command(id+3U,0,0,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),1123);
    if(test==111) {
        CHECK(yaw_overlap_errors==yaw_overlaps_before && !yaw_preflight_rpm,1135);
        CHECK(ARM_PARALLEL_RETRACT_ENABLE ? linear_ticks_at_yaw>overlap_before :
                                           linear_ticks_at_yaw==overlap_before,1136);
    }
    CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,0) && ArmCAN_PositionWithinTolerance(ARM_YAW,0) &&
          ArmCAN_PositionWithinTolerance(ARM_REACH,0),1124);
    CHECK(micro_command(id+4U,-900,1200,pickup_reach)==ROUTE_OK && until(ARM_WORK_ALIGNED),1125);
    CHECK(claw_command(work,id+5U,3,id+4U)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1126);
    CHECK(claw_command(work,id+6U,4,id+4U)==ROUTE_OK,1127);
#if ARM_TRAY_ENABLED
    reach_before=axis_moves[ARM_REACH];
    CHECK(until(ARM_WORK_TRAY_LOADING) && axis_moves[ARM_REACH]==reach_before+1U,1129);
#endif
    CHECK(until(ARM_WORK_PICKED),1127);
#if ARM_TRAY_ENABLED
    CHECK(report_bytes[30]==2U && tray_pwm_writes==pwm_before+1U,1128);
#endif
    return 0;
}

static int parallel_work_case(uint32_t test)
{
    uint32_t id=2U,elapsed;
    const int32_t yaw=test==116 ? ARM_MATERIAL_ALIGN_YAW_STEP_CDEG+800 : (test==113 ? 200 : 0);
    CHECK(home(),1140);
#if ARM_VISION_TEST_MODE
    CHECK(test_command(1,ROUTE_WORK_MATERIAL_1,1,6,0,0,0,0)==ROUTE_OK,1141);
#else
    CHECK(station(ROUTE_WORK_MATERIAL_1),1141);
#endif
    if(test==116) {
        CHECK(micro_command(id++,0,0,ARM_CLEAR_REACH_CDEG)==ROUTE_OK && until(ARM_WORK_ALIGNED),1142);
    }
    CHECK(micro_command(id,-80000,yaw,-12000)==ROUTE_OK,1143);
    if(test==114) {
        arm_motor_config[ARM_REACH].min_cdeg=-11000;
        step(100);
        CHECK(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_POSE &&
              arm_work_status.active_axis==ARM_REACH && !move_count && !ArmCAN_Busy() && stop_count==3U,1144);
        return 0;
    }
    for(elapsed=0U;elapsed<10000U && !linear_overlap_ticks;elapsed++) step(1);
    CHECK(arm_work_status.state==ARM_WORK_ALIGNING && arm_work_status.active_axis==ARM_Z &&
          linear_overlap_ticks && (test==113 ? three_axis_ticks>0U : !yaw_overlap_errors),1145);
    if(test==115) {
        drop_address=7U;drop_function=0x36;
        CHECK(until(ARM_WORK_FAULT),1146);
        CHECK(arm_work_status.fault==ARM_WORK_MOTOR && arm_work_status.active_axis==ARM_REACH &&
              arm_can_diag[ARM_REACH].fault_code==ARM_MOTOR_TIMEOUT && !moving[ARM_Z] &&
              !moving[ARM_REACH] && arm_motor_status[ARM_Z].state==ARM_MOTOR_STOPPED &&
              !axis_moves[ARM_YAW],1147);
        return 0;
    }
    CHECK(until(ARM_WORK_ALIGNED) && arm_work_status.aligned_command_id==id &&
          linear_ticks_at_yaw<linear_overlap_ticks && axis_moves[ARM_YAW]==1U &&
          (test==113 ? three_axis_ticks>0U : !yaw_overlap_errors) && !stop_count,1148);
    return 0;
}

static RouteResult_t align_pick_command(uint32_t id,uint8_t mode,int32_t z,int32_t yaw,int32_t reach,uint32_t ref)
{
    uint8_t i;
    for(i=0U;i<32U;i++) packet[i]=0U;
    put32(packet,arm_work_status.route_id);
    put16(packet+4,arm_work_status.point_index);
    put16(packet+6,arm_work_status.work_id);
    put32(packet+8,id);
    packet[12]=10U;packet[13]=mode;
    put32(packet+16,(uint32_t)z);put32(packet+20,(uint32_t)yaw);put32(packet+24,(uint32_t)reach);
    put32(packet+28,ref);
    return Route_OnAuxCommand(0x31,packet,32);
}

static int align_pick_case(uint32_t test)
{
    const uint16_t work=ROUTE_WORK_MATERIAL_1;
    const uint8_t automatic=(uint8_t)(test==119);
    const int32_t z=test==122 ? 0 : -44000;
    const int32_t yaw=test==122 ? 0 : 2000;
    const int32_t reach=test==122 ? 0 : (test==123 ? -25000 : -12000);
    uint32_t id=2U,elapsed,moves_before;

    CHECK(home(),1170);
#if ARM_VISION_TEST_MODE
    CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_OK,1171);
#else
    CHECK(station(work),1171);
#endif
    if(test==120) {
        CHECK(micro_command(id++,ARM_ALIGN_MICRO_MIN_Z_CDEG-900,0,-3000)==ROUTE_OK &&
              until(ARM_WORK_ALIGNED),1172);
    }
    CHECK(align_pick_command(id,2U,z,yaw,reach,0)==ROUTE_BAD_VALUE,1173);
    CHECK(align_pick_command(id,automatic,z,yaw,reach,id)==ROUTE_BAD_VALUE,1174);
#if !ARM_TRAY_ENABLED
    if(automatic) {
        CHECK(align_pick_command(id,automatic,z,yaw,reach,0)==ROUTE_BAD_STATE && !pwm_close_count,1175);
        return 0;
    }
#endif
    moves_before=move_count;
    CHECK(align_pick_command(id,automatic,z,yaw,reach,0)==ROUTE_OK &&
          arm_work_status.aligned_command_id==id,1176);
    CHECK(align_pick_command(id,automatic,z,yaw,reach,0)==ROUTE_OK,1177);
    if(test==120) {
        step(1);
        CHECK(ArmCAN_AxisBusy(ARM_Z) && !ArmCAN_AxisBusy(ARM_YAW) && !ArmCAN_AxisBusy(ARM_REACH),1178);
    } else if(test!=122 && test!=123) {
        for(elapsed=0U;elapsed<1000U && !three_axis_ticks;elapsed++) step(1);
        CHECK(three_axis_ticks && arm_work_status.state==ARM_WORK_ALIGNING && !pwm_close_count &&
              pwm_compare==ARM_CLAW_OPEN_COMPARE && move_count==moves_before+3U,1179);
        if(test==121) {
            drop_address=7U;drop_function=0x36;
            CHECK(until(ARM_WORK_FAULT),1180);
            CHECK(arm_work_status.fault==ARM_WORK_MOTOR && arm_work_status.active_axis==ARM_REACH &&
                  arm_motor_status[ARM_Z].state==ARM_MOTOR_STOPPED &&
                  arm_motor_status[ARM_YAW].state==ARM_MOTOR_STOPPED && !pwm_close_count,1181);
            CHECK(!moving[ARM_Z] && !moving[ARM_YAW] && !moving[ARM_REACH],1182);
            return 0;
        }
    }
    CHECK(until(automatic ? ARM_WORK_LIFTING : ARM_WORK_WAIT_GRIP),1183);
    CHECK(pwm_close_count==1U && pwm_compare==ARM_CLAW_CLOSED_COMPARE && !ArmCAN_Busy() &&
          ArmCAN_PositionWithinTolerance(ARM_Z,z) && ArmCAN_PositionWithinTolerance(ARM_YAW,yaw) &&
          ArmCAN_PositionWithinCustomTolerance(ARM_REACH,reach,ARM_ALIGN_REACH_TOLERANCE_CDEG),1184);
    if(test==120 || test==123) CHECK(!three_axis_ticks && !yaw_overlap_errors,1185);
    if(test==122) CHECK(move_count==moves_before,1186);
    if(test==118 || test==120 || test==122 || test==123) {
        CHECK(claw_command(work,id+1U,9,id)==ROUTE_OK && until(ARM_WORK_WAIT_VISION) &&
              pwm_compare==ARM_CLAW_OPEN_COMPARE && ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG),
              1187);
        CHECK(!report_bytes[30] && !stop_count,1188);
        return 0;
    }
    moves_before=move_count;
    if(!automatic) CHECK(claw_command(work,id+1U,4,id)==ROUTE_OK,1189);
    step(ARM_CLAW_CLOSE_MS-1U);
    CHECK(move_count==moves_before && arm_work_status.state==ARM_WORK_LIFTING,1190);
    CHECK(until(ARM_WORK_PICKED) && ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG),1191);
#if ARM_TRAY_ENABLED
    CHECK(report_bytes[30]==1U && !tray_yaw_overlap_errors && !tray_timing_errors,1192);
    if(automatic) {
        CHECK(align_pick_command(id,automatic,z,yaw,reach,0)==ROUTE_OK,1193);
        step(ARM_CLAW_CLOSE_MS);
        CHECK(arm_work_status.state==ARM_WORK_PICKED && report_bytes[30]==1U && pwm_close_count==1U,1194);
    }
#endif
    return 0;
}

static int claw_case(uint32_t test)
{
    const uint16_t work = (test==86) ? ROUTE_WORK_PROCESSING_1 :
        ((test==85) ? ROUTE_WORK_MATERIAL_2 : ROUTE_WORK_MATERIAL_1);
    uint32_t moves_before_lift, commands_before_pick;

    CHECK(pwm_compare==ARM_CLAW_OPEN_COMPARE && !pwm_bad_channel,830);
    CHECK(home(),831);
#if ARM_VISION_TEST_MODE
    CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_OK,832);
#else
    CHECK(station(work),832);
#endif
    CHECK(claw_command(work,2,2,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),833);
    if (test >= 88) {
        /* Inject the Z feedback returned just before PICK, at the upper limit. */
        int32_t feedback = arm_motor_config[ARM_Z].max_cdeg + 1;
        if (test == 89) feedback += arm_motor_config[ARM_Z].tolerance_cdeg;
        if (test == 90) feedback = arm_motor_config[ARM_Z].max_cdeg + arm_motor_config[ARM_Z].tolerance_cdeg;
        arm_motor_status[ARM_Z].position_cdeg = feedback;
    }
    if (test == 89) {
        commands_before_pick = tx_count;
        CHECK(claw_command(work,3,3,2)==ROUTE_BAD_VALUE,848);
        step(250);
        CHECK(tx_count==commands_before_pick && pwm_compare==ARM_CLAW_OPEN_COMPARE,849);
        CHECK(arm_work_status.state==ARM_WORK_ALIGNED && arm_work_status.command_id==2,850);
        return 0;
    }

    CHECK(claw_command(work,3,3,2)==ROUTE_OK,834);
    if (test >= 88) {
        CHECK(arm_work_status.target_cdeg[ARM_Z] == ARM_Z_MAX_CDEG +
            ARM_Z_DOWN_SIGN * ARM_PICK_DROP_CDEG,851);
    }
    CHECK(claw_command(work,4,4,2)==ROUTE_BAD_STATE,835);
    step(250);
    CHECK(pwm_compare==ARM_CLAW_OPEN_COMPARE && !pwm_close_count,836);
    CHECK(until(ARM_WORK_WAIT_GRIP),837);
    if (test==86) {
        CHECK(pwm_compare==ARM_CLAW_OPEN_COMPARE && !pwm_close_count,838);
        return 0;
    }
    CHECK(pwm_compare==ARM_CLAW_CLOSED_COMPARE && pwm_close_count==1,839);
    CHECK(claw_command(work,3,3,2)==ROUTE_OK && pwm_close_count==1,840);
    if (test==87) {
        Route_Stop();
        CHECK(pwm_compare==ARM_CLAW_OPEN_COMPARE && arm_work_status.state==ARM_WORK_STOPPED,841);
        return 0;
    }

    moves_before_lift=move_count;
    CHECK(claw_command(work,4,4,2)==ROUTE_OK,842);
    if (test >= 88) CHECK(arm_work_status.target_cdeg[ARM_Z]==ARM_Z_MAX_CDEG,852);
    step(ARM_CLAW_CLOSE_MS-1U);
    CHECK(move_count==moves_before_lift && pwm_compare==ARM_CLAW_CLOSED_COMPARE,843);
    CHECK(until(ARM_WORK_PICKED),844);
    CHECK(pwm_compare==ARM_CLAW_CLOSED_COMPARE && pwm_close_count==1,845);
    CHECK(claw_command(work,5,test==85?2:5,0)==ROUTE_OK,846);
    CHECK(pwm_compare==ARM_CLAW_OPEN_COMPARE && !pwm_bad_channel,847);
    return 0;
}

static int micro_case(uint32_t test)
{
    uint32_t before,z_before,reach_before,yaw_before;int32_t z,yaw,reach;
    CHECK(home(),700);
#if ARM_VISION_TEST_MODE
    CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_OK && until(ARM_WORK_WAIT_VISION),701);
#else
    CHECK(station(102),701);
#endif
    if(test==77 || test==78 || test==79) {
        int32_t initial_z=test==77?-95000:-1000;
        int32_t initial_reach=test==78?-25000:-3000;
        CHECK(micro_command(10,initial_z,200,initial_reach)==ROUTE_OK && until(ARM_WORK_ALIGNED),702);
    }
    z=arm_motor_status[0].position_cdeg;yaw=arm_motor_status[1].position_cdeg;
    reach=arm_motor_status[2].position_cdeg;
    before=move_count;z_before=axis_moves[0];yaw_before=axis_moves[1];reach_before=axis_moves[2];
    if(test==70) { /* Both axes, at the output 1 degree / 4 mm limits. */
        CHECK(micro_command(11,z,yaw+300,reach-1273)==ROUTE_OK && until(ARM_WORK_ALIGNED),710);
        CHECK(move_count==before+2 && axis_moves[0]==z_before,711);
        CHECK(axis_moves[1]==yaw_before+1 && axis_moves[2]==reach_before+1,712);
        CHECK(arm_motor_status[2].position_cdeg>-1400,713);
    } else if(test==71 || test==72) {
        CHECK(micro_command(11,z,yaw+(test==71?200:0),reach-(test==72?600:0))==ROUTE_OK && until(ARM_WORK_ALIGNED),720);
        CHECK(move_count==before+1 && axis_moves[0]==z_before,721);
        CHECK(axis_moves[1]==yaw_before+(test==71) && axis_moves[2]==reach_before+(test==72),722);
    } else if(test==73) {
        CHECK(micro_command(11,z,yaw,reach)==ROUTE_OK && until(ARM_WORK_ALIGNED),730);
        CHECK(move_count==before && arm_work_status.aligned_command_id==11,731);
        CHECK(micro_command(11,z,yaw,reach)==ROUTE_OK && move_count==before,732);
    } else if(test==74 || test==77 || test==78) {
        uint32_t requests=tx_count, previous_state=arm_work_status.state;
        uint32_t previous_command=arm_work_status.command_id;
        int32_t turn=test==74?ARM_MATERIAL_ALIGN_YAW_STEP_CDEG+1:200;
        CHECK(micro_command(11,z,yaw+turn,reach-600)==ROUTE_BAD_VALUE,740);
        step(250);
        CHECK(tx_count==requests && move_count==before && arm_work_status.state==previous_state,741);
        CHECK(arm_work_status.command_id==previous_command && pwm_compare==ARM_CLAW_OPEN_COMPARE,742);
        if(test==74) {
            CHECK(micro_command(11,z,yaw+200,reach-600)==ROUTE_OK && until(ARM_WORK_ALIGNED),743);
            CHECK(move_count==before+2 && axis_moves[ARM_REACH]==reach_before+1,744);
        }
    } else if(test==75 || test==76) {
        int32_t target_z=z-(test==76?900:0);
        CHECK(micro_command(11,target_z,yaw+200,reach-8000)==ROUTE_OK && until(ARM_WORK_ALIGNED),750);
        CHECK(move_count==before+2+(test==76) && axis_moves[ARM_Z]==z_before+(test==76),751);
        CHECK(axis_moves[ARM_REACH]==reach_before+1 && axis_moves[ARM_YAW]==yaw_before+1,752);
        CHECK(ArmCAN_PositionWithinTolerance(ARM_REACH,reach-8000),753);
    } else if(test==79) { /* Negative yaw / forward reach correction also direct. */
        CHECK(micro_command(11,z,yaw-200,reach+600)==ROUTE_OK && until(ARM_WORK_ALIGNED),790);
        CHECK(move_count==before+2 && axis_moves[0]==z_before,791);
    } else if(test==80 || test==81) { /* Execution-time validation is independent of full clearance. */
        CHECK(micro_command(11,z,yaw+200,reach-600)==ROUTE_OK,800);
        if(test==80)arm_motor_status[0].position_cdeg=ARM_ALIGN_MICRO_MIN_Z_CDEG-1;
        else arm_motor_status[1].position_cdeg=yaw-500;
        step(1);
        CHECK(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_POSE,801);
        CHECK(move_count==before,802);return 0;
    } else if(test==82) {
        CHECK(micro_command(11,z,yaw+200,reach-600)==ROUTE_OK && until(ARM_WORK_ALIGNED),820);
        reach_before=axis_moves[ARM_REACH];
        reach=arm_motor_status[ARM_REACH].position_cdeg;
#if ARM_VISION_TEST_MODE
        CHECK(test_command(1,102,12,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),821);
#else
        CHECK(command(12,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),821);
#endif
#if CHASSIS_ROUTE_MODE
        CHECK(axis_moves[ARM_REACH]==reach_before+1U && ArmCAN_PositionWithinTolerance(ARM_REACH,0L),822);
        CHECK(arm_work_status.target_cdeg[ARM_REACH]==0L,828);
#else
        CHECK(axis_moves[ARM_REACH]==reach_before && arm_motor_status[ARM_REACH].position_cdeg==reach,822);
        CHECK(arm_work_status.target_cdeg[ARM_REACH]==reach,828);
#endif
        CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) &&
              ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG),823);
    } else if(test==83) {
        CHECK(micro_command(11,0,yaw,ARM_CLEAR_REACH_CDEG)==ROUTE_OK && until(ARM_WORK_ALIGNED),824);
        CHECK(move_count==before+1 && axis_moves[ARM_REACH]==reach_before+1,825);
        reach_before=axis_moves[ARM_REACH];yaw_before=axis_moves[ARM_YAW];
        CHECK(micro_command(12,0,yaw+ARM_MATERIAL_ALIGN_YAW_STEP_CDEG+600,-3000)==ROUTE_OK &&
              until(ARM_WORK_ALIGNED),826);
        CHECK(axis_moves[ARM_REACH]==reach_before+1 && axis_moves[ARM_YAW]==yaw_before+1,827);
    } else if(test==93) {
        CHECK(micro_command(10,ARM_ALIGN_MICRO_MIN_Z_CDEG-900,0,-3000)==ROUTE_OK && until(ARM_WORK_ALIGNED),828);
        z=arm_motor_status[ARM_Z].position_cdeg;
        z_before=axis_moves[ARM_Z];reach_before=axis_moves[ARM_REACH];yaw_before=axis_moves[ARM_YAW];
        CHECK(micro_command(11,z,0,-8000)==ROUTE_OK && until(ARM_WORK_ALIGNED),829);
        CHECK(axis_moves[ARM_Z]==z_before+2 && axis_moves[ARM_REACH]==reach_before+1 &&
              axis_moves[ARM_YAW]==yaw_before,8301);
        CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,z) && ArmCAN_PositionWithinTolerance(ARM_REACH,-8000),8302);
    } else if((test>=94 && test<=96) || (test>=103 && test<=105)) {
        const int32_t targets[6][2]={{1355,-7138},{1356,-7185},{1677,-6743},{2092,-9530},
            {13500,-9530},{-13500,-9530}};
        const int32_t *target=targets[test>=103?test-100U:test-94U];
        CHECK(micro_command(2,0,target[0],target[1])==ROUTE_OK,940);
        CHECK(until(ARM_WORK_ALIGNED) && arm_work_status.aligned_command_id==2U,942);
        CHECK(yaw_reach_overlap_ticks>0U,941);
        CHECK(move_count==before+2 && axis_moves[ARM_Z]==z_before &&
              axis_moves[ARM_REACH]==reach_before+1 && axis_moves[ARM_YAW]==yaw_before+1,943);
        CHECK(ArmCAN_PositionWithinTolerance(ARM_REACH,target[1]) &&
              ArmCAN_PositionWithinTolerance(ARM_YAW,target[0]),944);
        if(test>=104) {
            before=move_count;
            CHECK(micro_command(3,0,-target[0],target[1])==ROUTE_BAD_VALUE,945);
            step(250);
            CHECK(move_count==before && arm_work_status.aligned_command_id==2U,946);
        }
    } else if(test==97) {
        CHECK(micro_command(2,-900,0,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),970);
        before=move_count;
        CHECK(micro_command(3,-900,1355,-7138)==ROUTE_BAD_VALUE,971);
        step(250);
        CHECK(move_count==before && arm_work_status.aligned_command_id==2U &&
              arm_work_status.state==ARM_WORK_ALIGNED,972);
    } else if(test==98) {
        uint32_t overlap_before;
        CHECK(micro_command(7,0,1695,-6777)==ROUTE_OK && until(ARM_WORK_ALIGNED),980);
        /* Reproduce the reported +1 cdeg top-height feedback after alignment. */
        pos[ARM_Z]=target[ARM_Z]=arm_motor_status[ARM_Z].origin_counts+2;
        arm_motor_status[ARM_Z].position_counts=pos[ARM_Z];
        arm_motor_status[ARM_Z].position_cdeg=1;
        before=move_count;
        overlap_before=yaw_reach_overlap_ticks;
        CHECK(micro_command(8,0,2952,-9246)==ROUTE_OK,981);
        CHECK(until(ARM_WORK_ALIGNED) && arm_work_status.aligned_command_id==8U,983);
        CHECK(yaw_reach_overlap_ticks>overlap_before,982);
        CHECK(move_count==before+2 && ArmCAN_PositionWithinTolerance(ARM_REACH,-9246) &&
              ArmCAN_PositionWithinTolerance(ARM_YAW,2952),984);
        CHECK(micro_command(9,0,ARM_MATERIAL_ALIGN_YAW_LIMIT_CDEG+1,-10000)==ROUTE_BAD_VALUE,985);
        step(250);
        CHECK(move_count==before+2 && arm_work_status.aligned_command_id==8U,986);
    } else if(test==108 || test==109) {
        const int32_t edge=test==108 ? ARM_REACH_MAX_CDEG : ARM_ALIGN_MICRO_MIN_REACH_CDEG;
        const int32_t edge_counts=(int32_t)((int64_t)edge*65536/36000);
        const int32_t direction=test==108 ? 1 : -1;
        /* 51, 70, 90 and 95 cdeg, followed by one count outside the window. */
        const int32_t offsets[]={93,128,164,174,175};
        uint32_t i;
        CHECK(micro_command(2,0,0,edge)==ROUTE_OK && until(ARM_WORK_ALIGNED),1080);
        for(i=0U;i<5U;i++) {
            const int32_t feedback_counts=edge_counts+direction*offsets[i];
            const int32_t yaw_target=i%2U ? 0 : 200;
            pos[ARM_REACH]=target[ARM_REACH]=arm_motor_status[ARM_REACH].origin_counts+feedback_counts;
            arm_motor_status[ARM_REACH].position_counts=pos[ARM_REACH];
            arm_motor_status[ARM_REACH].position_cdeg=(int32_t)((int64_t)feedback_counts*36000/65536);
            if(i==4U) {
                CHECK(micro_command(3U+i,0,yaw_target,edge)==ROUTE_BAD_VALUE,1081);
            } else {
                CHECK(micro_command(3U+i,0,yaw_target,edge)==ROUTE_OK,1082);
                CHECK(until(ARM_WORK_ALIGNED) &&
                      arm_work_status.aligned_command_id==3U+i,1083);
            }
        }
        CHECK(axis_moves[ARM_YAW]==yaw_before+4U,1084);
    }
    CHECK(arm_work_status.fault==ARM_WORK_NO_FAULT,799);return 0;
}
static int clearance_after_pick(uint32_t test)
{
    const uint16_t work=ROUTE_WORK_PROCESSING_1;
    uint32_t yaw_moves, elapsed;

    CHECK(home(),910);
#if ARM_VISION_TEST_MODE
    CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_OK,911);
    CHECK(test_command(1,work,2,2,0,900,-3000,0)==ROUTE_OK,912);
#else
    CHECK(station(work),911);
    CHECK(command(2,2,0,900,-3000,0)==ROUTE_OK,912);
#endif
    CHECK(until(ARM_WORK_ALIGNED),912);
    CHECK(claw_command(work,3,3,2)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),913);
    CHECK(claw_command(work,4,4,2)==ROUTE_OK && until(ARM_WORK_PICKED),914);

    yaw_moves=axis_moves[ARM_YAW];
    reproduce_reach_clearance=1;
    drift_after_clearance=(uint8_t)(test==92);
    CHECK(claw_command(work,5,2,0)==ROUTE_OK,915);
    for(elapsed=0;elapsed<10000 && axis_moves[ARM_YAW]==yaw_moves &&
        arm_work_status.state!=ARM_WORK_FAULT;elapsed++) step(1);
    if(test==92) {
        CHECK(!drift_after_clearance && arm_work_status.state==ARM_WORK_FAULT,916);
        CHECK(arm_work_status.fault==ARM_WORK_POSE && arm_work_status.active_axis==ARM_YAW,917);
        CHECK(axis_moves[ARM_YAW]==yaw_moves,918);
    } else {
        CHECK(axis_moves[ARM_YAW]==yaw_moves+1 && !yaw_clearance_violations,919);
        CHECK(arm_motor_status[ARM_REACH].position_cdeg==-19152,920);
        CHECK(until(ARM_WORK_ALIGNED),921);
    }
    return 0;
}

#if ARM_TRAY_ENABLED
static uint8_t open_tray_station(uint32_t session,uint16_t work)
{
#if ARM_VISION_TEST_MODE
    return test_command(session,work,1,6,0,0,0,0)==ROUTE_OK;
#else
    (void)session;
    return station(work);
#endif
}
static RouteResult_t tray_command(uint32_t id,uint8_t opcode,uint8_t slot,int32_t z,int32_t yaw,int32_t reach,uint32_t ref)
{
    uint8_t i;
    for(i=0U;i<32U;i++)packet[i]=0U;
    put32(packet,arm_work_status.route_id);
    put16(packet+4,arm_work_status.point_index);
    put16(packet+6,arm_work_status.work_id);
    put32(packet+8,id);
    packet[12]=opcode;packet[13]=slot;
    put32(packet+16,(uint32_t)z);put32(packet+20,(uint32_t)yaw);put32(packet+24,(uint32_t)reach);put32(packet+28,ref);
    return Route_OnAuxCommand(0x31,packet,32);
}
static RouteResult_t tray_place_command(uint32_t id,uint8_t slot,int32_t z,int32_t yaw,int32_t reach)
{
    return tray_command(id,7U,slot,z,yaw,reach,0U);
}
static uint8_t at_tray_place_end(uint16_t work,uint8_t remaining)
{
    const int32_t park_z=remaining ? ARM_CLEAR_Z_CDEG : (processing_station(work) ?
        ARM_PROCESSING_PARK_Z_CDEG : ARM_CLEAR_Z_CDEG);
    const int32_t park_reach=ARM_CLEAR_REACH_CDEG;
    const int32_t park_yaw=ARM_TRANSPORT_YAW_CDEG;
    if(remaining) {
        return arm_work_status.target_cdeg[ARM_Z]==park_z &&
            ArmCAN_PositionWithinTolerance(ARM_Z,park_z) &&
            (arm_motor_status[ARM_REACH].position_cdeg<=park_reach ||
             ArmCAN_PositionWithinTolerance(ARM_REACH,park_reach));
    }
    return arm_work_status.target_cdeg[ARM_Z]==park_z &&
        arm_work_status.target_cdeg[ARM_YAW]==park_yaw &&
        arm_work_status.target_cdeg[ARM_REACH]==park_reach &&
        ArmCAN_PositionWithinTolerance(ARM_Z,park_z) &&
        ArmCAN_PositionWithinTolerance(ARM_YAW,park_yaw) &&
        ArmCAN_PositionWithinTolerance(ARM_REACH,park_reach);
}
static uint8_t close_tray_station(uint32_t id)
{
#if !ARM_VISION_TEST_MODE
    uint8_t axis;
    int32_t reach_counts;
#endif
    const uint32_t release_compare=pwm_compare;
    if(tray_command(id,5,0,0,0,0,0)!=ROUTE_OK || !until(ARM_WORK_READY_LEAVE) ||
       pwm_compare!=release_compare) return 0U;
#if !ARM_VISION_TEST_MODE
    for(axis=0U;axis<ARM_AXIS_COUNT;axis++) {
        if(arm_work_status.target_cdeg[axis] || !ArmCAN_PositionWithinTolerance(axis,0L)) return 0U;
    }
    reach_counts=arm_motor_status[ARM_REACH].position_counts;
    arm_motor_status[ARM_REACH].position_counts-=1000L;
    if(Route_CompleteWork(route_status.route_id,route_status.point_index,1U)!=ROUTE_BUSY) return 0U;
    arm_motor_status[ARM_REACH].position_counts=reach_counts;
    if(Route_CompleteWork(route_status.route_id,route_status.point_index,1U)!=ROUTE_OK) return 0U;
    step(1);
#endif
    return 1U;
}
static int fine_tune_arm_case(void)
{
    uint8_t phase;
    int32_t z_counts;
    CHECK(Route_CheckFineTune()==ROUTE_BAD_STATE,1300);
    CHECK(home() && Route_CheckFineTune()==ROUTE_OK,1301);
    CHECK(open_tray_station(1,ROUTE_WORK_MATERIAL_1) && Route_CheckFineTune()==ROUTE_OK,1302);
    phase=route_status.phase;
    route_status.phase=ROUTE_PHASE_FINE_TUNE;
    CHECK(claw_command(ROUTE_WORK_MATERIAL_1,2,2,0)==ROUTE_BUSY && !move_count,1303);
    route_status.phase=phase;
    z_counts=arm_motor_status[ARM_Z].position_counts;
    arm_motor_status[ARM_Z].position_counts=z_counts-1000;
    CHECK(Route_CheckFineTune()==ROUTE_BAD_STATE,1304);
    arm_motor_status[ARM_Z].position_counts=z_counts;
    CHECK(ArmCAN_Probe(ARM_Z) && Route_CheckFineTune()==ROUTE_BUSY,1305);
    return 0;
}
static int material_tray_reach_case(uint32_t test)
{
    const uint16_t work=test==130 ? ROUTE_WORK_MATERIAL_1 : ROUTE_WORK_MATERIAL_2;
    CHECK(home() && open_tray_station(1,work),1310);
    CHECK(tray_command(2,2,0,0,0,0,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),1311);
    CHECK(tray_command(3,3,0,0,0,0,2)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1312);
    /* Inject 103 counts (the logged 57 cdeg error) or an error beyond the new window. */
    material_tray_residual_counts=test==130 ? 103L : 200L;
    flags=3U;
    CHECK(tray_command(4,4,0,0,0,0,2)==ROUTE_OK,1313);
    if(test==130) {
        CHECK(until(ARM_WORK_PICKED) && report_bytes[30]==1U && load_release_at && !tray_timing_errors,1314);
    } else {
        CHECK(until(ARM_WORK_FAULT) && arm_work_status.active_axis==ARM_REACH &&
              arm_can_diag[ARM_REACH].fault_code==ARM_MOTOR_TIMEOUT,1315);
        CHECK(!report_bytes[30] && !load_release_at && pwm_compare==ARM_CLAW_CLOSED_COMPARE,1316);
    }
    return 0;
}
static int prefilled_tray_case(uint32_t test)
{
    const uint16_t work=test==126 ? ROUTE_WORK_PROCESSING_1 :
        (test==127 ? ROUTE_WORK_STORAGE_1 : ROUTE_WORK_STORAGE_2);
#if ARM_VISION_TEST_MODE
    const uint8_t processing_slots[]={2U,3U,1U};
    const int32_t processing_yaw[]={-586,14775,-14561};
    const int32_t processing_reach[]={-25990,-3181,667};
    const uint8_t count=(uint8_t)sizeof(processing_slots);
    uint8_t i;
    CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_BAD_STATE,1260);
    CHECK(home() && !report_bytes[30],1261);
    CHECK(open_tray_station(1,work) && !tray_pwm_writes &&
          arm_work_status.state==ARM_WORK_WAIT_VISION,1262);
    if(test==128) {
        CHECK(!report_bytes[30] && tray_place_command(2,1,0,0,0)==ROUTE_BAD_STATE,1263);
        return 0;
    }
    CHECK(report_bytes[30]==3U,1264);
    simulate_processing_z_ceiling=processing_station(work);
    CHECK(tray_place_command(2,1,ARM_Z_MAX_CDEG+1L,0,0)==ROUTE_BAD_VALUE,1270);
    CHECK(tray_place_command(2,1,-1000,0,ARM_REACH_MAX_CDEG+
          (processing_station(work) ? ARM_PROCESSING_PLACE_REACH_CLAMP_CDEG+1L : 667L))==ROUTE_BAD_VALUE,1276);
    for(i=0U;i<count;i++) {
        const uint8_t processing=processing_station(work);
        const uint8_t slot=processing ? processing_slots[i] : (uint8_t)(i+1U);
        const int32_t z=processing ? -127800 : -1000;
        const int32_t yaw=processing ? processing_yaw[i] : 600;
        const int32_t reach=processing ? processing_reach[i] : -3200;
        const uint8_t remaining=(uint8_t)(count-i-1U);
        CHECK(tray_place_command(i+2U,slot,z,yaw,reach)==ROUTE_OK,1265);
        if(remaining) CHECK(tray_place_command(i+3U,slot,-1000,600,-3200)==ROUTE_BAD_STATE,1273);
        CHECK(until(ARM_WORK_PLACED) && report_bytes[30]==remaining &&
              report_bytes[31]==slot,1265);
        CHECK(at_tray_place_end(work,remaining),1271);
        if(processing && !remaining) {
            CHECK(placed_reach[i]>=-60 && placed_reach[i]<=60 &&
                  placed_z[i]>=z-60 && placed_z[i]<=z+60 &&
                  placed_yaw[i]>=yaw-60 && placed_yaw[i]<=yaw+60,1274);
            CHECK(tray_place_command(i+2U,slot,z,yaw,reach)==ROUTE_OK && placements==3U,1275);
        }
        CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_OK &&
              arm_work_status.state==ARM_WORK_PLACED && report_bytes[30]==remaining,1266);
    }
    CHECK(!tray_timing_errors && processing_park_yaw_count==(processing_station(work)?1U:0U),1272);
    CHECK(tray_place_command(5,1,0,0,0)==ROUTE_BAD_STATE && placements==3U,1267);
#else
    CHECK(home() && open_tray_station(1,work) && !report_bytes[30],1268);
    CHECK(test_command(1,work,1,6,0,0,0,0)==ROUTE_BAD_STATE &&
          tray_place_command(2,1,0,0,0)==ROUTE_BAD_STATE && !report_bytes[30],1269);
#endif
    return 0;
}
static int tray_case(uint32_t test)
{
    const uint8_t early_departure=(uint8_t)(test==135 || test==136);
    const uint8_t parallel_reload=(uint8_t)(test==137);
    const uint8_t reload=(uint8_t)(test==100 || parallel_reload);
    const uint16_t destination=(test==101 || early_departure) ? ROUTE_WORK_STORAGE_2 : ROUTE_WORK_PROCESSING_1;
    const uint8_t test_load_timing=(uint8_t)(test==124 || test==125);
    const uint8_t slots[]={3U,1U,2U};
    const uint32_t compares[]={ARM_TRAY_FIRST_COMPARE,ARM_TRAY_SECOND_COMPARE,ARM_TRAY_THIRD_COMPARE};
    const uint32_t pickup_compares[]={
        (uint32_t)((int32_t)ARM_TRAY_FIRST_COMPARE+(int32_t)ARM_TRAY_PICK_COMPARE_OFFSET+
                   ARM_TRAY_FIRST_PICK_EXTRA_COMPARE),
        (uint32_t)((int32_t)ARM_TRAY_SECOND_COMPARE+(int32_t)ARM_TRAY_PICK_COMPARE_OFFSET+
                   ARM_TRAY_SECOND_PICK_EXTRA_COMPARE),
        ARM_TRAY_THIRD_COMPARE+ARM_TRAY_PICK_COMPARE_OFFSET
    };
    uint8_t i;
    uint32_t id=2U;

    CHECK(!tray_pwm_writes && home() && open_tray_station(1,ROUTE_WORK_MATERIAL_1),1000);
    if(test_load_timing) arm_motor_config[ARM_YAW].rpm=test==124 ? 150U : 40U;
    CHECK((report_bytes[28]&16) && !report_bytes[30] && !tray_pwm_writes,1001);
    CHECK(tray_place_command(id,1,0,0,0)==ROUTE_BAD_STATE,1002);
    CHECK(tray_command(id,2,0,0,ARM_TRAY_YAW_CDEG,0,0)==ROUTE_BAD_VALUE,1044);
    CHECK(tray_command(id,2,0,0,ARM_MATERIAL_ALIGN_YAW_STEP_CDEG+1,-8000,0)==ROUTE_BAD_VALUE,1047);
    step(250);
    CHECK(!move_count && !tray_pwm_writes && arm_work_status.state==ARM_WORK_WAIT_VISION,1048);
    for(i=0U;i<3U;i++,id+=3U) {
        uint32_t reach_moves_before=axis_moves[ARM_REACH];
        if(test_load_timing) CHECK(tray_command(id,2,0,0,1200,-4000,0)==ROUTE_OK,1003);
        else CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id,2,0)==ROUTE_OK,1003);
        CHECK(until(ARM_WORK_ALIGNED) && pwm_compare==ARM_CLAW_OPEN_COMPARE,1003);
        CHECK(axis_moves[ARM_REACH]==reach_moves_before+(i>0U || test_load_timing),1046);
        if(test==102) {
            arm_motor_config[ARM_YAW].max_cdeg=ARM_TRAY_YAW_CDEG-1;
            CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+1,3,id)==ROUTE_BAD_VALUE && !tray_pwm_writes,1004);
            arm_motor_config[ARM_YAW].max_cdeg=ARM_YAW_TRAVEL_MAX_CDEG;
        }
        CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+1,3,id)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1005);
        CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+2,4,id)==ROUTE_OK,1006);
        if(test==102) {
            CHECK(until(ARM_WORK_TRAY_LOADING),1007);
            Route_Stop();step(100);
            CHECK(arm_work_status.state==ARM_WORK_STOPPED && (report_bytes[28]&32) && !report_bytes[30],1008);
            CHECK(!tray_pwm_writes && pwm_compare==ARM_CLAW_CLOSED_COMPARE,1009);
            arm_work_debug.command=5;arm_work_debug.trigger++;step(1);
            CHECK(arm_work_debug.result==ROUTE_OK && !(report_bytes[28]&32) && pwm_compare==ARM_CLAW_OPEN_COMPARE,1010);
            return 0;
        }
        CHECK(until(ARM_WORK_PICKED) && report_bytes[30]==i+1 && pwm_compare==ARM_TRAY_CLAW_RELEASE_COMPARE,1011);
#if CHASSIS_ROUTE_MODE
        if(i==2U) {
            CHECK(arm_work_status.target_cdeg[ARM_REACH]==0L &&
                  ArmCAN_PositionWithinTolerance(ARM_REACH,0L),1052);
        }
#endif
        CHECK(tray_pwm_writes==i+1U && tray_pwm_starts==1U,1012);
        CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+2,4,id)==ROUTE_OK && report_bytes[30]==i+1,1013);
        if(test_load_timing) {
            CHECK((load_yaw_done_at-load_yaw_at<ARM_TRAY_SETTLE_MS)==(test==124) &&
                  load_reach_at>load_yaw_done_at && !tray_timing_errors,1240);
            CHECK(load_return_moves==1U && !tray_yaw_overlap_errors && linear_overlap_ticks>0U &&
                  ArmCAN_PositionWithinTolerance(ARM_Z,ARM_CLEAR_Z_CDEG) &&
                  ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRANSPORT_YAW_CDEG) &&
                  ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG),1241);
            return 0;
        }
        if((test==106 || test==107) && i==0U) {
            /* Second material after one tray load. Simulate 0.80/1.20 degrees of residual. */
            align_reach_feedback_counts=test==106 ? -12652 : -12576;
            flags=3U; /* Enabled and drive-reported target reached. */
            CHECK(tray_command(id+3U,2,0,0,0,ARM_REACH_MIN_CDEG-1,0)==ROUTE_BAD_VALUE,1060);
            CHECK(tray_command(id+3U,2,0,0,0,-7029,0)==ROUTE_OK,1061);
            if(test==106) {
                CHECK(until(ARM_WORK_ALIGNED) && arm_work_status.aligned_command_id==id+3U,1062);
                CHECK(arm_motor_status[ARM_REACH].position_cdeg==-6949 &&
                      !ArmCAN_PositionWithinTolerance(ARM_REACH,-7029),1063);
            } else {
                const volatile ArmCANDiag_t *diag=&arm_can_diag[ARM_REACH];
                uint16_t report_flags,expected_flags;
                CHECK(until(ARM_WORK_FAULT) && arm_work_status.fault==ARM_WORK_MOTOR &&
                      arm_work_status.active_axis==ARM_REACH,1070);
                /* The motion deadline can expire between polls or just after a reply. */
                CHECK(diag->fault_code==ARM_MOTOR_TIMEOUT && diag->fault_stage>=6U &&
                      diag->fault_stage<=9U && !diag->timeout_waiting && !diag->timeout_tx_active &&
                      diag->fault_speed_rpm==0,1071);
                report_flags=(uint16_t)(report_bytes[28]|((uint16_t)report_bytes[29]<<8));
                expected_flags=(uint16_t)((ARM_VISION_TEST_MODE ? 0x211CU : 0x2114U) |
                                         ((uint16_t)diag->fault_stage<<9));
                CHECK(report_flags==expected_flags,1072);
            }
            CHECK(report_bytes[30]==1U,1064);
            return 0;
        }
    }
    for(i=0U;i<3U;i++) CHECK(tray_pwm_log[i]==compares[i],1014);
    CHECK(align_pick_command(id,0,0,0,0,0)==ROUTE_BAD_STATE,1018);
    CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id,2,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),1015);
    CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+1,3,id)==ROUTE_BAD_STATE,1016);
    CHECK(close_tray_station(id+1),1017);
    CHECK(open_tray_station(2,destination) && report_bytes[30]==3U,1019);
    CHECK(tray_place_command(2,0,0,0,0)==ROUTE_BAD_VALUE,1020);
    CHECK(tray_place_command(2,1,0,ARM_TRAY_YAW_CDEG,0)==ROUTE_BAD_VALUE,1045);
    for(i=0U;i<3U;i++) {
        int32_t z=-1000*(int32_t)slots[i], yaw=2000*(int32_t)slots[i], reach=-3000*(int32_t)slots[i];
        const uint8_t clamp_reach=(uint8_t)(test==100 && i==2U);
        const int32_t expected_reach=clamp_reach ? ARM_REACH_MAX_CDEG : reach;
        const uint8_t clamp_z=(uint8_t)(i==0U && (test==100 || test==101));
        const int32_t expected_z=clamp_z ? ARM_WORK_PLACE_MIN_Z_CDEG : z;
        if(clamp_z) z=test==100 ? ARM_Z_MIN_CDEG-1L : -135000L;
        if(clamp_reach) reach=667;
        if(early_departure) {
            CHECK(tray_place_command(2U+i,(uint8_t)(0x80U|slots[i]),z,yaw,reach)==ROUTE_BAD_STATE,1510);
        }
        if(early_departure && i==2U) {
            route_has_return=1U;
            CHECK(tray_place_command(4U,(uint8_t)(0x80U|slots[i]),z,yaw,reach)==ROUTE_OK,1511);
            CHECK(Route_CompleteWork(99,2,1)==ROUTE_BUSY,1512);
            CHECK(until(ARM_WORK_PLACED) && report_bytes[30]==0U && tray_pwm_writes==6U,1513);
            CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,0L) &&
                  ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG) &&
                  ArmCAN_PositionWithinTolerance(ARM_YAW,yaw),1514);
            CHECK(Route_CompleteWork(99,2,1)==ROUTE_BUSY,1515);
            CHECK(tray_command(5U,5U,0,0,0,0,0)==ROUTE_OK &&
                  arm_work_status.state==ARM_WORK_READY_LEAVE && (report_bytes[28]&64U),1516);
            CHECK(Route_CompleteWork(99,2,1)==ROUTE_OK && Route_AuxIsBusy(),1517);
            if(test==136) {
                drop_address=6U;drop_function=0x36U;
                CHECK(until(ARM_WORK_FAULT) && route_status.state==ROUTE_STOPPED,1518);
                return 0;
            }
            CHECK(until(ARM_WORK_READY) && !Route_AuxIsBusy() && route_status.state==ROUTE_RUNNING,1519);
            CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,0L) && ArmCAN_PositionWithinTolerance(ARM_REACH,0L) &&
                  ArmCAN_PositionWithinTolerance(ARM_YAW,0L) && tray_pwm_writes==7U &&
                  tray_pwm_log[6]==ARM_TRAY_FIRST_COMPARE,1520);
            return 0;
        }
        CHECK(tray_place_command(2U+i,slots[i],z,yaw,reach)==ROUTE_OK && until(ARM_WORK_PLACED),1022);
        CHECK(at_tray_place_end(destination,(uint8_t)(2U-i)),1051);
        CHECK(report_bytes[30]==2U-i && report_bytes[31]==slots[i],1023);
        CHECK(tray_pick_index[i]==pickup_compares[i] && placements==i+1U,1024);
        CHECK(placed_z[i]>=expected_z-60 && placed_z[i]<=expected_z+60 && placed_yaw[i]>=yaw-60 && placed_yaw[i]<=yaw+60 &&
              placed_reach[i]>=expected_reach-60 && placed_reach[i]<=expected_reach+60,1025);
        CHECK(tray_place_command(2U+i,slots[i],z,yaw,reach)==ROUTE_OK && placements==i+1U,1026);
        if(i<2U) CHECK(tray_place_command(3U+i,slots[i],z,yaw,reach)==ROUTE_CONFLICT,1027);
    }
    CHECK(tray_pwm_writes==7U && tray_pwm_log[6]==ARM_TRAY_FIRST_COMPARE,1028);
    CHECK(tray_place_command(5,1,0,0,0)==ROUTE_BAD_STATE,1029);
    if(reload) {
        CHECK(tray_command(5U,5,0,0,0,0,0)==ROUTE_BAD_STATE,1031);
        for(i=0U,id=5U;i<3U;i++,id+=3U) {
            const int32_t target_reach=i==1U ? -35000L : -23000L;
            const int32_t align_reach=parallel_reload ? arm_work_status.target_cdeg[ARM_REACH] : target_reach;
            const uint32_t overlap_before=linear_overlap_ticks;
            CHECK(tray_command(id,2,0,0,0,align_reach,0)==ROUTE_OK &&
                  until(ARM_WORK_ALIGNED) && pwm_compare==ARM_CLAW_OPEN_COMPARE,1032);
            CHECK(tray_command(id+1,8,slots[(i+1U)%3U],-9000,0,0,id)==ROUTE_CONFLICT,1033);
            CHECK(tray_command(id+1,8,slots[i],0,0,0,id)==ROUTE_BAD_VALUE,1034);
            CHECK(tray_command(id+1,8,(uint8_t)(slots[i]|(parallel_reload ? 0x80U : 0U)),-127800,0,
                  parallel_reload ? target_reach : 0L,id)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1035);
            CHECK(pwm_compare==ARM_CLAW_CLOSED_COMPARE && ArmCAN_PositionWithinTolerance(ARM_REACH,target_reach),1036);
            if(parallel_reload && align_reach!=target_reach) CHECK(linear_overlap_ticks>overlap_before,1521);
            CHECK(tray_command(id+2,4,0,0,0,0,id)==ROUTE_OK && until(ARM_WORK_PICKED),1037);
            CHECK(report_bytes[30]==i+1 && pwm_compare==ARM_TRAY_CLAW_RELEASE_COMPARE,1038);
        }
        CHECK(load_early_retracts==2U && load_clear_extensions==1U,1053);
        CHECK(close_tray_station(id) && open_tray_station(3,ROUTE_WORK_STORAGE_1),1039);
        for(i=0U;i<3U;i++) {
            CHECK(tray_place_command(2U+i,slots[i],-7000,3000,-5000)==ROUTE_OK && until(ARM_WORK_PLACED),1040);
            CHECK(tray_pick_index[3U+i]==pickup_compares[i] && report_bytes[30]==2U-i,1041);
        }
        CHECK(close_tray_station(5),1042);
    } else CHECK(close_tray_station(5),1043);
    CHECK(!tray_timing_errors && !pwm_bad_channel && !yaw_clearance_violations && !tray_yaw_overlap_errors,1030);
    CHECK(pick_open_count==tray_picks && pick_lower_count==tray_picks && pick_sweep_overlap_ticks>0U,1049);
    CHECK(unload_sweep_ticks>0U && preindex_count==(reload ? 4U : 2U),1050);
    return 0;
}
static int auto_departure_case(void)
{
    const uint8_t slots[]={3U,1U,2U};
    uint8_t i;
    uint32_t id=2U;
    CHECK(home() && open_tray_station(1,ROUTE_WORK_MATERIAL_1),1600);
    route_status.point_count=20U;
    for(i=0U;i<3U;i++,id+=3U) {
        CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id,2,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),1601);
        CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+1U,3,id)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1602);
        CHECK(claw_command(ROUTE_WORK_MATERIAL_1,id+2U,4,id)==ROUTE_OK && until(ARM_WORK_PICKED),1603);
    }
    /* Material 3rd item stays retracted over tray until FINISH departs in background. */
    CHECK(ArmCAN_PositionWithinTolerance(ARM_YAW,ARM_TRAY_YAW_CDEG),1604);
    CHECK(tray_command(id,5U,0,0,0,0,0)==ROUTE_OK &&
          arm_work_status.state==ARM_WORK_READY_LEAVE && (report_bytes[28]&64U),1605);
    CHECK(Route_CompleteWork(99,2,1)==ROUTE_OK && Route_AuxIsBusy(),1606);
    CHECK(until(ARM_WORK_READY) && !Route_AuxIsBusy() &&
          ArmCAN_PositionWithinTolerance(ARM_Z,0L) &&
          ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
          ArmCAN_PositionWithinTolerance(ARM_REACH,0L),1607);

    /* Storage 3rd item departs automatically WITHOUT 0x80 overlap bit. */
    CHECK(open_tray_station(2,ROUTE_WORK_STORAGE_2),1608);
    route_status.point_count=20U;
    {
        const uint32_t overlap_before=linear_overlap_ticks;
        for(i=0U;i<3U;i++) {
            CHECK(tray_place_command(2U+i,slots[i],-120000L,2000*(int32_t)slots[i],-3000*(int32_t)slots[i])==ROUTE_OK &&
                  until(ARM_WORK_PLACED),1609);
        }
        CHECK(linear_overlap_ticks>overlap_before,1610);
    }
    CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,0L) &&
          ArmCAN_PositionWithinTolerance(ARM_REACH,ARM_CLEAR_REACH_CDEG) &&
          !ArmCAN_PositionWithinTolerance(ARM_YAW,0L),1611);
    CHECK(tray_command(5U,5U,0,0,0,0,0)==ROUTE_OK &&
          arm_work_status.state==ARM_WORK_READY_LEAVE && (report_bytes[28]&64U),1612);
    CHECK(Route_CompleteWork(99,2,1)==ROUTE_OK && Route_AuxIsBusy(),1613);
    CHECK(until(ARM_WORK_READY) && !Route_AuxIsBusy() &&
          ArmCAN_PositionWithinTolerance(ARM_Z,0L) &&
          ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
          ArmCAN_PositionWithinTolerance(ARM_REACH,0L) &&
          tray_pwm_log[tray_pwm_writes-1U]==ARM_TRAY_FIRST_COMPARE,1614);
    CHECK(!tray_timing_errors && !yaw_clearance_violations && !tray_yaw_overlap_errors,1615);
    return 0;
}
#endif

#if CHASSIS_ARM_COMBINED_TEST_MODE
static RouteResult_t trim_command(uint8_t op,uint32_t id,int32_t dx)
{
    uint8_t data[17]={0};
    put32(data,chassis_trim_status.session_id);
    put32(data+4,id);
    data[8]=op;
    put32(data+9,(uint32_t)dx);
    return ChassisTrim_Command(data,sizeof(data),1U);
}
static void combined_key1(void)
{
    key_levels[1]=0U;step(40);
    key_levels[1]=1U;step(40);
}
static int combined_case(uint32_t test)
{
    uint8_t count;
    uint32_t id=2U;
    ChassisTrim_Init();
    CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BAD_STATE,1320);
    combined_key1();
    CHECK(until(ARM_WORK_READY) && chassis_trim_status.state==TRIM_WAIT_VISION &&
          chassis_trim_status.session_id==1U && !area_signals && !move_count,1321);
    CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BUSY,1322);
    CHECK(trim_command(1,1,12)==ROUTE_OK,1323);
    step(10);
    CHECK(Chassis_IsBusy() && trim_command(2,2,0)==ROUTE_BUSY && !move_count,1324);
    if(test==134) {
        step(2100);
        CHECK(chassis_trim_status.state==TRIM_FAULT && chassis_trim_status.reason==TRIM_REASON_WATCHDOG &&
              !Chassis_IsBusy(),1340);
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BAD_STATE,1341);
        return 0;
    }
    chassis_motion.state=CHASSIS_DONE;step(10);
    CHECK(chassis_trim_status.state==TRIM_SETTLED && trim_command(2,2,0)==ROUTE_OK,1325);
    if(test==133) {
        key_levels[0]=0U;step(1);
        CHECK(chassis_trim_status.state==TRIM_FAULT && chassis_trim_status.reason==TRIM_REASON_STOP,1330);
        CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BAD_STATE,1331);
        return 0;
    }
    CHECK(test_command(1,103,1,6,0,0,0,0)==ROUTE_BAD_VALUE,1326);
    CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_OK && arm_work_status.state==ARM_WORK_WAIT_VISION,1327);
    CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_OK,1328);
    combined_key1();
    CHECK(chassis_trim_status.session_id==1U && trim_command(1,3,10)==ROUTE_BAD_STATE,1329);
#if ARM_TRAY_ENABLED
    for(count=0U;count<3U;count++,id+=3U) {
        CHECK(test_command(1,102,id,2,0,0,0,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),1350);
        CHECK(test_command(1,102,id+1U,3,0,0,0,id)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),1351);
        CHECK(test_command(1,102,id+2U,4,0,0,0,id)==ROUTE_OK && until(ARM_WORK_PICKED),1352);
        CHECK(report_bytes[30]==count+1U,1353);
    }
#else
    (void)count;
#endif
    CHECK(test_command(1,102,id,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),1354);
    CHECK(ArmCAN_PositionWithinTolerance(ARM_Z,0L) && ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
          ArmCAN_PositionWithinTolerance(ARM_REACH,0L),1355);
    CHECK(test_command(2,102,1,6,0,0,0,0)==ROUTE_BAD_STATE,1356);
    return 0;
}
#endif

int run_case(uint32_t test)
{
    uint8_t i;uint32_t before;
    CHECK(ArmWork_Init()==HAL_OK,1);RouteKeys_Init();
    for(i=0;i<3;i++){pos[i]=1000*(i+1);target[i]=pos[i];}
#if CHASSIS_ARM_COMBINED_TEST_MODE
    if(test>=132 && test<=134) return combined_case(test);
#endif
    if(test>=110 && test<=112) return grip_abort_case(test);
    if(test>=113 && test<=116) return parallel_work_case(test);
    if(test>=117 && test<=123) return align_pick_case(test);
    if((test>=103 && test<=105) || test==108 || test==109) return micro_case(test);
    if(test==99) {
        uint16_t report_flags;
        uint32_t zero_started;
        reply_delay_ms=1U;
        drop_address=7U;drop_function=0xF3;
        key_levels[1]=0;step(100);
        key_levels[1]=1;
        CHECK(until(ARM_WORK_ZEROING),989);
        zero_started=arm_work_status.tick;
        step(250);
        CHECK(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_MOTOR &&
              arm_work_status.active_axis==ARM_REACH,990);
        CHECK(!area_signals && !move_count && arm_can_diag[ARM_REACH].fault_function==0xF3,991);
        report_flags=(uint16_t)(report_bytes[28]|((uint16_t)report_bytes[29]<<8));
        CHECK(((report_flags>>6)&7U)==ARM_MOTOR_TIMEOUT && ((report_flags>>9)&15U)==1U,992);
        CHECK((report_flags>>13)==0U && !(report_flags&1U) && !report_bytes[30],993);
        CHECK(arm_work_status.tick-zero_started==90U,994);
        return 0;
    }
#if ARM_TRAY_ENABLED
    if(test==138) return auto_departure_case();
    if(test==129) return fine_tune_arm_case();
    if(test==130 || test==131) return material_tray_reach_case(test);
    if(test>=126 && test<=128) return prefilled_tray_case(test);
    if(test>=100) return tray_case(test);
#endif
    if(test==91 || test==92) return clearance_after_pick(test);
    if(test>=93 && test<=98) return micro_case(test);
    if(test>=84) return claw_case(test);
    if(test>=70) return micro_case(test);
    if(test>=50) return test_standalone(test);
    if(test==42) {CHECK(test_command(1,102,1,6,0,0,0,0)==ROUTE_BAD_STATE,420);return 0;}
    if(test>=36 && test<=41) {
        if(test==38) {
            CHECK(home(),380);
            arm_work_debug.command=2;arm_work_debug.axis=2;arm_work_debug.target_cdeg=-3183;
            arm_work_debug.trigger++;step(1);CHECK(until(ARM_WORK_DEBUG_HOLD),381);
            for(i=0;i<3;i++){pos[i]+=1234;target[i]=pos[i];}
        }
        if(test==39)drop_function=0x36;
        key_levels[test==37?0:1]=0;step(100);
        CHECK(!area_signals && !route_keys_debug.pose_preparing,360);
        if(test!=38)CHECK(!tx_count,361);
        key_levels[0]=key_levels[1]=1;step(35);
        if(test==40) {key_levels[0]=0;step(100);key_levels[0]=1;step(500);
            CHECK(!area_signals && !route_keys_debug.pending_area,400);
            CHECK(arm_work_status.state==ARM_WORK_STOPPED && !arm_motor_status[0].homed,401);return 0;}
        step(600);
        if(test==39) {CHECK(!area_signals && arm_work_status.state==ARM_WORK_FAULT,390);
            CHECK(route_keys_debug.pose_result==ROUTE_BAD_STATE && !route_keys_debug.pending_area,391);return 0;}
        CHECK(area_signals==1 && selected_area==(test==37?2U:1U),362);
        CHECK(arm_work_status.state==ARM_WORK_READY && !motion_inhibit,363);
        for(i=0;i<3;i++)CHECK(arm_motor_status[i].homed && arm_motor_status[i].origin_counts==pos[i],364);
        CHECK(!route_keys_debug.pending_area && !route_keys_debug.pose_preparing,365);
        if(test!=38)CHECK(!move_count,366);
        if(test==41) {
            for(i=0;i<3;i++){pos[i]+=567;target[i]=pos[i];}
            key_levels[1]=0;step(100);CHECK(area_signals==1,410);
            key_levels[1]=1;step(600);CHECK(area_signals==2,411);
            for(i=0;i<3;i++)CHECK(arm_motor_status[i].origin_counts==pos[i],412);
        }
        return 0;
    }
    if(test==1){step(500);CHECK(!tx_count && arm_work_status.state==ARM_WORK_NEED_ORIGIN,10);CHECK(Route_CheckStart()==ROUTE_BAD_STATE,11);return 0;}
    if(test==2){CHECK(home(),20);CHECK(!move_count && Route_CheckStart()==ROUTE_OK,21);CHECK(!arm_motor_status[0].position_cdeg && arm_motor_status[2].homed,22);return 0;}
    if(test==19) {
        arm_work_debug.command=2;arm_work_debug.axis=0;arm_work_debug.target_cdeg=900;arm_work_debug.trigger++;
        step(1);CHECK(arm_work_debug.result==ROUTE_BAD_STATE && !move_count,190);return 0;
    }
    if(test==28 || test==29 || test==30) {
        if(test==28) {drop_function=0xF3;CHECK(command(1,1,0,0,0,0)==ROUTE_OK,280);step(500);CHECK(arm_work_status.state==ARM_WORK_FAULT,281);drop_function=0;}
        if(test==29) route_status.state=ROUTE_RUNNING;
        arm_work_debug.command=4;arm_work_debug.axis=test==30?3:1;arm_work_debug.trigger++;
        before=tx_count;step(100);
        if(test==29 || test==30) {CHECK(arm_work_debug.result==(test==29?ROUTE_BUSY:ROUTE_BAD_VALUE) && tx_count==before,290);return 0;}
        CHECK(arm_work_debug.result==ROUTE_OK && arm_motor_status[1].state==ARM_MOTOR_DONE,282);
        CHECK(tx_count==before+1 && !move_count && !arm_motor_status[1].homed,283);
        CHECK(arm_work_status.state==ARM_WORK_FAULT && Route_CheckStart()==ROUTE_BAD_STATE,284);return 0;
    }
    CHECK(home(),2);
    if(test==33) {
        /* Start below yaw height and near the rear end: debug yaw must first
         * lift and advance to the 60 mm clearance, then turn, holding there. */
        pos[0]=arm_motor_status[0].origin_counts+(int32_t)(-108000LL*65536/36000);
        pos[2]=arm_motor_status[2].origin_counts+(int32_t)(-38000LL*65536/36000);
        target[0]=pos[0];target[2]=pos[2];
        arm_work_debug.command=2;arm_work_debug.axis=1;arm_work_debug.target_cdeg=1500;
        arm_work_debug.trigger++;step(1);CHECK(arm_work_debug.result==ROUTE_OK,330);
        CHECK(until(ARM_WORK_DEBUG_HOLD),331);
        CHECK(!yaw_clearance_violations && move_count==3,332);
        CHECK(arm_motor_status[0].position_cdeg>=-50 && arm_motor_status[0].position_cdeg<=0,333);
        CHECK(arm_motor_status[2].position_cdeg>ARM_CLEAR_REACH_CDEG-50 &&
            arm_motor_status[2].position_cdeg<ARM_CLEAR_REACH_CDEG+50,334);
        CHECK(arm_motor_status[1].position_cdeg>1450 && arm_motor_status[1].position_cdeg<1550,335);return 0;
    }
    if(test==34) {
        CHECK(station(103) && command(10,2,-1000,2000,-3000,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),340);
        CHECK(!yaw_clearance_violations,341);
        before=move_count;
        CHECK(command(11,5,0,0,0,0)==ROUTE_BAD_VALUE,342);
        step(100);
        CHECK(move_count==before && arm_work_status.state==ARM_WORK_ALIGNED,343);
        CHECK(command(11,2,-1000,2000,ARM_CLEAR_REACH_CDEG,0)==ROUTE_OK &&
              until(ARM_WORK_ALIGNED),344);
        before=axis_moves[ARM_REACH];
        CHECK(command(12,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),345);
        CHECK(axis_moves[ARM_REACH]==before+1U && !yaw_clearance_violations &&
              ArmCAN_PositionWithinTolerance(ARM_Z,0L) &&
              ArmCAN_PositionWithinTolerance(ARM_YAW,0L) &&
              ArmCAN_PositionWithinTolerance(ARM_REACH,0L),346);
        return 0;
    }
    if(test==35) {
        /* Force inconsistent feedback after the clearance steps. No yaw FD
         * may be sent; the workflow must report pose fault instead. */
        arm_work_debug.command=2;arm_work_debug.axis=1;arm_work_debug.target_cdeg=1500;
        arm_work_debug.trigger++;step(1);
        for(before=0;before<30000;before++) {
            if(move_count==2)break;
            step(1);
        }
        CHECK(before<30000,350);
        arm_motor_status[0].position_cdeg=ARM_YAW_MIN_Z_CDEG-1;step(10000);
        CHECK(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_POSE,351);
        CHECK(move_count==2 && !yaw_clearance_violations,352);return 0;
    }
    if(test==32) {
        arm_work_debug.command=2;arm_work_debug.axis=0;
        arm_work_debug.target_cdeg=ARM_Z_MIN_CDEG-1;arm_work_debug.trigger++;
        step(1);CHECK(arm_work_debug.result==ROUTE_BAD_VALUE && !move_count,320);
        arm_work_debug.axis=2;arm_work_debug.target_cdeg=ARM_REACH_MIN_CDEG-1;arm_work_debug.trigger++;
        step(1);CHECK(arm_work_debug.result==ROUTE_BAD_VALUE && !move_count,321);
        CHECK(station(102),322);before=move_count;
        CHECK(command(10,2,ARM_Z_MIN_CDEG-1,0,0,0)==ROUTE_BAD_VALUE,323);
        CHECK(command(10,2,0,0,ARM_REACH_MIN_CDEG-1,0)==ROUTE_BAD_VALUE,324);
        step(20);CHECK(move_count==before,325);return 0;
    }
    if(test==31) {
        arm_work_debug.command=2;arm_work_debug.axis=0;arm_work_debug.target_cdeg=900;arm_work_debug.trigger++;
        step(1);CHECK(arm_work_debug.result==ROUTE_BAD_VALUE && !move_count,310);
        arm_work_debug.axis=2;arm_work_debug.target_cdeg=318;arm_work_debug.trigger++;
        step(1);CHECK(arm_work_debug.result==ROUTE_BAD_VALUE && !move_count,311);
        CHECK(station(102),312);before=move_count;
        CHECK(command(10,2,900,0,0,0)==ROUTE_BAD_VALUE,313);
        CHECK(command(10,2,0,0,318,0)==ROUTE_BAD_VALUE,314);
        step(20);CHECK(move_count==before,315);return 0;
    }
    if(test>=20 && test<=27) {
        arm_work_debug.command=2;arm_work_debug.axis=2;arm_work_debug.target_cdeg=-3183;
        if(test==20)arm_work_debug.axis=3;
        if(test==21)arm_work_debug.target_cdeg=ARM_REACH_MAX_CDEG+1;
        if(test==22)route_status.state=ROUTE_RUNNING;
        arm_work_debug.trigger++;step(1);
        if(test==20 || test==21) {CHECK(arm_work_debug.result==ROUTE_BAD_VALUE && !move_count,200);return 0;}
        if(test==22) {CHECK(arm_work_debug.result==ROUTE_BUSY && !move_count,220);return 0;}
        CHECK(arm_work_debug.result==ROUTE_OK,201);
        if(test==23) {step(20);arm_work_debug.command=0;arm_work_debug.trigger++;step(300);CHECK(arm_work_status.state==ARM_WORK_STOPPED && !moving[2] && !arm_motor_status[2].homed,230);return 0;}
        if(test==24) {drop_function=0x36;step(500);CHECK(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_MOTOR,240);return 0;}
        if(test==25) {arm_work_debug.command=2;arm_work_debug.target_cdeg=-6366;arm_work_debug.trigger++;step(1);CHECK(arm_work_debug.result==ROUTE_BUSY,250);CHECK(until(ARM_WORK_DEBUG_HOLD),251);CHECK(arm_motor_status[2].position_cdeg< -3100,252);return 0;}
        CHECK(until(ARM_WORK_DEBUG_HOLD),202);
        CHECK(Route_CheckStart()==ROUTE_BAD_STATE && move_count==1,203);
        CHECK(arm_motor_status[2].position_cdeg< -3100 && arm_motor_status[2].position_cdeg> -3250,204);
        CHECK(!arm_motor_status[0].position_cdeg && !arm_motor_status[1].position_cdeg,205);
        before=move_count;step(300);CHECK(before==move_count,206);
        if(test==26) {
            arm_work_debug.target_cdeg=-6366;arm_work_debug.trigger++;step(1);CHECK(until(ARM_WORK_DEBUG_HOLD),260);
            CHECK(arm_motor_status[2].position_cdeg< -6300 && move_count==2,261);return 0;
        }
        arm_work_debug.command=3;arm_work_debug.trigger++;step(1);CHECK(until(ARM_WORK_READY),270);
        CHECK(arm_motor_status[2].position_cdeg>=-50 && arm_motor_status[2].position_cdeg<=50,271);
        CHECK(Route_CheckStart()==ROUTE_OK,272);return 0;
    }
    if(test==3){Route_OnWork(99,2,101);Route_OnWork(99,2,108);step(50);CHECK(!move_count && arm_work_status.state==ARM_WORK_READY,30);return 0;}
    if(test==4){CHECK(command(10,2,0,0,0,0)==ROUTE_BAD_STATE,40);CHECK(!move_count,41);return 0;}
    CHECK(station(102),3);
    if(test==5) {
        CHECK(command(10,3,0,0,0,10)==ROUTE_BAD_STATE,50);
        CHECK(command(10,2,0,ARM_YAW_MAX_CDEG+1,0,0)==ROUTE_BAD_VALUE,51);
#if !ARM_TRAY_ENABLED
        CHECK(command(10,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),52);
        CHECK(!axis_moves[ARM_REACH] && !axis_moves[ARM_YAW] &&
              !arm_work_status.target_cdeg[ARM_REACH],53);
        CHECK(Route_CompleteWork(99,2,1)==ROUTE_OK,54);
#endif
        return 0;
    }
    if(test==6){CHECK(command(10,2,-1000,200,-3000,0)==ROUTE_OK,60);CHECK(command(10,2,-1000,200,-3000,0)==ROUTE_OK,61);CHECK(until(ARM_WORK_ALIGNED),62);before=move_count;CHECK(command(10,2,-1000,200,-3000,0)==ROUTE_OK,63);step(500);CHECK(move_count==before && arm_work_status.aligned_command_id==10,64);CHECK(arm_motor_status[2].position_cdeg< -2950,65);return 0;}
    CHECK(align(),4);
    if(test==7){CHECK(command(10,2,-1000,201,-3000,0)==ROUTE_CONFLICT,70);CHECK(command(9,2,0,0,0,0)==ROUTE_CONFLICT,71);CHECK(command(11,3,0,0,0,9)==ROUTE_BAD_STATE,72);return 0;}
    if(test==8){CHECK(!Route_WorkMayComplete(99,2,1),80);CHECK(command(11,5,0,0,0,0)==ROUTE_OK,81);CHECK(!Route_WorkMayComplete(99,2,1),82);CHECK(until(ARM_WORK_READY_LEAVE),83);CHECK(Route_CompleteWork(99,2,1)==ROUTE_OK,84);step(1);CHECK(arm_work_status.state==ARM_WORK_READY && Route_CheckStart()==ROUTE_OK,85);return 0;}
    if(test==9){Route_Stop();step(300);CHECK(arm_work_status.state==ARM_WORK_STOPPED && !ArmCAN_Busy(),90);CHECK(Route_CheckStart()==ROUTE_BAD_STATE,91);CHECK(command(11,3,0,0,0,10)==ROUTE_BAD_STATE,92);return 0;}
    if(test==10){drop_function=0x36;CHECK(command(11,3,0,0,0,10)==ROUTE_OK,100);step(500);CHECK(arm_work_status.state==ARM_WORK_FAULT && arm_work_status.fault==ARM_WORK_MOTOR,101);CHECK(work_failed==1 && route_status.state==ROUTE_FAULT,102);return 0;}
    if(test==11){{uint8_t f[3]={0x3A,1,0x6B};for(i=0;i<128;i++) ArmCAN_RxFrame(0x700,f,3);}step(300);CHECK(arm_work_status.state==ARM_WORK_FAULT && work_failed==1,110);return 0;}
    if(test==12){CHECK(command(11,2,ARM_Z_MIN_CDEG+500,0,0,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),120);CHECK(command(12,3,0,0,0,11)==ROUTE_BAD_VALUE,121);return 0;}
    CHECK(command(11,3,0,0,0,10)==ROUTE_OK,5);
    CHECK(until(ARM_WORK_WAIT_GRIP),6);
    before=move_count;
    CHECK(arm_motor_status[0].position_cdeg< -900-ARM_PICK_DROP_CDEG && arm_motor_status[1].position_cdeg>150 && arm_motor_status[1].position_cdeg<250,7);
    if(test==13){step(5000);CHECK(move_count==before && arm_work_status.state==ARM_WORK_WAIT_GRIP,130);CHECK(!Route_WorkMayComplete(99,2,1),131);CHECK(command(12,5,0,0,0,0)==ROUTE_BAD_STATE,132);return 0;}
    if(test==14){CHECK(command(11,3,0,0,0,10)==ROUTE_OK,140);step(500);CHECK(move_count==before,141);CHECK(command(12,4,0,0,0,9)==ROUTE_BAD_STATE,142);return 0;}
    CHECK(command(12,4,0,0,0,10)==ROUTE_OK && until(ARM_WORK_PICKED),8);
    CHECK(arm_motor_status[0].position_cdeg< -950 && arm_motor_status[0].position_cdeg> -1050,9);
    if(test==15){CHECK(command(11,3,0,0,0,10)==ROUTE_CONFLICT,150);CHECK(command(13,2,-1000,0,-1000,0)==ROUTE_OK && until(ARM_WORK_ALIGNED),151);CHECK(command(14,3,0,0,0,13)==ROUTE_OK && until(ARM_WORK_WAIT_GRIP),152);return 0;}
    if(test==16){CHECK(command(13,5,0,0,0,0)==ROUTE_OK && until(ARM_WORK_READY_LEAVE),160);CHECK(Route_CompleteWork(99,2,1)==ROUTE_OK,161);step(1);CHECK(station(103),162);put16(packet+4,2);CHECK(Route_OnAuxCommand(0x31,packet,32)==ROUTE_BAD_STATE,163);return 0;}
    if(test==17){Route_Stop();step(300);CHECK(arm_work_status.state==ARM_WORK_STOPPED,170);CHECK(home(),171);CHECK(Route_CheckStart()==ROUTE_OK,172);return 0;}
    if(test==18){CHECK(Route_OnAuxCommand(0x32,0,0)==ROUTE_OK && report_count>0,180);CHECK(report_bytes[3]==0x83 && report_bytes[6]==52,181);CHECK(Route_CRC16(report_bytes+2,58)==(uint16_t)(report_bytes[60]|report_bytes[61]<<8),182);CHECK(report_bytes[24]==ARM_WORK_PICKED && (report_bytes[28]&5)==5,183);return 0;}
    return 999;
}
