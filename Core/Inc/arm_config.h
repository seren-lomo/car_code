#ifndef CAR_ARM_CONFIG_H
#define CAR_ARM_CONFIG_H

/* Enable one firmware mode, then rebuild and download.
 * Setting any test mode to 1 automatically disables the route default.
 */
#ifndef ARM_VISION_TEST_MODE
#define ARM_VISION_TEST_MODE      0
#endif
#ifndef CHASSIS_VISUAL_TRIM_TEST_MODE
#define CHASSIS_VISUAL_TRIM_TEST_MODE 0
#endif
#ifndef CHASSIS_1M_TEST_MODE
#define CHASSIS_1M_TEST_MODE     0
#endif
#ifndef CHASSIS_ARM_COMBINED_TEST_MODE
#define CHASSIS_ARM_COMBINED_TEST_MODE 0
#endif
#ifndef CHASSIS_ROUTE_MODE
#define CHASSIS_ROUTE_MODE       (!ARM_VISION_TEST_MODE && !CHASSIS_VISUAL_TRIM_TEST_MODE && !CHASSIS_1M_TEST_MODE && !CHASSIS_ARM_COMBINED_TEST_MODE)
#endif
#if (ARM_VISION_TEST_MODE != 0 && ARM_VISION_TEST_MODE != 1) || \
    (CHASSIS_VISUAL_TRIM_TEST_MODE != 0 && CHASSIS_VISUAL_TRIM_TEST_MODE != 1) || \
    (CHASSIS_1M_TEST_MODE != 0 && CHASSIS_1M_TEST_MODE != 1) || \
    (CHASSIS_ARM_COMBINED_TEST_MODE != 0 && CHASSIS_ARM_COMBINED_TEST_MODE != 1) || \
    (CHASSIS_ROUTE_MODE != 0 && CHASSIS_ROUTE_MODE != 1) || \
    (ARM_VISION_TEST_MODE + CHASSIS_VISUAL_TRIM_TEST_MODE + CHASSIS_1M_TEST_MODE + CHASSIS_ARM_COMBINED_TEST_MODE + CHASSIS_ROUTE_MODE != 1)
#error Select_exactly_one_car_firmware_mode
#endif

#define ARM_STANDALONE_ENABLED (ARM_VISION_TEST_MODE || CHASSIS_ARM_COMBINED_TEST_MODE)
#define CHASSIS_TRIM_ENABLED (CHASSIS_VISUAL_TRIM_TEST_MODE || CHASSIS_ARM_COMBINED_TEST_MODE)
#define ARM_RETURN_TO_PHOTO_ORIGIN (CHASSIS_ROUTE_MODE || CHASSIS_ARM_COMBINED_TEST_MODE)

/* PROVISIONAL: motor shaft coordinates, 0.01 degree. These are NOT mechanism
 * millimetres or output yaw degrees. Positive = EMM direction 0 (CW).
 * Measure direction, gearing, camera-to-claw offset and clearance before use.
 * Measured: +Z up, +yaw right/clockwise, +reach forward.
 * Origin: Z uppermost, reach foremost, arm pointing into the work area.
 * Reported travel: Z down 145 mm; reach back 120 mm.
 * Software targets do not provide physical end-stop detection.
 * No stepper motion occurs at boot; explicitly record the manually set pose.
 */
#define ARM_PULSES_PER_REV       3200U /* 200 steps * MStep 16 */
#define ARM_Z_RPM                200U
#define ARM_YAW_RPM              60U
#define ARM_REACH_RPM            85U
#define ARM_ACCELERATION         200U
#define ARM_REACH_ACCELERATION   150U
#define ARM_TOLERANCE_CDEG       50U
#define ARM_Z_MIN_CDEG          (-136800L) /* 145 mm * 900 cdeg/mm---150限位 */
#define ARM_Z_MAX_CDEG           0L /* normal command limit at the recorded origin */
#define ARM_YAW_MIN_CDEG        (-27000L)//30度行程，90度为27000
#define ARM_YAW_MAX_CDEG         27000L /* normal work yaw: +90 degrees at 3:1 */
#define ARM_REACH_MIN_CDEG      (-38196L) /* floor(120 mm * 36000 / 113.1) */
#define ARM_REACH_MAX_CDEG       0L /* origin = foremost; +reach goes forward */

/* Placeholder pick stroke: 90 MOTOR degrees. Set sign and stroke after
 * measuring the Z belt. It is an offset from the visually aligned Z pose.
 */
#define ARM_PICK_DROP_CDEG       59450L /* 100 mm down at 40 mm/motor turn *///1mm 900抓取下降距离
#define ARM_Z_DOWN_SIGN         (-1L) /* measured: negative Z goes down */

/* Claw PWM on TIM3_CH1 (PA6) and TIM3_CH3 (PB0). */
#define ARM_CLAW_OPEN_COMPARE    50U
#define ARM_TRAY_CLAW_RELEASE_COMPARE 110U
#define ARM_TRAY_CLAW_OPEN_COMPARE 148U//舵机少转
#define ARM_CLAW_CLOSED_COMPARE  170U
#define ARM_CLAW_CLOSE_MS        300U

/* Origin is fully UP and fully FORWARD. Reach=0 is NOT retracted.
 * Yaw clearance: reach Z=0 and retract to 60 mm before yaw.
 * Never rotate yaw below 105 mm down from the upper origin.
 * Transport stays 60 mm retracted.
 * It is not inferred to be a mechanical end stop. Calibrate these values.
 * Before yaw: reach the clearance pose. After yaw: approach the target pose.
 */
#define ARM_CLEAR_Z_CDEG         0L
#define ARM_PROCESSING_PARK_Z_CDEG 0L /* 1.5 mm above the recorded origin 额外上升*/
#define ARM_CLEAR_REACH_CDEG    (-19098L) /* 60 mm * 36000 / 113.1, rounded *///转yaw前退的距离
#define ARM_YAW_MIN_Z_CDEG      (-94500L) /* maximum 105 mm down while yaw rotates */
/* Below this height, lift before withdrawing to avoid nearby material. */
#ifndef ARM_PARALLEL_RETRACT_ENABLE
#define ARM_PARALLEL_RETRACT_ENABLE 1U
#endif
#ifndef ARM_PARALLEL_RETRACT_MIN_Z_CDEG
#define ARM_PARALLEL_RETRACT_MIN_Z_CDEG (-9000L) /* 10 mm below the upper origin */
#endif
/* A visual yaw correction up to 1 output degree (300 motor cdeg at 3:1)
 * can turn at the current reach when it starts in the front 60 mm and Z
 * is at a clear height. Z and reach can move together outside the yaw step.
 */
#define ARM_ALIGN_MICRO_YAW_STEP_CDEG   300L
#define ARM_MATERIAL_ALIGN_YAW_STEP_CDEG  24000L //单次步长/* max 45 degrees per direct turn at Z clearance */
#define ARM_MATERIAL_ALIGN_YAW_LIMIT_CDEG 24000L //原料区直转扇区限幅45-80/* direct-turn sector: +/-45 degrees from work origin */
#define ARM_ALIGN_MICRO_MIN_Z_CDEG      ARM_YAW_MIN_Z_CDEG
#define ARM_ALIGN_MICRO_MIN_REACH_CDEG  ARM_CLEAR_REACH_CDEG
#define ARM_ALIGN_REACH_TOLERANCE_CDEG 90U /* visual reach move completion only */
#define ARM_TRANSPORT_YAW_CDEG   0L

/* PA7 / TIM3_CH2. Index positions measured from the installed first tray. */
#ifndef ARM_TRAY_ENABLED
#define ARM_TRAY_ENABLED         (CHASSIS_ROUTE_MODE || ARM_STANDALONE_ENABLED)
#endif
#define ARM_TRAY_FIRST_COMPARE   54U //原料区舵机PWM 加大就是逆时针多转，约加 8 对应多转 10°
#define ARM_TRAY_SECOND_COMPARE  150U
#define ARM_TRAY_THIRD_COMPARE   226U
#define ARM_TRAY_PICK_COMPARE_OFFSET 24U /* about 20 degrees counterclockwise 舵盘多转*/
#define ARM_TRAY_FIRST_PICK_EXTRA_COMPARE  (5L)//第一盘少转10度 绝对值越小逆时针转得越多
#define ARM_TRAY_SECOND_PICK_EXTRA_COMPARE (-9L) /* 第二盘补偿signed adjustment to the second pickup only */
#define ARM_TRAY_TRANSFER_MIN_Z_CDEG (-9000L) /* carrying sweep starts within 10 mm of the upper origin */
#define ARM_TRAY_SETTLE_MS       1000U /* allow the full two-index sweep */
#define ARM_CLAW_RELEASE_MS      150U
#define ARM_TRAY_UNLOAD_RELEASE_MS 250U
#define ARM_TRAY_REACH_CDEG      (-36604L) /* tray pickup: about 115 mm back at 113.1 mm per turn *///粗加工暂存抓取 转yaw后退的距离
#ifndef ARM_PROCESSING_TRAY_LOAD_REACH_CDEG
#define ARM_PROCESSING_TRAY_LOAD_REACH_CDEG (-30239L) /* processing work area to tray: 95 mm back *///粗加工区抓完放回舵盘后退的距离95mm
#endif 
#define ARM_MATERIAL_TRAY_LOAD_REACH_CDEG (-27055L) /* 20 mm less retraction than -33421 cdeg 原料区机械臂后退*/
#define ARM_MATERIAL_TRAY_LOAD_TOLERANCE_CDEG 90U
#define ARM_TRAY_YAW_CDEG        43800L /* material loading, motor cdeg 原料去yaw*/
#ifndef ARM_STORAGE_TRAY_PICK_YAW_CDEG
#define ARM_STORAGE_TRAY_PICK_YAW_CDEG 42450L /* storage 暂存区抓取yawpickup: 141.5 degrees at 3:1 */
#endif
#ifndef ARM_PROCESSING_TRAY_YAW_CDEG
#define ARM_PROCESSING_TRAY_YAW_CDEG 42450L /* processing, motor cdeg 粗加工区yaw抓取 实际角度*300*/
#endif
#ifndef ARM_PROCESSING_TRAY_LOAD_YAW_CDEG
#define ARM_PROCESSING_TRAY_LOAD_YAW_CDEG 43800L /* work area to tray: +146 degrees at 3:1  146粗加工yaw放置 */
#endif
#define ARM_TRAY_PLACE_Z_CDEG    (-8100L)  /*900-1mm粗加工松夹爪放置 release 6 mm below the upper origin */
#define ARM_TRAY_PICK_Z_CDEG     (-20700L) /* pickup height from the upper origin *///舵盘抓下降距离900-1mm
#define ARM_PROCESSING_PLACE_REACH_CLAMP_CDEG 800L /* clamp up to about 2.5 mm beyond the forward limit */
#ifndef ARM_WORK_PLACE_MIN_Z_CDEG
#define ARM_WORK_PLACE_MIN_Z_CDEG (-134100L) /* 149 mm down at 900 motor cdeg/mm */
#endif
#if ARM_WORK_PLACE_MIN_Z_CDEG > ARM_Z_MAX_CDEG
#error ARM_WORK_PLACE_Z_above_work_origin
#endif
#if ARM_TRAY_ENABLED
/* Only the fixed tray approach uses this extended positive yaw range. */
#define ARM_YAW_TRAVEL_MAX_CDEG  49000L
#if ARM_TRAY_YAW_CDEG <= 0 || ARM_TRAY_YAW_CDEG > ARM_YAW_TRAVEL_MAX_CDEG || \
    ARM_STORAGE_TRAY_PICK_YAW_CDEG <= 0 || ARM_STORAGE_TRAY_PICK_YAW_CDEG > ARM_YAW_TRAVEL_MAX_CDEG || \
    ARM_PROCESSING_TRAY_YAW_CDEG <= 0 || ARM_PROCESSING_TRAY_YAW_CDEG > ARM_YAW_TRAVEL_MAX_CDEG || \
    ARM_PROCESSING_TRAY_LOAD_YAW_CDEG <= 0 || ARM_PROCESSING_TRAY_LOAD_YAW_CDEG > ARM_YAW_TRAVEL_MAX_CDEG || \
    ARM_TRAY_REACH_CDEG < ARM_REACH_MIN_CDEG || ARM_TRAY_REACH_CDEG > ARM_REACH_MAX_CDEG || \
    ARM_PROCESSING_TRAY_LOAD_REACH_CDEG < ARM_REACH_MIN_CDEG || \
    ARM_PROCESSING_TRAY_LOAD_REACH_CDEG > ARM_REACH_MAX_CDEG || \
    ARM_MATERIAL_TRAY_LOAD_REACH_CDEG < ARM_REACH_MIN_CDEG || \
    ARM_MATERIAL_TRAY_LOAD_REACH_CDEG > ARM_REACH_MAX_CDEG || \
    ARM_MATERIAL_TRAY_LOAD_TOLERANCE_CDEG == 0U || ARM_MATERIAL_TRAY_LOAD_TOLERANCE_CDEG > 1000U || \
    ARM_TRAY_PLACE_Z_CDEG < ARM_Z_MIN_CDEG || ARM_TRAY_PLACE_Z_CDEG > ARM_Z_MAX_CDEG || \
    ARM_TRAY_PICK_Z_CDEG < ARM_Z_MIN_CDEG || ARM_TRAY_PICK_Z_CDEG > ARM_Z_MAX_CDEG
#error ARM_TRAY_pose_outside_arm_travel_limits
#endif
#else
#define ARM_YAW_TRAVEL_MAX_CDEG  ARM_YAW_MAX_CDEG
#endif
#endif
