#ifndef CHASSIS_TRIM_H
#define CHASSIS_TRIM_H

#include "route.h"

#define TYPE_TRIM_COMMAND 0x33U
#define TYPE_TRIM_STATUS  0x84U

typedef enum {
    TRIM_IDLE=0, TRIM_WAIT_VISION=1, TRIM_MOVING=2,
    TRIM_SETTLED=3, TRIM_DONE=4, TRIM_FAULT=5
} ChassisTrimState_t;

typedef enum {
    TRIM_REASON_NONE=0, TRIM_REASON_STOP=1, TRIM_REASON_WATCHDOG=2,
    TRIM_REASON_CHASSIS=3, TRIM_REASON_IMU=4, TRIM_REASON_ARM=5,
    TRIM_REASON_RANGE=6, TRIM_REASON_SESSION_LIMIT=7
} ChassisTrimReason_t;

typedef struct {
    uint32_t session_id, command_id, tick;
    uint8_t state, reason;
    float forward_mm, left_mm; /* Wheel odometry relative to the session start. */
} ChassisTrimStatus_t;

extern volatile ChassisTrimStatus_t chassis_trim_status;

/* RobotTask only. The physical key is the only way to open a session. */
void ChassisTrim_Init(void);
RouteResult_t ChassisTrim_Begin(void);
uint8_t ChassisTrim_IsActive(void);
uint8_t ChassisTrim_ClaimArm(void);
void ChassisTrim_Task(void);
void ChassisTrim_Stop(void);
RouteResult_t ChassisTrim_Command(const uint8_t *p, uint16_t length, uint16_t sequence);

/* Application hooks: record the boot-time manual pose and verify it. */
RouteResult_t Route_PrepareTrimPose(void);
RouteResult_t Route_CheckTrimPose(void);

#endif
