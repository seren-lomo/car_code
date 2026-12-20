#ifndef CAR_ROUTE_H
#define CAR_ROUTE_H
#include "main.h"

#define ROUTE_MAX_POINTS 64U
#define ROUTE_POINT_BYTES 20U
#define ROUTE_MAX_ROUTE_BYTES (20U + ROUTE_MAX_POINTS * ROUTE_POINT_BYTES)
#define ROUTE_MAX_PAYLOAD (4U + ROUTE_MAX_ROUTE_BYTES)
#define ROUTE_RX_QUEUE_SIZE 2048U
#define ROUTE_MAP_LIMIT_MM 100000L
#define ROUTE_POINT_WORK 1U
#define ROUTE_PHASE_FINE_TUNE 7U

typedef enum {
    ROUTE_EMPTY=0, ROUTE_READY=1, ROUTE_RUNNING=2, ROUTE_WAIT_WORK=3,
    ROUTE_DONE=4, ROUTE_STOPPED=5, ROUTE_FAULT=6
} RouteState_t;
typedef enum {
    ROUTE_OK=0, ROUTE_BAD_TYPE=1, ROUTE_BAD_LENGTH=2, ROUTE_BAD_CRC=3,
    ROUTE_BAD_VALUE=4, ROUTE_BUSY=5, ROUTE_BAD_ID=6, ROUTE_BAD_STATE=7,
    ROUTE_CONFLICT=8
} RouteResult_t;
typedef enum {
    ROUTE_NO_FAULT=0, ROUTE_CHASSIS_FAULT=1, ROUTE_START_FAILED=2,
    ROUTE_WORK_FAILED=3, ROUTE_WORK_TIMEOUT=4, ROUTE_EXTERNAL_STOP=5,
    ROUTE_IMU_LOST=6
} RouteFault_t;

/* Map: +X/+Y in mm, +yaw is CCW from map +X. At yaw=0 chassis front is +X,
 * chassis left is +Y. Wire heading is signed 0.01 degree, [-18000,18000]. */
typedef struct {
    int32_t x_mm, y_mm, yaw_cdeg;
    uint16_t move_rpm, turn_rpm, work_id, flags;
} RoutePoint_t;

typedef struct {
    float position_tolerance_mm; /* estimated XY radius, default 6 mm */
    float heading_tolerance_deg; /* default 1.5 degrees */
    uint32_t work_timeout_ms;    /* default 0: explicitly wait until completed */
} RouteConfig_t;

typedef struct {
    uint32_t state, fault, route_id;
    uint16_t point_index, point_count, work_id; /* index is zero-based */
    uint8_t phase;              /* 0 plan, 1 turn, 2 forward, 3 left, 4 work, 5 path, 6 work alignment, 7 fine tune */
    uint8_t chassis_fault, fault_address;
    uint32_t received_routes, completed_routes, completed_points;
    uint32_t rx_bytes, frames, crc_errors, length_errors, value_errors;
    uint32_t rx_overflows, rx_faults, partial_timeouts, tx_drops;
    uint32_t last_rx_tick;
    float estimated_x_mm, estimated_y_mm, map_yaw_deg;
    float target_x_mm, target_y_mm, target_yaw_deg;//当前点应去哪里
    char task_code[16];
    uint8_t picks, places, confirmed_picks, confirmed_places, counts_confirmed;
} RouteStatus_t;

typedef struct {
    uint32_t route_id, tick, count;
    uint16_t point_index, work_id;
    int32_t dx_mm, dy_mm;
    int16_t dyaw_cdeg;
    uint16_t confidence;        /* 0 ignores, 1..999 moves, 1000 also anchors the map pose */
} RouteVision_t;

extern volatile RouteStatus_t route_status;
extern volatile RouteConfig_t route_config;
extern volatile RouteVision_t route_vision;
/* Set before START: 1 follows waypoint polylines, 0 legacy stop at every point. */
extern volatile uint8_t route_continuous_enabled;

#define ROUTE_WORK_QR 101U
#define ROUTE_WORK_MATERIAL_1 102U
#define ROUTE_WORK_PROCESSING_1 103U
#define ROUTE_WORK_STORAGE_1 104U
#define ROUTE_WORK_MATERIAL_2 105U
#define ROUTE_WORK_PROCESSING_2 106U
#define ROUTE_WORK_STORAGE_2 107U
#define ROUTE_WORK_HOME 108U

typedef struct {
    uint8_t enabled; /* Auto-applies only when route has work IDs 101..108. */
    uint16_t turn_rpm;
    float qr_offset_deg, material_offset_deg, processing_offset_deg;
    float storage_offset_deg, home_offset_deg; /* Relative to initial MAP yaw. */
} RouteWorkHeadingConfig_t;
extern volatile RouteWorkHeadingConfig_t route_work_heading_config;
extern volatile uint8_t route_work_heading_active; /* START snapshot, Watch. */

typedef struct {
    uint32_t request_id, tick, last_tx_tick, tx_count;
    uint8_t area, key, acknowledged, pending;
} RouteStartArea_t;
extern volatile RouteStartArea_t route_start_area;
/* RobotTask only: area 1=KEY1, area 2=KEY0. Cancels any old READY route.
 * The Pi acknowledges the request, scans/plans, then uploads with its token. */
RouteResult_t Route_RequestStartArea(uint8_t area);

/* Init once before starting the scheduler. RobotTask is the only route owner.
 * Route_Task consumes serial input and advances the sequence. It also calls
 * Chassis_Task while a movement is active; no second caller is required then.
 */
void Route_Init(void);
void Route_Task(void);
uint8_t Route_IsActive(void);
void Route_Stop(void); /* Cancel the entire route; no automatic resume. */
void Route_SetMotionInhibit(uint8_t inhibit); /* RobotTask: held KEY0 blocks START. */
RouteResult_t Route_Start(uint32_t route_id);
RouteResult_t Route_CompleteWork(uint32_t route_id, uint16_t point_index, uint8_t success);
uint8_t Route_CanReturnWhileParking(void); /* Only travel/home points may follow. */

/* Serialized ISR producer (or test input) -> RobotTask consumer. */
void Route_ReceiveBytes(const uint8_t *data, uint16_t count);
void Route_ReceiveFault(void);
uint16_t Route_CRC16(const uint8_t *data, uint16_t count);

/* Weak, nonblocking hook, called ONCE per work point in RobotTask. Override in
 * application code to initiate visual alignment/grab/place. Later call
 * Route_CompleteWork() in RobotTask when the operation actually finishes.
 * Default implementation waits; it never pretends the operation is complete.
 */
void Route_OnWork(uint32_t route_id, uint16_t point_index, uint16_t work_id);
void Route_OnVision(const RouteVision_t *vision); /* Same protocol/UART, RobotTask. */

/* Optional application interlocks, all called by the sole RobotTask owner. */
uint8_t Route_AuxIsBusy(void);
RouteResult_t Route_CheckStart(void);
RouteResult_t Route_CheckFineTune(void);
/* Physical start key confirms the manually restored arm pose. RobotTask only. */
RouteResult_t Route_PrepareStartPose(void);
uint8_t Route_WorkMayComplete(uint32_t id, uint16_t index, uint8_t success);
void Route_OnStop(void);
RouteResult_t Route_OnAuxCommand(uint8_t type, const uint8_t *p, uint16_t length);

#endif
