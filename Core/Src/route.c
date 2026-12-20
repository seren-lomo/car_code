#include "route.h"
#include "arm_config.h"
#include "route_uart.h"
#include "chassis_heading.h"
#include "imu.h"
#include "chassis_path.h"
#include "chassis_trim.h"

#define FRAME_BYTES (ROUTE_MAX_PAYLOAD + 10U)
#define PARTIAL_TIMEOUT_MS 500U
#define TYPE_UPLOAD 0x10U//接收上位机下发的需牛纽约比新路线。
#define TYPE_START 0x11U//上位机远程遥控发车/停车
#define TYPE_STOP 0x12U
#define TYPE_WORK_DONE 0x13U
#define TYPE_STATUS 0x14U
#define TYPE_AREA_ACK 0x15U
#define TYPE_UPLOAD_FOR_AREA 0x16U
#define TYPE_TASK_CODE 0x34U
#define TYPE_CORRECT_COUNTS 0x35U
#define TYPE_VISION 0x30U//接收视觉模块识别到的目标偏移量数据。
#define AREA_RETRY_MS 500U
#define ROUTE_MOVE_RPM 160U
#define ROUTE_TURN_RPM 65U
#if ROUTE_MOVE_RPM == 0U || ROUTE_MOVE_RPM > CHASSIS_MAX_RPM || \
    ROUTE_TURN_RPM == 0U || ROUTE_TURN_RPM > CHASSIS_MAX_RPM
#error Route_RPM_outside_chassis_limits
#endif
#define ROUTE_STOP_COMPENSATION_THRESHOLD_MM 200.0f
#define ROUTE_STOP_COMPENSATION_MM 0.0f
#define FINE_TUNE_TRANSLATION_LIMIT_MM 150L
#define FINE_TUNE_MIN_TRANSLATION_MM 3L
#define FINE_TUNE_YAW_LIMIT_CDEG 1500
#define FINE_TUNE_TURN_RPM 12U

volatile RouteStatus_t route_status;
volatile RouteConfig_t route_config = {6.0f, 0.8f, 0U};
volatile RouteVision_t route_vision;
volatile uint8_t route_continuous_enabled = 1U;
static uint8_t active_continuous;
volatile RouteWorkHeadingConfig_t route_work_heading_config = {1U, ROUTE_TURN_RPM, 90.0f, -90.0f, 90.0f, 0.0f, 0.0f};
volatile uint8_t route_work_heading_active;
static RouteWorkHeadingConfig_t work_heading;
static float travel_yaw, work_target_yaw;
static float path_base_x, path_base_y;
static struct {
    float x_mm, y_mm;
    uint16_t point_index;
    uint8_t valid;
} stop_goal;
volatile RouteStartArea_t route_start_area;
static RouteConfig_t active_config;
static uint8_t rx_queue[ROUTE_RX_QUEUE_SIZE], frame[FRAME_BYTES];
static volatile uint16_t rx_head, rx_tail;
static volatile uint8_t rx_broken;
static uint16_t used, route_length, event_sequence;
static uint8_t saved_route[ROUTE_MAX_ROUTE_BYTES];
static uint32_t highest_id, work_started, last_work_id;
static uint16_t last_work_index;
static uint8_t last_work_result, have_last_work;
static float initial_map_yaw, anchor_raw_yaw, anchor_map_yaw, leg_yaw;
static struct {
    uint16_t sequence;
    uint8_t accepted, step, moving;
} fine_tune;
static int8_t imu_sign;
static uint8_t motion_inhibit;

static uint16_t u16(const uint8_t *p)
{ return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t u32(const uint8_t *p)
{ return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static void put16(uint8_t *p, uint16_t n) { p[0]=(uint8_t)n; p[1]=(uint8_t)(n>>8); }
static void put32(uint8_t *p, uint32_t n)
{ p[0]=(uint8_t)n; p[1]=(uint8_t)(n>>8); p[2]=(uint8_t)(n>>16); p[3]=(uint8_t)(n>>24); }
static float absf(float n) { return n<0.0f?-n:n; }
static float wrap(float a)
{ while(a>=180.0f) a-=360.0f; while(a< -180.0f) a+=360.0f; return a; }
static int32_t rounded(float x) { return (int32_t)(x<0.0f?x-0.5f:x+0.5f); }

/* Range-reduced degree sine, ninth-order polynomial. Max absolute error below
 * 4e-6 over a full circle; avoids large libm code/stack on Cortex-M3. */
static float sine(float deg)
{
    float x, x2;
    deg=wrap(deg);
    if(deg>90.0f) deg=180.0f-deg;
    else if(deg< -90.0f) deg=-180.0f-deg;
    x=deg*0.0174532925199433f; x2=x*x;
    return x*(1.0f+x2*(-1.0f/6.0f+x2*(1.0f/120.0f+
        x2*(-1.0f/5040.0f+x2*(1.0f/362880.0f)))));
}
static void body_to_map(float f, float l, float yaw, float *dx, float *dy)
{
    float s=sine(yaw), c=sine(yaw+90.0f);
    *dx=c*f-s*l; *dy=s*f+c*l;
}//坐标系变换

static float map_heading(float raw_yaw)
{ return wrap(anchor_map_yaw+wrap(raw_yaw-anchor_raw_yaw)*imu_sign); }

static float map_to_raw_heading(float map_yaw)
{ return wrap(anchor_raw_yaw+wrap(map_yaw-anchor_map_yaw)*imu_sign); }

uint16_t Route_CRC16(const uint8_t *data, uint16_t count)
{
    uint16_t crc=0xFFFFU;
    uint8_t bit;
    while(count--) {
        crc^=(uint16_t)*data++ << 8;
        for(bit=0U;bit<8U;bit++) crc=(crc&0x8000U)?(uint16_t)((crc<<1)^0x1021U):(uint16_t)(crc<<1);
    }
    return crc;
}

static void report(uint8_t type, uint16_t sequence, uint8_t request, uint8_t code)
{
    uint8_t out[46]={0};
    out[0]=0xA5U; out[1]=0x5AU; out[2]=1U; out[3]=type;
    put16(out+4,sequence); put16(out+6,36U);
    out[8]=request; out[9]=code; out[10]=(uint8_t)route_status.state; out[11]=route_status.phase;
    put32(out+12,route_status.route_id);
    put16(out+16,route_status.point_index); put16(out+18,route_status.point_count);
    put16(out+20,route_status.work_id);
    out[22]=route_status.chassis_fault; out[23]=route_status.fault_address;
    put32(out+24,HAL_GetTick()); put32(out+28,route_status.fault);
    put32(out+32,(uint32_t)rounded(route_status.estimated_x_mm));
    put32(out+36,(uint32_t)rounded(route_status.estimated_y_mm));
    put16(out+40,(uint16_t)(int16_t)rounded(route_status.map_yaw_deg*100.0f));
    put16(out+44,Route_CRC16(out+2,42U));
    if(!RouteUART_Send(out,sizeof(out))) route_status.tx_drops++;
}
static void event(uint8_t kind) { report(0x81U,++event_sequence,0U,kind); }

static void send_start_area(void)
{
    uint8_t out[22]={0xA5U,0x5AU,1U,0x82U};
    put16(out+4,++event_sequence); put16(out+6,12U);
    put32(out+8,route_start_area.request_id); put32(out+12,route_start_area.tick);
    out[16]=route_start_area.area; out[17]=route_start_area.key;
    put16(out+20,Route_CRC16(out+2,18U));
    route_start_area.last_tx_tick=HAL_GetTick();
    if(RouteUART_Send(out,sizeof(out))) route_start_area.tx_count++;
    else route_status.tx_drops++;
}

void Route_Init(void)
{
    RouteStatus_t empty={0}; RouteVision_t empty_vision={0}; RouteStartArea_t empty_area={0};
    route_status=empty; route_vision=empty_vision;
    route_start_area=empty_area; route_work_heading_active=0U;
    rx_head=rx_tail=used=route_length=event_sequence=0U;
    rx_broken=have_last_work=motion_inhibit=0U; highest_id=0U;
    fine_tune.accepted=0U;
    stop_goal.valid=0U;
#if CHASSIS_TRIM_ENABLED
    ChassisTrim_Init();
#endif
}
uint8_t Route_IsActive(void)
{ return route_status.state==ROUTE_RUNNING || route_status.state==ROUTE_WAIT_WORK; }

void Route_ReceiveBytes(const uint8_t *data, uint16_t count)
{
    /* RouteUART serializes the DMA and UART IDLE callbacks. */
    while(count--) {
        uint16_t next=(uint16_t)((rx_head+1U)&(ROUTE_RX_QUEUE_SIZE-1U));
        if(next==rx_tail) { route_status.rx_overflows++; rx_broken=1U; break; }
        rx_queue[rx_head]=*data++; __DMB(); rx_head=next; route_status.rx_bytes++;
    }
    route_status.last_rx_tick=HAL_GetTick();
}
void Route_ReceiveFault(void)
{ rx_broken=1U; route_status.rx_faults++; }

static void route_fail(uint32_t fault)
{
    route_status.chassis_fault=(uint8_t)chassis_motion.fault;
    if(fault==ROUTE_IMU_LOST) route_status.chassis_fault=CHASSIS_IMU_OFFLINE;
    route_status.fault_address=chassis_motion.fault_address;
    if(Chassis_IsBusy()) Chassis_Stop();
    Route_OnStop();
    if(route_status.phase==ROUTE_PHASE_FINE_TUNE) route_status.phase=4U;
    route_status.fault=fault; route_status.state=ROUTE_FAULT;
    event(7U);
}
void Route_Stop(void)
{
#if CHASSIS_TRIM_ENABLED
    ChassisTrim_Stop();
    Route_OnStop();
#else
    uint8_t pending=route_start_area.pending;
    route_start_area.pending=0U;
    Route_OnStop();
    if(Chassis_IsBusy()) Chassis_Stop();
    if(!pending && !Route_IsActive() && route_status.state!=ROUTE_READY) return;
    if(route_status.phase==ROUTE_PHASE_FINE_TUNE) route_status.phase=4U;
    route_status.state=ROUTE_STOPPED; route_status.fault=ROUTE_EXTERNAL_STOP;
    event(6U);
#endif
}
void Route_SetMotionInhibit(uint8_t inhibit) { motion_inhibit=inhibit; }

RouteResult_t Route_RequestStartArea(uint8_t area)
{
#if !CHASSIS_ROUTE_MODE
    (void)area;return ROUTE_BAD_STATE;
#else
    if(area!=1U && area!=2U) return ROUTE_BAD_VALUE;
    if(Route_IsActive() || Chassis_IsBusy() || Route_AuxIsBusy()) return ROUTE_BUSY;
    Route_Stop();
    /* A newly selected physical start area invalidates the old cached route. */
    route_length=0U; have_last_work=0U; route_work_heading_active=0U;
    route_status.state=ROUTE_EMPTY; route_status.fault=ROUTE_NO_FAULT;
    route_status.route_id=0U; route_status.point_index=route_status.point_count=0U;
    route_status.work_id=route_status.phase=route_status.chassis_fault=route_status.fault_address=0U;
    route_status.target_x_mm=route_status.target_y_mm=route_status.target_yaw_deg=0.0f;
    route_vision.count=0U;
    route_start_area.request_id++;
    if(route_start_area.request_id==0U) route_start_area.request_id=1U;
    route_start_area.tick=HAL_GetTick(); route_start_area.area=area;
    route_start_area.key=area==2U?0U:1U;
    route_start_area.acknowledged=0U; route_start_area.pending=1U; route_start_area.tx_count=0U;
    send_start_area();
    return ROUTE_OK;
#endif
}

static uint8_t angle_ok(int32_t value) { return value>=-18000L && value<=18000L; }
static uint8_t xy_ok(int32_t value) { return value>=-ROUTE_MAP_LIMIT_MM && value<=ROUTE_MAP_LIMIT_MM; }
static void point_at(uint16_t index, RoutePoint_t *point)
{
    const uint8_t *p=saved_route+20U+index*ROUTE_POINT_BYTES;
    point->x_mm=(int32_t)u32(p); point->y_mm=(int32_t)u32(p+4); point->yaw_cdeg=(int32_t)u32(p+8);
    /* Offsets 12 and 14 are retained in the wire format for older hosts. */
    point->move_rpm=ROUTE_MOVE_RPM; point->turn_rpm=ROUTE_TURN_RPM;
    point->work_id=u16(p+16); point->flags=u16(p+18);
}
static uint8_t known_work(uint16_t id)
{ return id>=ROUTE_WORK_QR && id<=ROUTE_WORK_HOME; }
static float work_yaw(const RoutePoint_t *p)
{
    float offset;
    switch(p->work_id) {
    case ROUTE_WORK_QR: offset=work_heading.qr_offset_deg; break;
    case ROUTE_WORK_MATERIAL_1: case ROUTE_WORK_MATERIAL_2: offset=work_heading.material_offset_deg; break;
    case ROUTE_WORK_PROCESSING_1: case ROUTE_WORK_PROCESSING_2: offset=work_heading.processing_offset_deg; break;
    case ROUTE_WORK_STORAGE_1: case ROUTE_WORK_STORAGE_2: offset=work_heading.storage_offset_deg; break;
    case ROUTE_WORK_HOME: offset=work_heading.home_offset_deg; break;
    default: return p->yaw_cdeg*0.01f;
    }
    return wrap(initial_map_yaw+offset);
}
static float navigation_yaw(const RoutePoint_t *p)
{ return route_work_heading_active ? travel_yaw : p->yaw_cdeg*0.01f; }
static RouteResult_t load_route(const uint8_t *p, uint16_t length)
{
    uint16_t count, i;
    uint32_t id;
    if(length<20U) return ROUTE_BAD_LENGTH;
    id=u32(p); count=u16(p+4);
    if(count==0U || count>ROUTE_MAX_POINTS || length!=20U+count*ROUTE_POINT_BYTES) return ROUTE_BAD_LENGTH;
    if(id==0U) return ROUTE_BAD_ID;
    /* Exact duplicate upload never resets/restarts a running or completed route. */
    if(id==route_status.route_id) {
        if(route_length!=length) return ROUTE_CONFLICT;
        for(i=0U;i<length;i++) if(saved_route[i]!=p[i]) return ROUTE_CONFLICT;
        return ROUTE_OK;
    }
    if(Route_IsActive() || Chassis_IsBusy() || Route_AuxIsBusy()) return ROUTE_BUSY;
    if(id<=highest_id) return ROUTE_BAD_ID;
    if(u16(p+6)!=0U || !xy_ok((int32_t)u32(p+8)) ||
       !xy_ok((int32_t)u32(p+12)) || !angle_ok((int32_t)u32(p+16))) return ROUTE_BAD_VALUE;
    for(i=0U;i<count;i++) {
        const uint8_t *q=p+20U+i*ROUTE_POINT_BYTES;
        uint16_t flags=u16(q+18), work=u16(q+16);
        if(!xy_ok((int32_t)u32(q)) || !xy_ok((int32_t)u32(q+4)) || !angle_ok((int32_t)u32(q+8)) ||
           (flags&~ROUTE_POINT_WORK)!=0U || ((flags&ROUTE_POINT_WORK)!=0U ? work==0U : work!=0U))
            return ROUTE_BAD_VALUE;
    }
    /* Commit only after the entire frame and every waypoint passed validation. */
    for(i=0U;i<length;i++) saved_route[i]=p[i];
    route_length=length; highest_id=id; have_last_work=0U; route_work_heading_active=0U;
    route_status.route_id=id; route_status.point_count=count; route_status.point_index=0U;
    route_status.task_code[0]=0;
    route_status.picks=route_status.places=0U;
    route_status.counts_confirmed=0U;
    route_status.confirmed_picks=route_status.confirmed_places=0U;
    route_status.work_id=route_status.phase=route_status.chassis_fault=route_status.fault_address=0U;
    route_status.fault=ROUTE_NO_FAULT;
    route_status.estimated_x_mm=(float)(int32_t)u32(p+8);
    route_status.estimated_y_mm=(float)(int32_t)u32(p+12);
    route_status.map_yaw_deg=(float)(int32_t)u32(p+16)*0.01f;
    route_status.state=ROUTE_READY; route_status.received_routes++;
    route_vision.count=0U; event(1U);
    return ROUTE_OK;
}

RouteResult_t Route_Start(uint32_t route_id)
{
#if !CHASSIS_ROUTE_MODE
    (void)motion_inhibit;(void)route_id;return ROUTE_BAD_STATE;
#else
    IMU_Data_t imu;
    RouteResult_t auxiliary;
    RoutePoint_t p;
    uint16_t i;
    if(route_id!=route_status.route_id || route_id==0U) return ROUTE_BAD_ID;
    if(motion_inhibit || (route_start_area.request_id!=0U &&
       (!route_start_area.acknowledged || route_start_area.pending))) return ROUTE_BAD_STATE;
    if(Route_IsActive()) return ROUTE_OK; /* START retry is idempotent. */
    if(route_status.state!=ROUTE_READY) return ROUTE_BAD_STATE;
    if(Chassis_IsBusy()) return ROUTE_BUSY;
    auxiliary=Route_CheckStart();
    if(auxiliary!=ROUTE_OK) return auxiliary;
    active_config=route_config;
    active_continuous=route_continuous_enabled;
    if(!(active_config.position_tolerance_mm>=1.5f*chassis_heading_config.distance_tolerance_mm &&
         active_config.position_tolerance_mm<=100.0f) ||
       !(active_config.heading_tolerance_deg>=chassis_heading_config.yaw_tolerance_deg &&
         active_config.heading_tolerance_deg<=5.0f) ||
       active_config.work_timeout_ms>3600000U ||
       (chassis_heading_config.imu_yaw_sign!=1 && chassis_heading_config.imu_yaw_sign!=-1)) return ROUTE_BAD_VALUE;
    work_heading=route_work_heading_config;
    if(work_heading.enabled>1U || (work_heading.enabled &&
       (work_heading.turn_rpm==0U || work_heading.turn_rpm>CHASSIS_MAX_RPM ||
        !(absf(work_heading.qr_offset_deg)<=180.0f) || !(absf(work_heading.material_offset_deg)<=180.0f) ||
        !(absf(work_heading.processing_offset_deg)<=180.0f) || !(absf(work_heading.storage_offset_deg)<=180.0f) ||
        !(absf(work_heading.home_offset_deg)<=180.0f)))) return ROUTE_BAD_VALUE;
    if(!IMU_GetData(&imu)) return ROUTE_BAD_STATE;
    imu_sign=chassis_heading_config.imu_yaw_sign;
    if(!IMU_GetAveragedRawYaw(&anchor_raw_yaw)) anchor_raw_yaw=imu.angle_deg[2];
    initial_map_yaw=anchor_map_yaw=route_status.map_yaw_deg;
    travel_yaw=anchor_map_yaw; route_work_heading_active=0U;
    if(work_heading.enabled) {
        for(i=0U;i<route_status.point_count;i++) {
            point_at(i,&p);
            if((p.flags & ROUTE_POINT_WORK) && known_work(p.work_id)) { route_work_heading_active=1U; break; }
        }
    }
    fine_tune.accepted=0U;
    stop_goal.valid=0U;
    route_status.state=ROUTE_RUNNING; route_status.phase=0U;
    event(2U); return ROUTE_OK;
#endif
}

uint8_t Route_CanReturnWhileParking(void)
{
    RoutePoint_t point;
    uint16_t i=(uint16_t)(route_status.point_index+1U);
    if(route_status.state!=ROUTE_WAIT_WORK || i>=route_status.point_count) return 0U;
    for(;i<route_status.point_count;i++) {
        point_at(i,&point);
        if((point.flags & ROUTE_POINT_WORK) && point.work_id!=ROUTE_WORK_HOME) return 0U;
    }
    return 1U;
}
static void finish_route(void)
{
    if(Route_AuxIsBusy()) return;
    route_status.state=ROUTE_DONE; route_status.completed_routes++; event(5U);
}
static void next_point(void)
{
    fine_tune.accepted=0U;
    if(stop_goal.valid && stop_goal.point_index==route_status.point_index) stop_goal.valid=0U;
    route_status.completed_points++; event(8U);
    route_status.point_index++; route_status.work_id=0U; route_status.phase=0U;
    route_status.state=ROUTE_RUNNING;
    if(route_status.point_index==route_status.point_count) finish_route();
}
RouteResult_t Route_CompleteWork(uint32_t id, uint16_t index, uint8_t success)
{
    if(id!=route_status.route_id || id==0U) return ROUTE_BAD_ID;
    if(success>1U) return ROUTE_BAD_VALUE;
    if(have_last_work && last_work_id==id && last_work_index==index)
        return last_work_result==success ? ROUTE_OK : ROUTE_CONFLICT;
    if(route_status.state!=ROUTE_WAIT_WORK || index!=route_status.point_index) return ROUTE_BAD_STATE;
    if(success && route_status.phase==ROUTE_PHASE_FINE_TUNE) return ROUTE_BUSY;
    if(!Route_WorkMayComplete(id,index,success)) return ROUTE_BUSY;
    have_last_work=1U; last_work_id=id; last_work_index=index; last_work_result=success;
    if(!success) route_fail(ROUTE_WORK_FAILED);
    else next_point();
    return ROUTE_OK;
}

__weak void Route_OnWork(uint32_t id, uint16_t index, uint16_t work)
{ (void)id; (void)index; (void)work; }
__weak void Route_OnVision(const RouteVision_t *vision) { (void)vision; }
__weak uint8_t Route_AuxIsBusy(void) { return 0U; }
__weak RouteResult_t Route_CheckStart(void) { return ROUTE_OK; }
__weak RouteResult_t Route_CheckFineTune(void) { return ROUTE_OK; }
__weak RouteResult_t Route_PrepareStartPose(void) { return ROUTE_OK; }
__weak uint8_t Route_WorkMayComplete(uint32_t id, uint16_t index, uint8_t success)
{ (void)id; (void)index; (void)success; return 1U; }
__weak void Route_OnStop(void) {}
__weak RouteResult_t Route_OnAuxCommand(uint8_t type, const uint8_t *p, uint16_t length)
{ (void)type; (void)p; (void)length; return ROUTE_BAD_TYPE; }

static void finish_fine_tune(const IMU_Data_t *imu)
{
    if(route_vision.confidence==1000U) {
        RoutePoint_t goal;
        point_at(route_status.point_index,&goal);
        route_status.estimated_x_mm=(float)goal.x_mm;
        route_status.estimated_y_mm=(float)goal.y_mm;
        anchor_raw_yaw=imu->angle_deg[2];
        anchor_map_yaw=route_work_heading_active ? work_yaw(&goal) : goal.yaw_cdeg*0.01f;
        route_status.map_yaw_deg=travel_yaw=anchor_map_yaw;
    }
    route_status.phase=4U;
}

static RouteResult_t vision_message(const uint8_t *p, uint16_t length, uint16_t sequence)
{
    RouteVision_t v;
    RouteResult_t safe;
    IMU_Data_t imu;
    if(length!=20U) return ROUTE_BAD_LENGTH;
    if(u32(p)!=route_status.route_id || !route_status.route_id) return ROUTE_BAD_ID;
    if(route_status.state!=ROUTE_WAIT_WORK || u16(p+4)!=route_status.point_index ||
       u16(p+6)!=route_status.work_id || motion_inhibit) return ROUTE_BAD_STATE;
    if(route_status.phase==ROUTE_PHASE_FINE_TUNE || Chassis_IsBusy()) return ROUTE_BUSY;

    v.route_id=u32(p); v.point_index=u16(p+4); v.work_id=u16(p+6);
    v.dx_mm=(int32_t)u32(p+8); v.dy_mm=(int32_t)u32(p+12);
    v.dyaw_cdeg=(int16_t)u16(p+16); v.confidence=u16(p+18);
    if(!known_work(v.work_id) || v.confidence>1000U ||
       v.dx_mm < -FINE_TUNE_TRANSLATION_LIMIT_MM || v.dx_mm>FINE_TUNE_TRANSLATION_LIMIT_MM ||
       v.dy_mm < -FINE_TUNE_TRANSLATION_LIMIT_MM || v.dy_mm>FINE_TUNE_TRANSLATION_LIMIT_MM ||
       v.dyaw_cdeg < -FINE_TUNE_YAW_LIMIT_CDEG || v.dyaw_cdeg>FINE_TUNE_YAW_LIMIT_CDEG)
        return ROUTE_BAD_VALUE;
    if(fine_tune.accepted && fine_tune.sequence==sequence)
        return route_vision.dx_mm==v.dx_mm && route_vision.dy_mm==v.dy_mm &&
               route_vision.dyaw_cdeg==v.dyaw_cdeg && route_vision.confidence==v.confidence ?
               ROUTE_OK : ROUTE_CONFLICT;
    if(!v.confidence) return ROUTE_OK;
    safe=Route_CheckFineTune();
    if(safe!=ROUTE_OK) return safe;
    if(chassis_heading_config.imu_yaw_sign!=imu_sign || !IMU_GetData(&imu)) return ROUTE_BAD_STATE;

    v.tick=HAL_GetTick(); v.count=route_vision.count+1U;
    route_vision=v;
    fine_tune.sequence=sequence; fine_tune.accepted=1U;
    fine_tune.step=fine_tune.moving=0U;
    route_status.map_yaw_deg=map_heading(imu.angle_deg[2]);
    if(v.dyaw_cdeg > 30 || v.dyaw_cdeg < -30 ||
       absf((float)v.dx_mm)>=FINE_TUNE_MIN_TRANSLATION_MM ||
       absf((float)v.dy_mm)>=FINE_TUNE_MIN_TRANSLATION_MM) route_status.phase=ROUTE_PHASE_FINE_TUNE;
    else finish_fine_tune(&imu);
    Route_OnVision(&v);
    return ROUTE_OK;
}

static RouteResult_t display_message(uint8_t type,const uint8_t *p,uint16_t length)
{
    uint8_t group,i,colors=0U;
    if(length!=(type==TYPE_TASK_CODE ? 19U : 6U)) return ROUTE_BAD_LENGTH;
    if(!route_status.route_id || u32(p)!=route_status.route_id) return ROUTE_BAD_ID;
    if(!Route_IsActive() && route_status.state!=ROUTE_DONE) return ROUTE_BAD_STATE;
    p+=4;
    if(type==TYPE_CORRECT_COUNTS) {
        if(!route_status.task_code[0]) return ROUTE_BAD_STATE;
        if(p[0]>route_status.picks || p[1]>route_status.places) return ROUTE_BAD_VALUE;
        route_status.confirmed_picks=p[0];
        route_status.confirmed_places=p[1];
        route_status.counts_confirmed=1U;
        return ROUTE_OK;
    }
    for(group=0U;group<4U;group++) {
        uint8_t mask=0U;
        if(group && p[group*4U-1U]!='+') return ROUTE_BAD_VALUE;
        for(i=0U;i<3U;i++) {
            uint8_t digit=p[group*4U+i],bit;
            if(digit<'1' || digit>((group&1U) ? '3' : '6')) return ROUTE_BAD_VALUE;
            bit=(uint8_t)(1U<<(digit-'1'));
            if(mask&bit) return ROUTE_BAD_VALUE;
            mask|=bit;
        }
        if(group==0U) colors=mask;
        if(group==2U && colors!=mask) return ROUTE_BAD_VALUE;
    }
    if(route_status.task_code[0]) {
        for(i=0U;i<15U;i++) if(route_status.task_code[i]!=p[i]) return ROUTE_CONFLICT;
        return ROUTE_OK;
    }
    if(!Route_IsActive()) return ROUTE_BAD_STATE;
    for(i=0U;i<15U;i++) route_status.task_code[i]=(char)p[i];
    route_status.task_code[15]=0;
    return ROUTE_OK;
}

static void dispatch(void)
{
    uint8_t type=frame[3];
    uint16_t length=u16(frame+6), sequence=u16(frame+4);
    const uint8_t *p=frame+8;
    RouteResult_t code=ROUTE_BAD_TYPE;
    if(!CHASSIS_ROUTE_MODE && (type==TYPE_UPLOAD || type==TYPE_UPLOAD_FOR_AREA ||
       type==TYPE_AREA_ACK || type==TYPE_WORK_DONE || type==TYPE_VISION)) {
        report(0x80U,sequence,type,ROUTE_BAD_STATE);
        return;
    }
    switch(type) {
    case TYPE_TASK_CODE:
    case TYPE_CORRECT_COUNTS:
        code=display_message(type,p,length);
        break;
    case TYPE_TRIM_COMMAND:
#if CHASSIS_TRIM_ENABLED
        if(motion_inhibit && ChassisTrim_IsActive()) Route_Stop();
        code=ChassisTrim_Command(p,length,sequence);
#else
        code=ROUTE_BAD_STATE;
#endif
        break;
    case TYPE_UPLOAD://接收上位机下发的完整路线航点阵列
        code=route_start_area.request_id!=0U?ROUTE_BAD_STATE:load_route(p,length);
        break;
    case TYPE_AREA_ACK:
        if(length!=8U) code=ROUTE_BAD_LENGTH;
        else if(p[5]!=0U || p[6]!=0U || p[7]!=0U) code=ROUTE_BAD_VALUE;
        else if(u32(p)==0U || u32(p)!=route_start_area.request_id || p[4]!=route_start_area.area) code=ROUTE_BAD_ID;
        else if(!route_start_area.pending && !route_start_area.acknowledged) code=ROUTE_BAD_STATE;
        else { route_start_area.acknowledged=1U; code=ROUTE_OK; }
        break;
    case TYPE_UPLOAD_FOR_AREA:
        if(length<24U) code=ROUTE_BAD_LENGTH;
        else if(u32(p)==0U || u32(p)!=route_start_area.request_id) code=ROUTE_BAD_ID;
        else if(!route_start_area.acknowledged ||
                (!route_start_area.pending && u32(p+4)!=route_status.route_id)) code=ROUTE_BAD_STATE;
        else {
            code=load_route(p+4,(uint16_t)(length-4U));
            if(code==ROUTE_OK) route_start_area.pending=0U;
        }
        break;
    case TYPE_START://启动循迹任务
			code=length==4U ? Route_Start(u32(p)) : ROUTE_BAD_LENGTH; break;
    case TYPE_STOP:
        if(length!=4U) code=ROUTE_BAD_LENGTH;
        else if(u32(p)!=0U && u32(p)!=route_status.route_id) code=ROUTE_BAD_ID;
        else { Route_Stop(); code=ROUTE_OK; }
        break;
    case TYPE_WORK_DONE:
        if(length!=8U) code=ROUTE_BAD_LENGTH;
        else if(p[7]!=0U) code=ROUTE_BAD_VALUE;
        else code=Route_CompleteWork(u32(p),u16(p+4),p[6]);
        break;
    case TYPE_STATUS: code=length==0U?ROUTE_OK:ROUTE_BAD_LENGTH; 
		    break;
    case TYPE_VISION: //保存视觉反馈的目标 X、Y、Yaw 偏移量并触发回调
        code=vision_message(p,length,sequence);
        break;
    default: code=Route_OnAuxCommand(type,p,length); break;
    }
    if(code==ROUTE_BAD_VALUE) route_status.value_errors++;
    if(code==ROUTE_BAD_LENGTH) route_status.length_errors++;
    report(0x80U,sequence,type,(uint8_t)code);
}

static void drop(uint16_t count)
{
    uint16_t i;
    used=(uint16_t)(used-count);
    for(i=0U;i<used;i++) frame[i]=frame[i+count];
}
static void parse_byte(uint8_t b)
{
    uint16_t length, total;
    if(used==FRAME_BYTES) drop(1U);
    frame[used++]=b;
    while(used>=2U) {
        if(frame[0]!=0xA5U || frame[1]!=0x5AU) { drop(1U); continue; }
        if(used<8U) return;
        length=u16(frame+6);
        if(frame[2]!=1U || length>ROUTE_MAX_PAYLOAD) {
            route_status.length_errors++; drop(1U); continue;
        }
        total=(uint16_t)(length+10U);
        if(used<total) return;
        if(Route_CRC16(frame+2,(uint16_t)(length+6U))!=u16(frame+total-2U)) {
            route_status.crc_errors++; drop(1U); continue;
        }
        route_status.frames++; dispatch(); drop(total);
    }
}

static void update_leg_pose(void)//推算航迹
{
    float dx,dy,yaw=leg_yaw;
    if(route_status.phase==1U || route_status.phase==6U) yaw=wrap(yaw+chassis_heading.turned_deg*0.5f);
    body_to_map(chassis_heading.forward_mm,chassis_heading.left_mm,yaw,&dx,&dy);
    route_status.estimated_x_mm+=dx; route_status.estimated_y_mm+=dy;
}
/* Shift the stop target along its approach and keep odometry measured. */
static void route_stop_target(float from_x,float from_y,float *x,float *y)
{
    float dx=*x-from_x, dy=*y-from_y, squared=dx*dx+dy*dy;
    float distance, fraction;
    uint8_t i;
    if(squared<=ROUTE_STOP_COMPENSATION_THRESHOLD_MM*ROUTE_STOP_COMPENSATION_THRESHOLD_MM) return;
    /* The L1 norm bounds the distance closely enough for four square-root steps. */
    distance=absf(dx)+absf(dy);
    for(i=0U;i<4U;i++) distance=0.5f*(distance+squared/distance);
    fraction=ROUTE_STOP_COMPENSATION_MM/distance;
    *x-=dx*fraction;
    *y-=dy*fraction;
}

/* A batch ends at a work point or at a change of requested chassis heading.
 * Body XY nodes preserve the map polyline; the controller blends at corners. */
static uint8_t start_path(const RoutePoint_t *first)
{
    RoutePoint_t p;
    uint16_t i, end=route_status.point_index;
    float s=sine(leg_yaw), c=sine(leg_yaw+90.0f), dx,dy,x,y;
    float previous_x=route_status.estimated_x_mm, previous_y=route_status.estimated_y_mm;
    if(!active_continuous || !Chassis_PathBuild()) return 0U;
    if(!(first->flags & ROUTE_POINT_WORK)) {
        while(end+1U<route_status.point_count) {
            point_at((uint16_t)(end+1U),&p);
            if(!route_work_heading_active && absf(wrap(p.yaw_cdeg*0.01f-first->yaw_cdeg*0.01f))>0.01f) break;
            dx=p.x_mm-route_status.estimated_x_mm; dy=p.y_mm-route_status.estimated_y_mm;
            if(absf(c*dx+s*dy)>CHASSIS_MAX_DISTANCE_MM || absf(-s*dx+c*dy)>CHASSIS_MAX_DISTANCE_MM) break;
            end++;
            if(p.flags & ROUTE_POINT_WORK) break;
        }
    }
    for(i=route_status.point_index;i<=end;i++) {
        point_at(i,&p);
        x=(float)p.x_mm; y=(float)p.y_mm;
        if(i==end) route_stop_target(previous_x,previous_y,&x,&y);
        dx=x-route_status.estimated_x_mm; dy=y-route_status.estimated_y_mm;
        if(!Chassis_PathAppend(c*dx+s*dy,-s*dx+c*dy,p.move_rpm,i)) return 0U;
        previous_x=x; previous_y=y;
    }
    path_base_x=route_status.estimated_x_mm; path_base_y=route_status.estimated_y_mm;
    if(Chassis_PathStart()!=CHASSIS_OK) return 0U;
    Chassis_HeadingSetTargetRawYaw(map_to_raw_heading(route_status.target_yaw_deg));
    stop_goal.x_mm=previous_x; stop_goal.y_mm=previous_y;
    stop_goal.point_index=end; stop_goal.valid=1U;
    route_status.phase=5U;
    return 1U;
}
static void execute_fine_tune(void)
{
    IMU_Data_t imu;
    if(motion_inhibit) { Route_Stop(); return; }
    if(!IMU_GetData(&imu)) { route_fail(ROUTE_IMU_LOST); return; }
    if(chassis_heading_config.imu_yaw_sign!=imu_sign) { route_fail(ROUTE_START_FAILED); return; }
    if(Route_CheckFineTune()!=ROUTE_OK) { route_fail(ROUTE_WORK_FAILED); return; }
    route_status.map_yaw_deg=map_heading(imu.angle_deg[2]);

    if(fine_tune.moving) {
        float dx,dy,yaw=leg_yaw;
        Chassis_Task();
        if(chassis_motion.state==CHASSIS_FAULT) { route_fail(ROUTE_CHASSIS_FAULT); return; }
        if(chassis_motion.state==CHASSIS_STOPPED) { Route_Stop(); return; }
        if(chassis_motion.state!=CHASSIS_DONE) return;
        if(fine_tune.step==1U) {
            yaw=wrap(leg_yaw+chassis_heading.turned_deg*0.5f);
            travel_yaw=route_status.map_yaw_deg;
        }
        body_to_map(chassis_heading.forward_mm,chassis_heading.left_mm,yaw,&dx,&dy);
        route_status.estimated_x_mm+=dx; route_status.estimated_y_mm+=dy;
        fine_tune.moving=0U;
    }

    while(fine_tune.step<2U) {
        ChassisResult_t result;
        leg_yaw=route_status.map_yaw_deg;
        if(fine_tune.step++==0U) {
            if(route_vision.dyaw_cdeg>=-30 && route_vision.dyaw_cdeg<=30) continue;
            result=Chassis_FineTune(CHASSIS_FINE_YAW,route_vision.dyaw_cdeg*0.01f,FINE_TUNE_TURN_RPM);
        } else {
            float forward=(float)route_vision.dx_mm, left=(float)route_vision.dy_mm;
            if(absf(forward)<FINE_TUNE_MIN_TRANSLATION_MM) forward=0.0f;
            if(absf(left)<FINE_TUNE_MIN_TRANSLATION_MM) left=0.0f;
            if(forward!=0.0f && left!=0.0f)
                result=Chassis_FineTuneXY(forward,left,CHASSIS_FINE_MOVE_RPM);
            else if(forward!=0.0f)
                result=Chassis_FineTune(CHASSIS_FINE_FORWARD,forward,CHASSIS_FINE_MOVE_RPM);
            else if(left!=0.0f)
                result=Chassis_FineTune(CHASSIS_FINE_LEFT,left,CHASSIS_FINE_MOVE_RPM);
            else continue;
        }
        if(result!=CHASSIS_OK) {
            route_fail(chassis_motion.state==CHASSIS_FAULT ? ROUTE_CHASSIS_FAULT : ROUTE_START_FAILED);
            return;
        }
        fine_tune.moving=1U;
        return;
    }
    finish_fine_tune(&imu);
}

static void execute(void)//
{
    IMU_Data_t imu;
    RoutePoint_t goal;
    float dx,dy,f,l,yaw_error,s,c,amount;
    ChassisResult_t result;
    uint8_t have_stop_goal;
    if(!Route_IsActive()) return;
    if(route_status.point_index==route_status.point_count) { finish_route(); return; }
    if(route_status.state==ROUTE_WAIT_WORK) {
        if(active_config.work_timeout_ms!=0U &&
           (uint32_t)(HAL_GetTick()-work_started)>=active_config.work_timeout_ms) route_fail(ROUTE_WORK_TIMEOUT);
        else if(route_status.phase==ROUTE_PHASE_FINE_TUNE) execute_fine_tune();
        return;
    }
    if(IMU_GetData(&imu)) route_status.map_yaw_deg=map_heading(imu.angle_deg[2]);
    else if(route_status.phase!=5U) {
        route_fail(ROUTE_IMU_LOST); return;
    }
    if(chassis_heading_config.imu_yaw_sign!=imu_sign) { route_fail(ROUTE_START_FAILED); return; }
    if(route_status.phase!=0U) {
        Chassis_Task();
        if(route_status.phase==5U) {
            body_to_map(chassis_heading.forward_mm,chassis_heading.left_mm,leg_yaw,&dx,&dy);
            route_status.estimated_x_mm=path_base_x+dx;
            route_status.estimated_y_mm=path_base_y+dy;
            while(route_status.point_index<chassis_path.route_index) {
                event(3U); next_point(); route_status.phase=5U;
            }
            point_at(route_status.point_index,&goal);
            route_status.target_x_mm=(float)goal.x_mm; route_status.target_y_mm=(float)goal.y_mm;
            route_status.target_yaw_deg=navigation_yaw(&goal);
        }
        if(chassis_motion.state==CHASSIS_FAULT) {
            route_fail(route_status.phase==5U && chassis_motion.fault==CHASSIS_IMU_OFFLINE ?
                       ROUTE_IMU_LOST : ROUTE_CHASSIS_FAULT);
            return;
        }
        if(chassis_motion.state==CHASSIS_STOPPED) { Route_Stop(); return; }
        if(chassis_motion.state!=CHASSIS_DONE) return;
        if(route_status.phase!=5U) update_leg_pose();
        if(route_status.phase==6U) travel_yaw=work_target_yaw;
        route_status.phase=0U;
    }
    point_at(route_status.point_index,&goal);
    route_status.target_x_mm=(float)goal.x_mm; route_status.target_y_mm=(float)goal.y_mm;
    route_status.target_yaw_deg=navigation_yaw(&goal);
    have_stop_goal=(uint8_t)(stop_goal.valid && stop_goal.point_index==route_status.point_index);
    dx=(have_stop_goal?stop_goal.x_mm:(float)goal.x_mm)-route_status.estimated_x_mm;
    dy=(have_stop_goal?stop_goal.y_mm:(float)goal.y_mm)-route_status.estimated_y_mm;
    /* Mission work alignment happens AFTER arrival, not before the approach.
     * Never announce WAIT_WORK or accept completion while this turn is active. */
    if(route_work_heading_active && (goal.flags & ROUTE_POINT_WORK) &&
       dx*dx+dy*dy<=active_config.position_tolerance_mm*active_config.position_tolerance_mm) {
        work_target_yaw=work_yaw(&goal);
        route_status.target_yaw_deg=work_target_yaw;
        yaw_error=wrap(work_target_yaw-route_status.map_yaw_deg);
        if(yaw_error== -180.0f) yaw_error=180.0f;
        if(absf(yaw_error)>active_config.heading_tolerance_deg) {
            leg_yaw=route_status.map_yaw_deg;
            route_status.phase=6U;
            result=Chassis_TurnRelative(yaw_error,known_work(goal.work_id)?work_heading.turn_rpm:goal.turn_rpm);
            if(result!=CHASSIS_OK) route_fail(ROUTE_START_FAILED);
            return;
        }
        if(Route_AuxIsBusy()) return;
        travel_yaw=work_target_yaw;
        route_status.work_id=goal.work_id; route_status.phase=4U;
        route_status.state=ROUTE_WAIT_WORK; work_started=HAL_GetTick();
        event(3U); event(4U); Route_OnWork(route_status.route_id,route_status.point_index,goal.work_id);
        return;
    }
    yaw_error=wrap(route_status.target_yaw_deg-route_status.map_yaw_deg);
    if(yaw_error== -180.0f) yaw_error=180.0f;
    leg_yaw=route_status.map_yaw_deg;
    /* Orient to the waypoint's map heading first, then use that heading
     * for both the translation frame and the IMU hold target. */
    if(absf(yaw_error)>active_config.heading_tolerance_deg) {
        route_status.phase=1U; result=Chassis_TurnRelative(yaw_error,goal.turn_rpm);
    } else {
        if(dx*dx+dy*dy<=active_config.position_tolerance_mm*active_config.position_tolerance_mm) {
            if((goal.flags&ROUTE_POINT_WORK)!=0U && Route_AuxIsBusy()) return;
            event(3U);
            if((goal.flags&ROUTE_POINT_WORK)!=0U) {
                route_status.work_id=goal.work_id; route_status.phase=4U;
                route_status.state=ROUTE_WAIT_WORK; work_started=HAL_GetTick();
                event(4U); Route_OnWork(route_status.route_id,route_status.point_index,goal.work_id);
            } else next_point();
            return;
        }
        leg_yaw=route_status.target_yaw_deg;
        if(!have_stop_goal) {
            if(start_path(&goal)) return;
            stop_goal.x_mm=(float)goal.x_mm; stop_goal.y_mm=(float)goal.y_mm;
            route_stop_target(route_status.estimated_x_mm,route_status.estimated_y_mm,
                              &stop_goal.x_mm,&stop_goal.y_mm);
            stop_goal.point_index=route_status.point_index; stop_goal.valid=1U;
            dx=stop_goal.x_mm-route_status.estimated_x_mm;
            dy=stop_goal.y_mm-route_status.estimated_y_mm;
        }
        s=sine(leg_yaw); c=sine(leg_yaw+90.0f);
        f=c*dx+s*dy; l=-s*dx+c*dy;
        if(absf(f)>=absf(l)) {
            amount=f; route_status.phase=2U;
        } else { amount=l; route_status.phase=3U; }
        if(amount>CHASSIS_MAX_DISTANCE_MM) amount=CHASSIS_MAX_DISTANCE_MM;
        else if(amount< -CHASSIS_MAX_DISTANCE_MM) amount=-CHASSIS_MAX_DISTANCE_MM;
        result=route_status.phase==2U?Chassis_MoveForwardHold(amount,goal.move_rpm):Chassis_MoveLeftHold(amount,goal.move_rpm);
        if(result==CHASSIS_OK)
            Chassis_HeadingSetTargetRawYaw(map_to_raw_heading(route_status.target_yaw_deg));
    }
    if(result!=CHASSIS_OK) route_fail(ROUTE_START_FAILED);
}

void Route_Task(void)//从 rx_queue 中把新字节读出，送入 parse_byte 函数
{
    uint16_t budget;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(rx_broken) { rx_tail=rx_head; rx_broken=0U; used=0U; }
    __set_PRIMASK(key);
    if(used!=0U && rx_head==rx_tail &&
       (uint32_t)(HAL_GetTick()-route_status.last_rx_tick)>PARTIAL_TIMEOUT_MS) {
        used=0U; route_status.partial_timeouts++;
    }
    for(budget=0U;budget<512U;budget++) {
        uint8_t b;
        key=__get_PRIMASK(); __disable_irq();
        if(rx_broken) { rx_tail=rx_head; rx_broken=0U; used=0U; }
        if(rx_tail==rx_head) { __set_PRIMASK(key); break; }
        b=rx_queue[rx_tail]; rx_tail=(uint16_t)((rx_tail+1U)&(ROUTE_RX_QUEUE_SIZE-1U));
        __set_PRIMASK(key); parse_byte(b);
    }
    if(route_start_area.pending && !route_start_area.acknowledged &&
       (uint32_t)(HAL_GetTick()-route_start_area.last_tx_tick)>=AREA_RETRY_MS) send_start_area();
#if CHASSIS_TRIM_ENABLED
    if(motion_inhibit && ChassisTrim_IsActive()) Route_Stop();
    else ChassisTrim_Task();
#endif
    execute();
}
