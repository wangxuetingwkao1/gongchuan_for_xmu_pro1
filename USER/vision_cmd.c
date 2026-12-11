#include "vision_cmd.h"
#include "route_exec.h"
#include "eye_link.h"
#include "eye_station.h"
#include "rcs.h"
#include "agv_mission.h"
#include "mechanism_control.h"
#include "screen_hmi.h"

/* 屏幕计数串口测试：收到0x43命令帧时直接加屏幕计数，测试完改为0或删除。 */
#define SCREEN_COUNTER_TEST 0

volatile uint8_t cmd_new;
volatile uint8_t cmd_busy;
volatile uint8_t cmd_code;
volatile uint8_t cmd_data[VISION_COMM_PAYLOAD_SIZE];
volatile uint8_t cmd_err;
volatile uint8_t fail_code;
volatile uint8_t fail_step;
volatile uint32_t fail_cnt;

volatile Vec3 obj_cam;
volatile float obj_gimbal_angle; /* 接收0x33时的云台软件角，单位度。 */
volatile Vec3 obj_lock;
volatile Vec3 ring_off;
volatile Vec3 ring_scan_cam[3];
volatile uint32_t ring_scan_us[3];
volatile uint16_t ring_id;
volatile uint8_t ring_stable;
volatile float   ring_yaw;       /* 0x31(14字节帧)末尾 float32 偏航角(度, 正=右偏) */
volatile uint8_t ring_yaw_ok;    /* 本帧是否带有效yaw */
volatile uint32_t ring_yaw_us;   /* yaw帧时间戳 */
volatile uint8_t ring_scan_mask;
volatile uint8_t ring_select;
volatile uint8_t qr_new;
volatile uint32_t obj_cnt;
volatile uint32_t ring_cnt;
volatile uint32_t obj_us;
volatile uint16_t obj_target_index;   /* 0x33(14B) payload[4..5]: tray slot 1..3 */
volatile float   obj_yaw;        /* 0x33(14字节帧) 偏航角(度, 正=右偏) */
volatile uint8_t obj_yaw_ok;
volatile uint32_t obj_yaw_us;
volatile uint8_t obj_flag;       /* 0x33 第9字节: 保留/稳定标志 */
volatile uint32_t ring_us;

static void VisCmd_Process(const Vision_Comm_Rx *frame,uint32_t now)
{
    /* 0x38 removed: no action, no keepalive refresh. */
    if(frame->function_code==0x38U)return;
    RouteExec_OnRx(now);
    const uint8_t *data=frame->payload;
    uint8_t code=frame->function_code,i;
    if(code==0x81U) {
        qr_new=1U;AgvMission_OnQr(frame->qr_text,frame->qr_length);
        EyeStation_OnQr((const char*)frame->qr_text,frame->qr_length);return;
    }
    if(frame->last_frame_type!=VISION_COMM_FRAME_COMMAND) return;
    if(RouteExec_OnFrame(code,data,frame->payload_len)) return;
    if(code==0x35U) { EyeLink_Frame(code,data,frame->payload_len,now); return; }
    if((code==0x31U)||(code==0x33U)) {
        uint16_t id;
        union {uint32_t u;float f;} yaw;
        if(frame->payload_len!=10U) {cmd_err=CMD_BAD;return;}
        id=(uint16_t)((uint16_t)data[4]|((uint16_t)data[5]<<8));
        yaw.u=(uint32_t)data[6]|((uint32_t)data[7]<<8)|((uint32_t)data[8]<<16)|((uint32_t)data[9]<<24);
        if((id>3U)||!isfinite(yaw.f)) {cmd_err=CMD_BAD;fail_cnt++;return;}
        if(code==0x31U) {
            ring_off.x=(float)(int16_t)((uint16_t)data[0]|((uint16_t)data[1]<<8));
            ring_off.y=(float)(int16_t)((uint16_t)data[2]|((uint16_t)data[3]<<8));
            ring_off.z=0;ring_id=id;ring_yaw=yaw.f;ring_yaw_ok=1U;ring_stable=1U;
            ring_us=ring_yaw_us=now;ring_cnt++;
        } else {
            obj_cam.x=(float)(int16_t)((uint16_t)data[0]|((uint16_t)data[1]<<8));
            obj_cam.y=(float)(int16_t)((uint16_t)data[2]|((uint16_t)data[3]<<8));
            obj_cam.z=0;obj_target_index=id;obj_yaw=yaw.f;obj_yaw_ok=1U;
            obj_gimbal_angle = gimbal_servo.Servo_angle;
            obj_us=obj_yaw_us=now;obj_cnt++;
        }
        cmd_err=CMD_OK;return; /* New actions consume observations in their own steps. */
    }
    if(frame->payload_len!=6U) {cmd_err=CMD_BAD;return;}
#if SCREEN_COUNTER_TEST
    /* 测试用：39 43 xx 00 00 00 00 00 XOR FF，xx=1抓取，2放置，3码垛。 */
    if(code==0x43U) {
        if(data[0]==1U) {
            Screen_ReportGrabSuccess();
            Screen_SetText("t4", "G-TEST");   /* 临时诊断，确认0x43测试分支已执行 */
        } else if((data[0]==2U)||(data[0]==3U)) {
            Screen_ReportPlaceSuccess();
            Screen_SetText("t4", "P-TEST");   /* 临时诊断，确认0x43测试分支已执行 */
        }
        cmd_err=CMD_OK;
        return;
    }
#endif
    cmd_code=code;for(i=0U;i<6U;i++) cmd_data[i]=data[i];
    cmd_busy=0U;cmd_new=0U;cmd_err=CMD_OK;
    /* Legacy full-flow commands disabled in this station-only revision. */
}

void VisCmd_Update(void)
{
    Vision_Comm_Rx frame;uint32_t received_us;
    for(uint8_t n=0;n<8 && Vision_Comm_Pop(&frame,&received_us);n++)
        VisCmd_Process(&frame,received_us);
}

void VisCmd_Done(uint8_t response)
{
    if (cmd_busy == 0U) {
        return;
    }
    if (response != 0U) {
        Vision_Comm_Send_Response((Vision_Comm_Response)response);
    }
    cmd_new = 0U;
    cmd_busy = 0U;
    cmd_err = CMD_OK;
}
