#ifndef VISION_CMD_H_
#define VISION_CMD_H_

#include <stdint.h>
#include "coord_tf.h"
#include "vision_comm.h"

/* Called once per control cycle after localization update.
 * Complete validated frames are drained from vision_comm's FIFO.
 * 0x21: zone index; 0x22: QR search relative motion.
 * 0x31/0x33: int16 X,Y + uint16 CAR TRAY SLOT + float yaw (14-byte frame).
 * Coordinates stay continuous; the mission station selects the permitted FSM.
 * Legacy 0x42/0x44 never start mechanical actions.
 */
enum
{
    CMD_OK = 0,
    CMD_BUSY,
    CMD_BAD,
    CMD_STALE,
    CMD_UNCAL
};

/* 未自动执行的命令仍由后续任务读取cmd_code/cmd_data并清除cmd_new。 */
extern volatile uint8_t cmd_new;
extern volatile uint8_t cmd_busy;
extern volatile uint8_t cmd_code;
extern volatile uint8_t cmd_data[VISION_COMM_PAYLOAD_SIZE];
extern volatile uint8_t cmd_err;
extern volatile uint8_t fail_code;
extern volatile uint8_t fail_step;
extern volatile uint32_t fail_cnt;

/* 连续视觉数据及其接收时间，时间单位为微秒。 */
extern volatile Vec3 obj_cam;
extern volatile float obj_gimbal_angle; /* 接收这帧0x33时的云台软件角，度 */
extern volatile Vec3 obj_lock;
extern volatile Vec3 ring_off;
extern volatile Vec3 ring_scan_cam[3];
extern volatile uint32_t ring_scan_us[3];
extern volatile uint16_t ring_id;
extern volatile uint8_t ring_stable;
extern volatile float   ring_yaw;      /* 0x31(14字节帧) 偏航角(度, 正=右偏) */
extern volatile uint8_t ring_yaw_ok;
extern volatile uint32_t ring_yaw_us;
extern volatile uint8_t ring_scan_mask;
extern volatile uint8_t ring_select;
extern volatile uint8_t qr_new;
extern volatile uint32_t obj_cnt;
extern volatile uint32_t ring_cnt;
extern volatile uint32_t obj_us;
extern volatile uint16_t obj_target_index;
extern volatile float   obj_yaw;      /* 0x33(14字节帧) 偏航角(度, 正=右偏) */
extern volatile uint8_t obj_yaw_ok;
extern volatile uint32_t obj_yaw_us;
extern volatile uint8_t obj_flag;
extern volatile uint32_t ring_us;

/* 圆环精定位参数，可在Keil Watch中调整。 */
extern float ring_kp;
extern float ring_spd;
extern float ring_err;

/**
 * @brief 周期处理vision_comm收到的最新一帧。
 * @note 建议与底盘或机构控制任务同周期调用，不能放在串口中断中。
 */
void VisCmd_Update(void);

/**
 * @brief 结束当前一次性命令并解除忙碌。
 * @param response 填完成响应类型；填0只解除忙碌，不发送响应。
 * @note 只能在实际动作结束后调用，不能在刚收到命令时调用。
 */
void VisCmd_Done(uint8_t response);

#endif
