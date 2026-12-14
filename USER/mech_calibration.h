#ifndef MECH_CALIBRATION_H
#define MECH_CALIBRATION_H
#include <stdint.h>
#include "motor_bus.h"
/* 四状态机版：采集模块保留但默认关闭，主循环走 RouteExec/EyeStation。 */
#define MECH_COLLECTION_ONLY 0U
#define MECH_EXT_RANGE_MM    139.98f
#define MECH_LIFT_RANGE_MM   168.45f
#define MECH_BODY_WIDTH_MM   190.0f
#define MECH_BODY_LENGTH_MM  270.0f
extern volatile float mech_body_width, mech_body_length;
#define MECH_CAL_FIELDS 18U
extern volatile uint8_t mech_cal_enabled, mech_cal_stream, mech_cal_axis, mech_cal_state,
    mech_cal_result;
extern volatile uint32_t mech_cal_trial, mech_cal_settle_ms;
extern volatile float mech_cal_target, mech_cal_dead_mm, mech_cal_dead_deg, mech_cal_dead_rpm;
extern volatile float mech_cal_timeout_s;
extern volatile float mech_cal_wheel_rpm_max;
extern volatile uint8_t mech_cal_mode; /* 0位置双环，1独立速度环；保留最近试次模式。 */
extern volatile float mech_cal_speed_rpm;
extern volatile uint32_t mech_cal_speed_ms;
uint8_t MechCal_RequestSpeed(uint8_t axis, float rotor_rpm, uint32_t duration_ms);
uint8_t MechCal_RequestSpeedMask(uint8_t mask, float rotor_rpm, uint32_t duration_ms); /* base_move_node bit0..3, same rpm */
uint8_t MechCal_DriveSpeed(uint8_t axis); /* 返回1表示本周期已处理所选轴，不再算位置环。 */


uint8_t MechCal_Owns(void);
uint8_t MechCal_Enable(uint8_t enable);
uint8_t MechCal_Request(uint8_t axis, uint8_t relative, float value);
uint8_t MechCal_Zero(uint8_t axis);
void MechCal_Keepalive(void);
void MechCal_Stop(void);
uint8_t MechCal_RecordWork(void);
void MechCal_Update(void);
void MechCal_Snapshot(float out[MECH_CAL_FIELDS]);
#endif
