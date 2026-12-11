//#include "vision_cmd.h"
//#include "rcs.h"
//#include "action_localization.h"
//#include "mechanism_control.h"

///*
// * 双环航向校准参数：左右环固定间距必须与ring_scan_cam[].y使用相同单位。
// * 参考Yaw按校准位置在场地中的真实方向填写，旋转方向不对时只改TURN_DIR符号。
// */
//#define GYRO_RING_LEFT_INDEX       0U
//#define GYRO_RING_RIGHT_INDEX      2U
//#define GYRO_RING_PAIR_MASK        0x05U
//#define GYRO_RING_SPAN_X           300.0f
//#define GYRO_RING_REF_YAW_DEG      90.0f
//#define GYRO_RING_TURN_DIR         -1.0f
//#define GYRO_RING_DATA_MAX_US      500000U
//#define GYRO_RING_WAIT_MAX_US      5000000U

//float ring_kp = 1.0f;
//float ring_spd = 200.0f;
//float ring_err = 10.0f;

//static uint8_t grab_run;
//static uint8_t gyro_cal_run;
//static uint8_t gyro_cal_turn;
//static float gyro_cal_x;
//static float gyro_cal_y;
//static float gyro_cal_yaw;
//static uint32_t gyro_cal_start_us;
//static uint8_t turn_run;
//static float turn_x;
//static float turn_y;
//static float turn_yaw;
//static float turn_spd;
//static uint8_t ring_good;
//static uint8_t ring_done;
//static uint32_t ring_seen;
//static uint32_t ring_last_us;
//static uint8_t ring_stale;

//static void Fail(uint8_t code, uint8_t step)
//{
//    cmd_err = code;
//    fail_code = code;
//    fail_step = step;
//    fail_cnt++;
//}

//static uint8_t Ring_Pair_Get_Angle(uint32_t now, float *angle)
//{
//    float dy;

//    if ((ring_scan_mask & GYRO_RING_PAIR_MASK) != GYRO_RING_PAIR_MASK) {
//        return 0U;
//    }
//    if ((ring_scan_us[GYRO_RING_LEFT_INDEX] == 0U) ||
//        (ring_scan_us[GYRO_RING_RIGHT_INDEX] == 0U) ||
//        ((uint32_t)(now - ring_scan_us[GYRO_RING_LEFT_INDEX]) >
//         GYRO_RING_DATA_MAX_US) ||
//        ((uint32_t)(now - ring_scan_us[GYRO_RING_RIGHT_INDEX]) >
//         GYRO_RING_DATA_MAX_US) ||
//        (GYRO_RING_SPAN_X <= FLOAT_ZERO)) {
//        return 0U;
//    }

//    dy = ring_scan_cam[GYRO_RING_RIGHT_INDEX].y -
//         ring_scan_cam[GYRO_RING_LEFT_INDEX].y;
//    if (!isfinite(dy)) {
//        return 0U;
//    }

//    *angle = atan2f(dy, GYRO_RING_SPAN_X) * RAD2DEG;
//    return isfinite(*angle) ? 1U : 0U;
//}

//static void Gyro_Ring_Finish(void)
//{
//    Gyro_Set_Z_Reference(GYRO_RING_REF_YAW_DEG);
//    action_localization_pose.yaw = Get_GPS_Action_Z();
//    gyro_cal_run = 0U;
//    gyro_cal_turn = 0U;
//    VisCmd_Done(0U);
//}

//void VisCmd_Run(void)
//{
//    Vec3 base;
//    int16_t angle;
//    float ring_angle;
//    uint32_t now = RTOS_Get_RealTime_Us();
//    uint8_t new_ring = ring_seen != ring_cnt;

//    /* ring_id=0控制平移微调；1/2/3记录三环坐标，左右环还供0x51使用。 */
//    if ((ring_id == 0U) && (ring_cnt != 0U) && (cmd_busy == 0U)) {
//        if (new_ring != 0U) {
//            if ((uint32_t)(ring_us - ring_last_us) > 200000U) {
//                ring_good = 0U;
//                ring_done = 0U;
//            }
//            ring_seen = ring_cnt;
//            ring_last_us = ring_us;
//        }

//        if ((uint32_t)(now - ring_us) > 200000U) {
//            if (ring_stale == 0U) {
//                /* 只记录数据过期，不改变当前机构和底盘行为。 */
//                Fail(CMD_STALE, 0x31U);
//                ring_stale = 1U;
//            }
//        } else if (ring_done == 0U) {
//            ring_stale = 0U;
//            base = Cam_Vec_To_Base(ring_off);
//            if (Action_Ring_Align(base.x, base.y,
//                                  ring_kp, ring_spd, ring_err) == 0U) {
//                ring_good = 0U;
//            } else if (new_ring != 0U) {
//                ring_good = ring_stable != 0U ? (uint8_t)(ring_good + 1U) : 0U;
//                if (ring_good >= 3U) {
//                    Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
//                    ring_done = 1U;
//                }
//            }
//        }
//    }

//    /*
//     * 0x51状态机：等待左右环稳定坐标 -> 根据连线斜率旋转车体
//     * -> 到位后将当前陀螺仪原始角校准到已知场地参考Yaw。
//     */
//    if ((cmd_new != 0U) && (cmd_code == 0x51U)) {
//        if (cmd_data[0] == 0U) {
//            VisCmd_Done(0U);
//        } else {
//            gyro_cal_run = 1U;
//            gyro_cal_turn = 0U;
//            gyro_cal_start_us = now;
//            cmd_new = 0U;
//        }
//    }

//    if (gyro_cal_run != 0U) {
//        if ((uint32_t)(now - gyro_cal_start_us) > GYRO_RING_WAIT_MAX_US) {
//            BaseMove_P2P(0.0f, 0.0f, 0.0f);
//            Fail(CMD_STALE, 0x51U);
//            gyro_cal_run = 0U;
//            gyro_cal_turn = 0U;
//            cmd_new = 0U;
//            cmd_busy = 0U;
//        } else if (gyro_cal_turn != 0U) {
//            if (Action_Localization_P2P(gyro_cal_x, gyro_cal_y,
//                                        gyro_cal_yaw,
//                                        ACTION_MOVE_SPEED_DEFAULT,
//                                        ACTION_ROTATE_SPEED_DEFAULT) != 0U) {
//                Gyro_Ring_Finish();
//            }
//        } else if (Ring_Pair_Get_Angle(now, &ring_angle) != 0U) {
//            if (fabsf(ring_angle) <= ACTION_YAW_ERR_DEG) {
//                Gyro_Ring_Finish();
//            } else {
//                gyro_cal_x = action_localization_pose.x;
//                gyro_cal_y = action_localization_pose.y;
//                gyro_cal_yaw = action_localization_pose.yaw +
//                               GYRO_RING_TURN_DIR * ring_angle;
//                gyro_cal_turn = 1U;
//            }
//        }
//    }

//    /* 0x61为相对偏航角，收到时锁定当前位置和目标Yaw。 */
//    if ((cmd_new != 0U) && (cmd_code == 0x61U)) {
//        angle = (int16_t)((uint16_t)cmd_data[0] |
//                          ((uint16_t)cmd_data[1] << 8));
//        turn_spd = (float)cmd_data[2];
//        if (turn_spd > 0.0f) {
//            turn_x = action_localization_pose.x;
//            turn_y = action_localization_pose.y;
//            turn_yaw = action_localization_pose.yaw + (float)angle;
//            turn_run = 1U;
//            cmd_new = 0U;
//        } else {
//            Fail(CMD_BAD, 0x61U);
//            cmd_new = 0U;
//            cmd_busy = 0U;
//        }
//    }

//    if (turn_run != 0U) {
//        if (Action_Localization_P2P(turn_x, turn_y, turn_yaw,
//                                    ACTION_MOVE_SPEED_DEFAULT,
//                                    turn_spd) != 0U) {
//            turn_run = 0U;
//            VisCmd_Done(VISION_COMM_RESPONSE_ROTATE_DONE);
//        }
//    }

//    /* 现在只自动执行视觉抓取；action=0放置留给三环流程接入。 */
//    if ((cmd_new != 0U) && (cmd_code == 0x44U) && (cmd_data[0] == 1U)) {
//        if (Grab_Start_Vision(obj_lock) != 0U) {
//            grab_run = 1U;
//            cmd_new = 0U;
//        } else {
//            Fail(CMD_UNCAL, 0x44U);
//            cmd_new = 0U;
//            cmd_busy = 0U;
//        }
//    }

//    if (grab_run != 0U) {
//        Grab_Update();
//        if (grab_done != 0U) {
//            grab_done = 0U;
//            grab_run = 0U;
//            VisCmd_Done(VISION_COMM_RESPONSE_CRANE_DONE);
//        }
//    }
//}
