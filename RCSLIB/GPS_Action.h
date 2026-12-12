/*@filename: GPS_Action.h
 *@author     ���˹�       
 *@brief:     ����ȫ����λ
 *@date: 2023-7-28
*/
#ifndef _GPS_ACTION_H_
#define _GPS_ACTION_H_

#include "rcs.h"	

#define ACTION_BAUD     115200

extern volatile uint32_t gps_action_rx_count,gps_action_rx_us;
extern volatile float gps_action_raw_x, gps_action_raw_y, gps_action_raw_yaw;
extern const float gps_action_offset_x_mm, gps_action_offset_y_mm;
void GPS_Action_Init(RCS_PIN_USART USARTx_MAP);
float Get_GPS_Action_X(void);
float Get_GPS_Action_Y(void);
float Get_GPS_Action_Z(void);
float Get_GPS_Action_Raw_X(void);
float Get_GPS_Action_Raw_Y(void);
#endif
