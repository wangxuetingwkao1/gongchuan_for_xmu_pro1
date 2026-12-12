/*@filename: GPS_Action.c
 *@author     ���˹�       
 *@brief:     ����ȫ����λ,֡��200Hz
 *@date: 2023-7-28
*/

#include "GPS_Action.h"

/* 全场定位坐标系→车体坐标系 逆时针旋转角(度)，实测标定用 */
#define ACTION_TO_BODY_ROT_DEG   135.0f

/* 模块已装在车体中心，偏心设0；安装轴方向由上面的旋转角单独处理。 */
#define ACTION_SENSOR_OFFSET_X_MM   0.0f
#define ACTION_SENSOR_OFFSET_Y_MM   0.0f

/* Center-mounted Action: no yaw-dependent lever-arm correction. */
const float gps_action_offset_x_mm = ACTION_SENSOR_OFFSET_X_MM;
const float gps_action_offset_y_mm = ACTION_SENSOR_OFFSET_Y_MM;

/* 定位模块转反后：原始XY先恢复旧方向，再做偏心补偿和场地旋转。 */
#define ACTION_RAW_X_DIR    -1.0f
#define ACTION_RAW_Y_DIR    -1.0f

/*---------------ȫ�ֱ���-------------*/
volatile float gps_action_raw_x = 0;
volatile float gps_action_raw_y = 0;
volatile float gps_action_raw_yaw = 0;
static float xangle = 0;
static float yangle = 0;
static float w_z = 0;
volatile uint32_t gps_action_rx_count,gps_action_rx_us;
RCS_PIN_USART ACTION_GPS_USART_MAP;
/*---------------��̬����-------------*/
static void GPS_Action_Interrupt(void);
/*------------------------------------*/


/**
	@name: GPS_Action_Init
	@brief: ����ȫ����λ��ʼ��
**/
void GPS_Action_Init(RCS_PIN_USART USARTx_MAP)
{
	ACTION_GPS_USART_MAP=USARTx_MAP;
    gps_action_rx_count=0U;gps_action_rx_us=0U;
  RCS_USART_Config(USARTx_MAP.USARTx,USARTx_MAP.GPIOx,USARTx_MAP.GPIO_Pin_Tx,USARTx_MAP.GPIO_Pin_Rx,GPS_Action_Interrupt,115200,0x12);
	delay_ms(100);
}

/**
	@name: GPS_Action_Interrupt
	@brief: �жϽ��ܺ���(ʹ��ʱӳ��ɶ�ӦUSART���жϺ���)
**/
static void GPS_Action_Interrupt(void)
{
	static uint8_t ch;
	static union
	{
		uint8_t date[24];
		float ActVal[6];
	}posture;
	static uint8_t count = 0;
	static uint8_t i = 0;

	if(USART_GetITStatus(ACTION_GPS_USART_MAP.USARTx, USART_IT_RXNE) == SET)
	{
		ch = USART_ReceiveData(ACTION_GPS_USART_MAP.USARTx);	
		switch(count)
	{
		case 0: if(ch==0x0d)
		        {
							count++;
						}
						else
						{
							count=0;
						}
						break;
						
		case 1: if(ch==0x0a)
						{
							i=0;
							count++;
						}
						else if(ch==0x0d);
						else
						{
							count=0;
						}
						break;				
						
	  case 2: posture.date[i]=ch;
						i++;
						if(i>=24)
						{
							i=0;
							count++;
						}
						break;  

		case 3: if(ch==0x0a)
		        {
							count++;
						}
					  else
						{
							count=0;
						}
					  break; 				
						
		case 4: if((ch==0x0d)&&isfinite(posture.ActVal[0])&&isfinite(posture.ActVal[3])&&isfinite(posture.ActVal[4]))
						{
							gps_action_raw_yaw=posture.ActVal[0];
							xangle=posture.ActVal[1];
							yangle=posture.ActVal[2];
							gps_action_raw_x=posture.ActVal[3];
							gps_action_raw_y=posture.ActVal[4];
							w_z=posture.ActVal[5];
                            gps_action_rx_us=RTOS_Get_RealTime_Us();
                            gps_action_rx_count++;
						}
						count=0;
						break;  
						
		default:count=0;
		        break;				
	}
//		USART_ClearITPendingBit(ACTION_GPS_USART_MAP.USARTx, USART_FLAG_RXNE);
	}
}
/**
	@name:  Get_GPS_Action_X
	@brief: ��ȡX����(已旋转到车体系)
	@return: X����
**/
float Get_GPS_Action_X(void)
{
	float rad = ACTION_TO_BODY_ROT_DEG * DEG2RAD;
	float s = sinf(gps_action_raw_yaw * DEG2RAD);
	float c = cosf(gps_action_raw_yaw * DEG2RAD);
	/* 偏心修正：把传感器读数换算回底盘中心(原始坐标系)，再旋转到车体系 */
	/* 模块已置零：报告值相对初始传感器位置，需加回初始杆臂(dx,dy) */
	float center_x = ACTION_RAW_X_DIR * gps_action_raw_x - (ACTION_SENSOR_OFFSET_X_MM * c - ACTION_SENSOR_OFFSET_Y_MM * s) + ACTION_SENSOR_OFFSET_X_MM;
	float center_y = ACTION_RAW_Y_DIR * gps_action_raw_y - (ACTION_SENSOR_OFFSET_X_MM * s + ACTION_SENSOR_OFFSET_Y_MM * c) + ACTION_SENSOR_OFFSET_Y_MM;
	return -(center_x * cosf(rad) + center_y * sinf(rad));
}

/**
	@name:  Get_GPS_Action_Y
	@brief: ��ȡY����(已旋转到车体系)
	@return: Y����
**/
float Get_GPS_Action_Y(void)
{
	float rad = ACTION_TO_BODY_ROT_DEG * DEG2RAD;
	float s = sinf(gps_action_raw_yaw * DEG2RAD);
	float c = cosf(gps_action_raw_yaw * DEG2RAD);
	/* 偏心修正：把传感器读数换算回底盘中心(原始坐标系)，再旋转到车体系 */
	/* 模块已置零：报告值相对初始传感器位置，需加回初始杆臂(dx,dy) */
	float center_x = ACTION_RAW_X_DIR * gps_action_raw_x - (ACTION_SENSOR_OFFSET_X_MM * c - ACTION_SENSOR_OFFSET_Y_MM * s) + ACTION_SENSOR_OFFSET_X_MM;
	float center_y = ACTION_RAW_Y_DIR * gps_action_raw_y - (ACTION_SENSOR_OFFSET_X_MM * s + ACTION_SENSOR_OFFSET_Y_MM * c) + ACTION_SENSOR_OFFSET_Y_MM;
	return -(-center_x * sinf(rad) + center_y * cosf(rad));
}

/**
	@name:  Get_GPS_Action_Z
	@brief: ��ȡƫ����
	@return: ƫ����
**/
float Get_GPS_Action_Z(void)
{
	return gps_action_raw_yaw;
}

/**
	@name:  Get_GPS_Action_Raw_X
	@brief: ��ȡ����X����(原始坐标系,未偏心修正/未旋转)
	@return: X����
**/
float Get_GPS_Action_Raw_X(void)
{
	return gps_action_raw_x;
}

/**
	@name:  Get_GPS_Action_Raw_Y
	@brief: ��ȡ����Y����(原始坐标系,未偏心修正/未旋转)
	@return: Y����
**/
float Get_GPS_Action_Raw_Y(void)
{
	return gps_action_raw_y;
}
