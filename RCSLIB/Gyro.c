/*@filename: Gyro_Jy901.c
 *@author     ��־ΰ       
 *@brief:     JY901������
 *@date: 2021-1-22
*/

#include "Gyro.h"
/*---------------ȫ�ֱ���-------------*/
static float gryo_z_angle_offset = 0;
static float gryo_z_angle_raw = 0;
static float gryo_x_angle = 0;
static float gryo_y_angle = 0;
static float gryo_z_angle = 0;
static float gryo_z_anglespeed = 0;
volatile uint32_t lat_gyro_stamp;
extern uint32_t RTOS_Get_RealTime_Us(void);
RCS_PIN_USART GYRO_USART_MAP;
/*---------------��̬����-------------*/
static void GYRO_Interrupt(void);
static float Gyro_Limit_Angle(float angle);
/*------------------------------------*/



/**
	@name: Gyro_Init
	@brief: JY901��ʼ��
**/
void Gyro_Init(RCS_PIN_USART USARTx_MAP)
{
	GYRO_USART_MAP=USARTx_MAP;
  RCS_USART_Config(USARTx_MAP.USARTx, USARTx_MAP.GPIOx,USARTx_MAP.GPIO_Pin_Tx,USARTx_MAP.GPIO_Pin_Rx,GYRO_Interrupt ,GYRO_BAUD, GYRO_PRI);
	delay_ms(100);
}

/**
	@name: GYRO_Interrupt
	@brief: �жϽ��ܺ���(ʹ��ʱӳ��ɶ�ӦUSART���жϺ���)
**/
static void GYRO_Interrupt(void)
{
	static uint8_t flag = 0, sum = 0, j = 0;
	static uint8_t receive_str[20] = {0};
	static int counter=0;
	uint8_t receive_char;
	
	if(USART_GetITStatus(GYRO_USART_MAP.USARTx, USART_IT_RXNE) == SET)
	{
		receive_char = RCS_USART_Accept_Char(GYRO_USART_MAP.USARTx);
		if(flag == 1)
		{
				if(j == 9)
				{
					if(receive_char == sum)
					{
						if(receive_str[0] == 0x53)
						{
							gryo_x_angle = (float)((int16_t)(receive_str[2]<<8)|(int16_t)(receive_str[1])) / 32768.0f * 180.0f;
							gryo_y_angle = (float)((int16_t)(receive_str[4]<<8)|(int16_t)(receive_str[3])) / 32768.0f * 180.0f;
							gryo_z_angle_raw = (float)((int16_t)(receive_str[6]<<8)|(int16_t)(receive_str[5])) / 32768.0f * 180.0f;
							if(receive_str[5]>0&&counter<1)
							{
								gryo_z_angle_offset = gryo_z_angle_raw;
								counter++;
							}
							else if(counter)
							{
								gryo_z_angle = gryo_z_angle_raw - gryo_z_angle_offset;  //����Ư
								gryo_z_angle = gryo_z_angle>180.0f?gryo_z_angle-360.0f:gryo_z_angle;
								gryo_z_angle = gryo_z_angle<=-180.0f?gryo_z_angle+360.0f:gryo_z_angle;
							}
						}
						else if(receive_str[0] == 0x52)
                        {
							gryo_z_anglespeed = (float)((int16_t)(receive_str[6]<<8)|(int16_t)(receive_str[5])) / 32768.0f * 2000.0f ;
                            lat_gyro_stamp = RTOS_Get_RealTime_Us();
                        }
					}
					flag = 0;
					sum = 0;
					j = 0;
				}
				else
				{
					receive_str[j] = receive_char;
					sum += receive_char;
					j++;
				}
		}
		if((flag !=1) &&(receive_char == 0x55))            //�����
		{
			flag = 1;  
			sum += 0x55;
		}
	}
	USART_ClearITPendingBit(GYRO_USART_MAP.USARTx, USART_IT_RXNE);
}

void Gyro_Set_Z_Reference(float ref_yaw)
{
	if (!isfinite(ref_yaw))
	{
		return;
	}

	ref_yaw = Gyro_Limit_Angle(ref_yaw);
	gryo_z_angle_offset = gryo_z_angle_raw - ref_yaw;
	gryo_z_angle = ref_yaw;
}

/**
	@name: Get_Gyro_Z
	@brief: ��ȡƫ����
	@return: ƫ����
**/
float Get_Gyro_Z(void)
{
  return gryo_z_angle;
}
/**
	@name: Get_Gyro_Z_AngleSpeed
	@brief: ��ȡƫ����
	@return: ƫ����
**/
float Get_Gyro_Z_AngleSpeed(void)
{
  return gryo_z_anglespeed;
}
/**
	@name: Get_Gyro_X
	@brief: ��ȡ��ת��
	@return: ��ת��
**/
float Get_Gyro_X(void)
{
  return gryo_x_angle;
}

/**
	@name: Get_Gyro_Y
	@brief: ��ȡ������
	@return: ������
**/
float Get_Gyro_Y(void)
{
  return gryo_y_angle;
}

static float Gyro_Limit_Angle(float angle)
{
  angle = fmodf(angle, 360.0f);
  if (angle > 180.0f)
  {
    angle -= 360.0f;
  }
  else if (angle <= -180.0f)
  {
    angle += 360.0f;
  }
  return angle;
}
