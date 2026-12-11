
/**
* @brief:     达妙电机驱动函数
* @tips:     	达妙电机用速度位置模式时不要与同一个CAN上RM电机的ID重复,达妙电机ID尽量用9以后的，RM电机ID尽量用5-8，一个can尽量不要超过5个电机
* @tips:      初始化时先初始化RM电机再初始化达妙电机，多个达妙电机请放同一个can
**/

/* ===============头文件=========================================*/

#include "DM_MOTOR.h"

motor_t motor[max_num];

/* ===============初始化==========================================*/
/**
************************************************************************
* @brief:      	电机参数初始化
* @param:      	motor_t 电机结构体
* @param:      	id 电机id
************************************************************************
**/
void dm_param_init(motor_t *motor,uint16_t id)
{
	motor->id=id;
}

/**
************************************************************************
* @brief:      	电机CAN初始化
************************************************************************
**/
void dm_can_init()
{
	if(DM_CAN == CAN1)
	{	
		if (RCS_Judge_CAN_Service(CAN1,dm_rx_callback)==0)
				RCS_CANx_Add_Handler(CAN1,dm_rx_callback);	
		RCS_CANx_Config_With_Buffer(CAN1_MAP,CAN1_BAUD);
	}	
	
	if(DM_CAN == CAN2)
	{	
		if (RCS_Judge_CAN_Service(CAN2,dm_rx_callback)==0)
				RCS_CANx_Add_Handler(CAN2,dm_rx_callback);	
		RCS_CANx_Config_With_Buffer(CAN2_MAP,CAN2_BAUD);
	}	
}

/**
************************************************************************
* @brief:      	电机使能
* @param:      	num 电机结构体编号
************************************************************************
**/
void dm_enable(uint8_t num)
{
	uint8_t data[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
	uint16_t id = motor[num].id+POS_MODE;
	RCS_CANx_Send_STDID(DM_CAN,id, 0x08, data);
}

//电机失能
void dm_disable(uint8_t num)
{
	uint8_t data[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
	uint16_t id = motor[num].id+POS_MODE;
	RCS_CANx_Send_STDID(DM_CAN,id, 0x08, data);
}

/**
************************************************************************
* @brief:      	保存电机位置零点
* @param:      	num 电机结构体编号
************************************************************************
**/
void dm_save_pos_zero(uint8_t num)
{
	uint8_t data[8]={0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};
	uint16_t id = motor[num].id+POS_MODE;
	RCS_CANx_Send_STDID(DM_CAN,id, 0x08, data);
}

/**
************************************************************************
* @brief:      	电机初始化封装
************************************************************************
**/
void dm_init()
{
	dm_can_init();
	
	dm_param_init(&motor[Motor1],MOTOR1_ID);
	dm_enable(Motor1);
	dm_save_pos_zero(Motor1);
	
	dm_param_init(&motor[Motor2],MOTOR2_ID);
	dm_enable(Motor2);
	dm_save_pos_zero(Motor2);
	
}



/* ===============速度模式==========================================*/
void dm_spd_ctrl(uint8_t num,float spd)
{
	uint16_t id = motor[num].id+SPD_MODE;
	uint8_t data[4];
	uint8_t *v;
	v=(uint8_t*)&spd;
	
	data[0] = *v;
	data[1] = *(v+1);
	data[2] = *(v+2);
	data[3] = *(v+3);
	
	RCS_CANx_Send_STDID(DM_CAN,id, 0x04, data);
}


/* ===============速度位置模式==========================================*/
void dm_pos_ctrl(uint8_t num,float pos,float spd)
{
	uint16_t id = motor[num].id+POS_MODE;
	uint8_t *pbuf, *vbuf;
	uint8_t data[8];
	
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&spd;
	
	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);
	data[6] = *(vbuf+2);
	data[7] = *(vbuf+3);
	
	RCS_CANx_Send_STDID(DM_CAN,id, 0x08, data);
	
}

void dm_angle_ctrl(uint8_t num,float angle,float spd)
{
	float p=angle/180.0f*3.14159265357f;//pi=3.14159265357f
	dm_pos_ctrl(num,p,spd);
}

/* ===============MIT模式==========================================*/
//具体效果以及kpkd的合适值还未测试
/**
* @param:      	num 电机结构体编号
* @param:      	pos 位置
* @param:      	vel 速度
* @param:      	tor 力矩
* @param:   		kp:	位置比例系数
* @param:   		kd:	位置微分系数
**/
void dm_mit_ctrl(uint8_t num,float pos, float vel, float tor, float kp, float kd)
{
	uint8_t data[8];
	uint16_t id = motor[num].id+MIT_MODE;
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	
	pos_tmp = float_to_uint(pos, -P_MAX, P_MAX, 16);
	vel_tmp = float_to_uint(vel, -V_MAX, V_MAX, 12);
	tor_tmp = float_to_uint(tor, -T_MAX, T_MAX, 12);
	kp_tmp  = float_to_uint(kp,  KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,  KD_MIN, KD_MAX, 12);
	
	data[0] = (pos_tmp >> 8);
	data[1] = pos_tmp;
	data[2] = (vel_tmp >> 4);
	data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	data[4] = kp_tmp;
	data[5] = (kd_tmp >> 4);
	data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	data[7] = tor_tmp;
	
	RCS_CANx_Send_STDID(DM_CAN,id, 0x08, data);
	
}

void dm_mit_ctrl_angle(uint8_t num,float angle,float spd)
{
	float p=angle/180.0f*3.14159265357f;
	dm_mit_ctrl(num,p,spd,3.0f,10,10);
}



/* ===============接收回传==========================================*/
void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
{
	motor->para.id = (rx_data[0])&0x0F;
	motor->para.state = (rx_data[0])>>4;
	motor->para.p_int=(rx_data[1]<<8)|rx_data[2];
	motor->para.v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
	//motor->para.t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
	motor->para.pos = uint_to_float(motor->para.p_int, -P_MAX, P_MAX, 16); // (-12.5,12.5)
	motor->para.vel = uint_to_float(motor->para.v_int, -P_MAX, P_MAX, 12); // (-45.0,45.0)
	//motor->para.tor = uint_to_float(motor->para.t_int, -motor->TMAX, motor->TMAX, 12); // (-18.0,18.0)
	motor->para.Tmos = (float)(rx_data[6]);
	motor->para.Tcoil = (float)(rx_data[7]);
}

uint16_t rx_id;
void dm_rx_callback(RCS_CAN2B_DATA_FM_RX rx_message)
{
		rx_id=(rx_message.Data[0])&0x0F;
	switch (rx_id)
	{
		case MOTOR1_ID: dm_motor_fbdata(&motor[Motor1], rx_message.Data); break;
		case MOTOR2_ID&0x0F: dm_motor_fbdata(&motor[Motor2], rx_message.Data); break;
	}
}



/* ===============辅助函数==========================================*/
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
	/* Converts a float to an unsigned int, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}