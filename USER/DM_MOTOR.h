#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "RCS_MOTOR.h"

#define DM_CAN CAN2

#define P_MAX 50.0f
#define V_MAX 50.0f
#define T_MAX 10.0f//8006设置为20

//mit模式参数
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f

#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPD_MODE			0x200

#define MOTOR1_ID  0x09
#define MOTOR2_ID  0x10

typedef enum
{
    Motor1,
    Motor2,
    Motor3,
    max_num
} motor_num;

// 电机回传信息结构体
typedef struct
{
    int id;
    int state;
    int p_int;
    int v_int;
    int t_int;
    int kp_int;
    int kd_int;
    float pos;
    float vel;
    float tor;
    float Kp;
    float Kd;
    float Tmos;
    float Tcoil;
} motor_fbpara_t;

typedef struct
{
    uint16_t id;
		uint16_t mst_id;
		float    PMAX;		// 位置映射范围
    float    VMAX;		// 速度映射范围
    float    TMAX;		// 扭矩映射范围
    motor_fbpara_t para;
} motor_t;

void dm_param_init(motor_t *motor,uint16_t id);
void dm_can_init();
void dm_enable(uint8_t num);
void dm_disable(uint8_t num);
void dm_save_pos_zero(uint8_t num);
void dm_init();
	
void dm_spd_ctrl(uint8_t num,float spd);
void dm_pos_ctrl(uint8_t num,float pos,float spd);
void dm_angle_ctrl(uint8_t num,float angle,float spd);

void dm_mit_ctrl(uint8_t num,float pos, float vel, float tor, float kp, float kd);
void dm_mit_ctrl_angle(uint8_t num,float angle,float spd);

void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data);
void dm_rx_callback(RCS_CAN2B_DATA_FM_RX rx_message);

float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x_float, float x_min, float x_max, int bits);
#endif