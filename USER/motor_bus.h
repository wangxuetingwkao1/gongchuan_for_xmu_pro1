#ifndef MOTOR_BUS_H
#define MOTOR_BUS_H
#include <stdint.h>

/* 七个电机统一选总线：1=CAN1(PA11 RX/PA12 TX)，2=CAN2(PB12 RX/PB13 TX)。
 * 修改后重新编译、烧录；运行中不切换，避免丢失机构上电零位。 */
#ifndef MOTOR_CAN_BUS
#define MOTOR_CAN_BUS 2
#endif

extern const uint8_t motor_can_bus; /* 固件实际总线；面板Q 8330 / Keil Watch。 */
extern volatile uint32_t rm1_rx_us[9], rm1_rx_count[9];
extern volatile uint32_t rm2_rx_us[9], rm2_rx_count[9];
extern volatile int16_t rm1_feedback_current[9], rm2_feedback_current[9];
extern volatile uint8_t rm1_feedback_aux[9], rm2_feedback_aux[9];

#if MOTOR_CAN_BUS == 1
#define MOTOR_BUS_GROUP        CAN_GROUP_1
#define MOTOR_CAN_INIT()       Motor_Init()
#define motor_rx_us            rm1_rx_us
#define motor_rx_count         rm1_rx_count
#define motor_feedback_current rm1_feedback_current
#define motor_feedback_aux     rm1_feedback_aux
#elif MOTOR_CAN_BUS == 2
#define MOTOR_BUS_GROUP        CAN_GROUP_2
#define MOTOR_CAN_INIT()       Motor_Init2()
#define motor_rx_us            rm2_rx_us
#define motor_rx_count         rm2_rx_count
#define motor_feedback_current rm2_feedback_current
#define motor_feedback_aux     rm2_feedback_aux
#else
#error MOTOR_CAN_BUS_must_be_1_or_2
#endif

/* CAN中断会刷新时间戳。先取反馈时间，再读当前时钟，避免无符号相减下溢。
 * 临界超时时若中断刚好写入了新帧，再采一次，绝不循环等待。 */
uint32_t RTOS_Get_RealTime_Us(void);
static inline uint32_t MotorFeedback_AgeUs(uint8_t id)
{
    uint32_t stamp = motor_rx_us[id];
    uint32_t age = RTOS_Get_RealTime_Us() - stamp;
    if (age >= 100000U && motor_rx_us[id] != stamp)
    {
        stamp = motor_rx_us[id];
        age = RTOS_Get_RealTime_Us() - stamp;
    }
    return age;
}
#endif
