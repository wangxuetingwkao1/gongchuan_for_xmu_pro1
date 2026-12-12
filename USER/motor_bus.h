#ifndef MOTOR_BUS_H
#define MOTOR_BUS_H
#include <stdint.h>

/* 七个电机统一选总线：1=CAN1(PA11 RX/PA12 TX)，2=CAN2(PB12 RX/PB13 TX)。
 * 修改后重新编译、烧录；运行中不切换，避免丢失机构上电零位。 */
#ifndef MOTOR_CAN_BUS
#define MOTOR_CAN_BUS 1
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
#endif
