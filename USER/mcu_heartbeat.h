#ifndef MCU_HEARTBEAT_H
#define MCU_HEARTBEAT_H
#include <stdint.h>

enum { MCU_INIT = 0, MCU_READY = 1, MCU_BUSY = 2, MCU_FAULT = 3 };

/* 上电只调用一次；必须在机构控制启动前完成Flash启动编号登记。 */
void McuHeartbeat_Init(void);
/* 主循环每周期调用；500ms封帧一次，成功进入视觉发送队列后才增加序号。 */
void McuHeartbeat_Update(uint8_t state);
uint8_t McuHeartbeat_SendNow(uint8_t state); /* 手动发真实心跳，不清序号/启动编号。 */
extern volatile uint32_t mcu_boot_id, mcu_heartbeat_sequence;
extern volatile uint8_t mcu_heartbeat_state, mcu_boot_error;
extern volatile uint32_t mcu_heartbeat_tx_count;
#endif
