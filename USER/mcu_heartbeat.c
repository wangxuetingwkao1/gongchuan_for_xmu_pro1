#include "mcu_heartbeat.h"
#include "vision_comm.h"
#include "rcs.h"
#include "stm32f4xx_flash.h"

/* ==================== 心跳与启动编号参数 ==================== */
#define MCU_HEARTBEAT_PERIOD_US 500000U /* 500ms，INIT/READY/BUSY/FAULT共用一个序号 */
/* F407VE最后两个128KB扇区用于启动日志；工程链接区必须限制在前256KB。
 * 双扇区轮换：擦除备用区时仍保留上一次已提交编号，防止擦除中掉电重复编号。
 * 全片擦除/更换芯片会清除日志；烧录后应重新建立NX连接周期。 */
#define BOOT_BANK_BYTES 0x20000U
#define BOOT_RECORD_BYTES 12U
#define BOOT_RECORD_MAGIC 0xB00710ADU
static const uint32_t boot_bank_address[2] = {0x08040000U, 0x08060000U};
static const uint32_t boot_bank_sector[2] = {FLASH_Sector_6, FLASH_Sector_7};

volatile uint32_t mcu_boot_id, mcu_heartbeat_sequence;
volatile uint8_t mcu_heartbeat_state, mcu_boot_error;
volatile uint32_t mcu_heartbeat_tx_count;
static uint32_t heartbeat_last_us;
static uint8_t heartbeat_sent;

static uint32_t Boot_Read(uint32_t address)
{
    return *(const volatile uint32_t *)address;
}

//@brief 先写编号和反码，最后写提交标志；仅完整提交的记录参与启动计数。
static uint8_t Boot_Write(uint32_t address, uint32_t serial)
{
    if (FLASH_ProgramWord(address, serial) != FLASH_COMPLETE ||
        FLASH_ProgramWord(address + 4U, ~serial) != FLASH_COMPLETE ||
        FLASH_ProgramWord(address + 8U, BOOT_RECORD_MAGIC) != FLASH_COMPLETE)
    {
        return 0U;
    }
    return Boot_Read(address) == serial && Boot_Read(address + 4U) == ~serial &&
           Boot_Read(address + 8U) == BOOT_RECORD_MAGIC;
}

//@brief 扫描两区找到最新记录；区满时擦备用区，保留原区到新记录提交完成。
static uint16_t Boot_Next(void)
{
    uint32_t newest = 0U, free_address[2] = {0U, 0U};
    uint8_t latest_bank = 0U, bank;
    for (bank = 0U; bank < 2U; bank++)
    {
        uint32_t end = boot_bank_address[bank] + BOOT_BANK_BYTES;
        for (uint32_t p = boot_bank_address[bank]; p + BOOT_RECORD_BYTES <= end; p += BOOT_RECORD_BYTES)
        {
            uint32_t serial = Boot_Read(p), inverse = Boot_Read(p + 4U), mark = Boot_Read(p + 8U);
            if (serial == 0xffffffffU && inverse == 0xffffffffU && mark == 0xffffffffU)
            {
                if (!free_address[bank]) free_address[bank] = p;
            }
            else if (mark == BOOT_RECORD_MAGIC && serial != 0U && inverse == ~serial &&
                     (newest == 0U || (int32_t)(serial - newest) > 0))
            {
                newest = serial;
                latest_bank = bank;
            }
        }
    }
    uint32_t serial = newest + 1U;
    if (!serial) serial = 1U;
    bank = latest_bank;
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    if (!free_address[bank])
    {
        bank ^= 1U;
        if (FLASH_EraseSector(boot_bank_sector[bank], VoltageRange_3) != FLASH_COMPLETE)
        {
            FLASH_Lock();
            return 0U;
        }
        free_address[bank] = boot_bank_address[bank];
    }
    uint8_t ok = Boot_Write(free_address[bank], serial);
    FLASH_Lock();
    return ok ? (uint16_t)(((serial - 1U) % 65535U) + 1U) : 0U;
}

void McuHeartbeat_Init(void)
{
    mcu_boot_id = Boot_Next();
    mcu_boot_error = mcu_boot_id == 0U;
    mcu_heartbeat_state = MCU_INIT;
    mcu_heartbeat_sequence = 0U;
    mcu_heartbeat_tx_count = 0U;
    heartbeat_last_us = 0U;
    heartbeat_sent = 0U;
}

uint8_t McuHeartbeat_SendNow(uint8_t state)
{
    uint32_t before = mcu_heartbeat_tx_count;
    heartbeat_sent = 0U;
    McuHeartbeat_Update(state);
    return mcu_heartbeat_tx_count != before;
}

void McuHeartbeat_Update(uint8_t state)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    mcu_heartbeat_state = state <= MCU_FAULT ? state : MCU_FAULT;
    if (!mcu_boot_id || (heartbeat_sent && (uint32_t)(now - heartbeat_last_us) < MCU_HEARTBEAT_PERIOD_US))
    {
        return;
    }
    uint8_t payload[6] = {1U, mcu_heartbeat_state, (uint8_t)mcu_boot_id,
                         (uint8_t)(mcu_boot_id >> 8), (uint8_t)mcu_heartbeat_sequence,
                         (uint8_t)(mcu_heartbeat_sequence >> 8)};
    if (Vision_Comm_Send_Command(0x25U, payload))
    {
        mcu_heartbeat_sequence = (mcu_heartbeat_sequence + 1U) & 0xffffU;
        mcu_heartbeat_tx_count++;
        heartbeat_last_us = now;
        heartbeat_sent = 1U;
    }
}
