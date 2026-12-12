#ifndef SCREEN_HMI_H_
#define SCREEN_HMI_H_

#include <stdint.h>
#include "RCS_Pin_Mapping.h"

/* USART HMI Program.s baud rate. */
#define SCREEN_BAUD_RATE   115200U

/* HMI object names, must match the USART HMI project exactly. */
#define SCREEN_OBJ_TASK         "t0"   /* task code, two lines */
#define SCREEN_OBJ_PLACE_COUNT  "n0"   /* place/stack success count (number) */
#define SCREEN_OBJ_GRAB_COUNT   "n1"   /* grab success count (number) */

/* Screen button id: press event uses printh A5 xx 5A. */
#define SCREEN_BTN_START   1U

typedef enum
{
    SCREEN_EVENT_NONE = 0,
    SCREEN_EVENT_BUTTON = 1
} Screen_Event_Type;

typedef struct
{
    uint8_t type;  /* Screen_Event_Type */
    uint8_t id;    /* button id */
} Screen_Event;

/**
 * @brief Initialize the HMI UART and create the low-priority refresh task.
 * @param usart_map UART mapping, normally USART4_MAP (PC10=TX, PC11=RX).
 */
void Screen_Init(RCS_PIN_USART usart_map);

/**
 * @brief Refresh the task code display. Called by the screen task only.
 */
void Screen_Refresh(void);

/** @brief Write and lock the task code; later QR codes are ignored until ClearTaskCode. */
void Screen_SetTaskCode(const char *text);

/** @brief Clear the locked task code and show "--". */
void Screen_ClearTaskCode(void);

/** @brief Set a text object, e.g. Screen_SetText("t4", "READY"). */
void Screen_SetText(const char *object, const char *text);

/** @brief Set a number object, e.g. Screen_SetNumber("n0", 3). */
void Screen_SetNumber(const char *object, int32_t value);

/** @brief Grab success: increment the grab counter on the screen. */
void Screen_ReportGrabSuccess(void);

/** @brief Place/stack success: increment the place counter on the screen. */
void Screen_ReportPlaceSuccess(void);

/** @brief Switch page, e.g. Screen_ShowPage(1). */
void Screen_ShowPage(uint8_t page);

/** @brief Pop one button event. Returns 1 if an event was popped. */
uint8_t Screen_PopEvent(Screen_Event *event);

/* UART4 receive trace, for debugging only. */
#define SCREEN_TRACE_DATA_SIZE 16U
#define SCREEN_TRACE_QUEUE_SIZE 64U
typedef struct
{
    uint32_t seq, time_us;
    uint8_t kind, id, result, length;
    uint8_t data[SCREEN_TRACE_DATA_SIZE];
} Screen_Trace_Record;
typedef struct
{
    uint32_t rx_bytes, frames, bad_tail, event_drops, trace_drops;
    uint8_t last_id, last_result;
} Screen_Trace_Stats;
void Screen_Trace_Service(uint32_t now);
uint8_t Screen_Trace_Pop(Screen_Trace_Record *record);
void Screen_Trace_GetStats(Screen_Trace_Stats *stats);
void Screen_Trace_Handled(uint8_t id, uint8_t result);

/** @brief Screen UART counters. */
uint32_t Screen_GetRxBytes(void);
uint32_t Screen_GetTxCommands(void);
uint32_t Screen_GetTxDrops(void);

#endif
