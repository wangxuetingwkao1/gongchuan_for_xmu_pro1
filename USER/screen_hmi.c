#include "screen_hmi.h"
#include <stdio.h>
#include <string.h>
#include "rcs.h"
#include "agv_actions.h"
#include "agv_mission.h"

/*
 * 淘晶驰 T1 串口屏（USART HMI）驱动。
 * 协议：ASCII 指令 + 0xFF 0xFF 0xFF 结束符。
 * 与 OLED 完全独立，OLED 代码不需要改。
 */

#define SCREEN_TX_QUEUE_SIZE     20U
#define SCREEN_CMD_SIZE          48U
#define SCREEN_EVT_QUEUE_SIZE     8U
#define SCREEN_REFRESH_MS       200U
#define SCREEN_BOOT_MS         1200U
#define SCREEN_TASK_PRIO          9U
#define SCREEN_PRI             0x03U

#define SCREEN_CMD_TAIL_0      0xFFU
#define SCREEN_CMD_TAIL_1      0xFFU
#define SCREEN_CMD_TAIL_2      0xFFU

/* 自定义按钮帧：A5 <id> 5A，由上位机按钮的“按下事件”printh 发出。 */
#define SCREEN_BTN_HEAD        0xA5U
#define SCREEN_BTN_TAIL        0x5AU

static OS_STK screen_task_stk[NORMAL_TASK_STK_SIZE];
static RCS_PIN_USART screen_usart;
static volatile uint8_t screen_ready;

/* 发送命令队列：公共接口只入队，真正发送由 screen_task 完成。 */
static char screen_tx_queue[SCREEN_TX_QUEUE_SIZE][SCREEN_CMD_SIZE];
static volatile uint8_t screen_tx_read, screen_tx_write;
static volatile uint32_t screen_tx_drop_count;
static volatile uint32_t screen_tx_count;

/* 触摸按钮事件队列，由串口中断写入。 */
static Screen_Event screen_evt_queue[SCREEN_EVT_QUEUE_SIZE];
static volatile uint8_t screen_evt_read, screen_evt_write;
static volatile uint8_t screen_rx_state, screen_rx_id;
static volatile uint32_t screen_rx_byte_count;

/* UART4诊断队列：中断仅缓存，格式化和上传留在主循环。 */
static Screen_Trace_Record screen_trace_queue[SCREEN_TRACE_QUEUE_SIZE];
static volatile uint8_t screen_trace_read, screen_trace_write;
static uint32_t screen_trace_seq;
static Screen_Trace_Stats screen_trace_stats;
static uint8_t screen_raw_data[SCREEN_TRACE_DATA_SIZE], screen_raw_length;
static uint32_t screen_raw_first_us, screen_raw_last_us;

/* 显示缓存：只在值变化时发送，避免刷屏占满串口。 */
static uint8_t screen_task_locked;
static char screen_task_text[16];
static char screen_last_task[16];
static char screen_last_stage[16];
static char screen_last_grab[16];
static char screen_last_place[16];
static char screen_last_mode[16];
static int32_t screen_last_count = -1;
static uint32_t screen_grab_ok_count;   /* 抓取成功次数 */
static uint32_t screen_place_ok_count;  /* 放置/码垛成功次数 */
static uint8_t screen_qr_prev_valid;
static uint8_t screen_last_act_kind;

static void Screen_IRQHandler(void);
static void Screen_Task(void *p_arg);

/* ---------------- 基础发送 ---------------- */

static void Screen_Clean(char *dst, const char *src, uint8_t size)
{
    uint8_t i = 0U;

    if ((dst == 0) || (size == 0U)) {
        return;
    }
    while ((src != 0) && (src[i] != '\0') && (i < (uint8_t)(size - 1U))) {
        char c = src[i];
        /* 串口屏指令用双引号包裹文本，这里过滤控制字符和引号。 */
        if ((c < 0x20) || (c > 0x7E) || (c == '"') || (c == '\\')) {
            c = '.';
        }
        dst[i] = c;
        i++;
    }
    dst[i] = '\0';
}

static void Screen_Enqueue(const char *cmd)
{
    uint32_t mask;
    uint8_t next;

    if ((cmd == 0) || (cmd[0] == '\0')) {
        return;
    }
    mask = __get_PRIMASK();
    __disable_irq();
    next = (uint8_t)((screen_tx_write + 1U) % SCREEN_TX_QUEUE_SIZE);
    if (next == screen_tx_read) {
        screen_tx_drop_count++;
    } else {
        strncpy(screen_tx_queue[screen_tx_write], cmd, SCREEN_CMD_SIZE - 1U);
        screen_tx_queue[screen_tx_write][SCREEN_CMD_SIZE - 1U] = '\0';
        __DMB();
        screen_tx_write = next;
    }
    if (!mask) {
        __enable_irq();
    }
}

/* 每次最多发4条，避免长时间占用低优先级任务。 */
static void Screen_Flush(void)
{
    uint8_t sent = 0U;

    while ((screen_tx_read != screen_tx_write) && (sent < 4U)) {
        char cmd[SCREEN_CMD_SIZE];
        uint8_t tail[3];
        uint8_t len;

        strncpy(cmd, screen_tx_queue[screen_tx_read], SCREEN_CMD_SIZE);
        cmd[SCREEN_CMD_SIZE - 1U] = '\0';
        screen_tx_read = (uint8_t)((screen_tx_read + 1U) % SCREEN_TX_QUEUE_SIZE);

        len = (uint8_t)strlen(cmd);
        if (len != 0U) {
            RCS_USART_Send_Data(screen_usart.USARTx, (uint8_t *)cmd, len);
        }
        tail[0] = SCREEN_CMD_TAIL_0;
        tail[1] = SCREEN_CMD_TAIL_1;
        tail[2] = SCREEN_CMD_TAIL_2;
        RCS_USART_Send_Data(screen_usart.USARTx, tail, 3U);
        screen_tx_count++;
        sent++;
    }
}

/* ---------------- 公共显示接口 ---------------- */

void Screen_SetText(const char *object, const char *text)
{
    char clean[24];
    char cmd[SCREEN_CMD_SIZE];

    Screen_Clean(clean, text, (uint8_t)sizeof(clean));
    sprintf(cmd, "%s.txt=\"%s\"", object, clean);
    Screen_Enqueue(cmd);
}

void Screen_SetNumber(const char *object, int32_t value)
{
    char cmd[SCREEN_CMD_SIZE];

    sprintf(cmd, "%s.val=%ld", object, (long)value);
    Screen_Enqueue(cmd);
}

void Screen_ReportGrabSuccess(void)
{
    screen_grab_ok_count++;
    Screen_SetNumber(SCREEN_OBJ_GRAB_COUNT, (int32_t)screen_grab_ok_count);
}

void Screen_ReportPlaceSuccess(void)
{
    screen_place_ok_count++;
    Screen_SetNumber(SCREEN_OBJ_PLACE_COUNT, (int32_t)screen_place_ok_count);
}

void Screen_ShowPage(uint8_t page)
{
    char cmd[SCREEN_CMD_SIZE];

    sprintf(cmd, "page %u", (unsigned)page);
    Screen_Enqueue(cmd);
}

void Screen_SetTaskCode(const char *text)
{
    char clean[16];

    Screen_Clean(clean, text, (uint8_t)sizeof(clean));
    if (clean[0] == '\0') {
        return;
    }
    strncpy(screen_task_text, clean, sizeof(screen_task_text) - 1U);
    screen_task_text[sizeof(screen_task_text) - 1U] = '\0';
    screen_task_locked = 1U;
    strncpy(screen_last_task, screen_task_text, sizeof(screen_last_task) - 1U);
    screen_last_task[sizeof(screen_last_task) - 1U] = '\0';
    Screen_SetText(SCREEN_OBJ_TASK, screen_task_text);
}

void Screen_ClearTaskCode(void)
{
    screen_task_locked = 0U;
    screen_task_text[0] = '\0';
    strncpy(screen_last_task, "--", sizeof(screen_last_task) - 1U);
    screen_last_task[sizeof(screen_last_task) - 1U] = '\0';
    Screen_SetText(SCREEN_OBJ_TASK, "--");
}

/* ---------------- 状态文字映射 ---------------- */

static const char *Screen_GrabStep(uint8_t step)
{
    switch (step) {
    case 1U:  return "PREP";
    case 2U:  return "ALIGN";
    case 3U:  return "DOWN";
    case 4U:  return "DOWN WAIT";
    case 5U:  return "CLOSE";
    case 6U:  return "CLOSE WAIT";
    case 7U:  return "LIFT";
    case 8U:  return "TRAY";
    case 9U:  return "TRAY WAIT";
    case 10U: return "TRAY LOWER";
    case 11U: return "OPEN";
    case 13U: return "RETRACT";
    case 14U: return "GIMBAL";
    case 15U: return "FINISH";
    default:  return "RUN";
    }
}

static const char *Screen_PlaceStep(uint8_t step)
{
    switch (step) {
    case 1U:  return "ALIGN";
    case 2U:  return "SLOT";
    case 3U:  return "PICK";
    case 4U:  return "PICK WAIT";
    case 5U:  return "PICK DOWN";
    case 6U:  return "CLOSE";
    case 7U:  return "LIFT";
    case 8U:  return "TO GROUND";
    case 9U:  return "LOWER";
    case 10U: return "RELEASE";
    case 11U: return "FINISH";
    default:  return "RUN";
    }
}

static const char *Screen_PhaseText(uint8_t phase)
{
    switch (phase) {
    case 0U:  return "READY";
    case 1U:  return "NAV";
    case 2U:  return "VISION";
    case 3U:  return "END";
    case 4U:  return "STOP";
    default:  return "UNKNOWN";
    }
}

/* ---------------- 周期刷新 ---------------- */

void Screen_Refresh(void)
{
    char buf[16];
    char grab[16];
    char place[16];
    char mode[16];
    char qr[16];
    const char *phase_text;
    uint8_t kind, step, valid, i;
    uint32_t mask;

    if (!screen_ready) {
        return;
    }

    /* 上电占位，避免控件显示设计器里的示例文字。 */
    if ((screen_task_locked == 0U) && (screen_last_task[0] == '\0')) {
        strcpy(screen_last_task, "--");
        Screen_SetText(SCREEN_OBJ_TASK, "--");
    }

    /* 二维码任务码：首次有效码锁定显示，任务复位后解锁。 */
    valid = mis_qr_valid;
    if (valid != 0U) {
        mask = __get_PRIMASK();
        __disable_irq();
        for (i = 0U; (i < 15U) && (mis_qr_text[i] != '\0'); i++) {
            qr[i] = mis_qr_text[i];
        }
        qr[i] = '\0';
        if (!mask) {
            __enable_irq();
        }
        if ((screen_task_locked == 0U) && (qr[0] != '\0') &&
            (strcmp(qr, screen_last_task) != 0)) {
            Screen_SetTaskCode(qr);
        }
    } else if (screen_qr_prev_valid != 0U) {
        Screen_ClearTaskCode();
    }
    screen_qr_prev_valid = valid;

    /* 站号/阶段。 */
    sprintf(buf, "ST%u PH%u", (unsigned)mis_station, (unsigned)mis_phase);
    if (strcmp(buf, screen_last_stage) != 0) {
        strcpy(screen_last_stage, buf);
        Screen_SetText(SCREEN_OBJ_STAGE, buf);
    }

    /* 抓取/抓回状态。 */
    kind = act_kind;
    step = act_step;
    if (kind == AGV_ACT_GRAB) {
        sprintf(grab, "G:%s", Screen_GrabStep(step));
    } else if (kind == AGV_ACT_BACK) {
        sprintf(grab, "B:%s", Screen_GrabStep(step));
    } else if ((screen_last_act_kind == AGV_ACT_GRAB) ||
               (screen_last_act_kind == AGV_ACT_BACK)) {
        strcpy(grab, "DONE");
    } else if (screen_last_grab[0] == '\0') {
        strcpy(grab, "IDLE");
    } else {
        grab[0] = '\0';
    }
    if ((grab[0] != '\0') && (strcmp(grab, screen_last_grab) != 0)) {
        strcpy(screen_last_grab, grab);
        Screen_SetText(SCREEN_OBJ_GRAB, grab);
    }

    /* 放置/码垛状态。 */
    if (kind == AGV_ACT_PLACE) {
        sprintf(place, "P:%s", Screen_PlaceStep(step));
    } else if (kind == AGV_ACT_STACK) {
        sprintf(place, "S:%s", Screen_PlaceStep(step));
    } else if ((screen_last_act_kind == AGV_ACT_PLACE) ||
               (screen_last_act_kind == AGV_ACT_STACK)) {
        strcpy(place, "DONE");
    } else if (screen_last_place[0] == '\0') {
        strcpy(place, "IDLE");
    } else {
        place[0] = '\0';
    }
    if ((place[0] != '\0') && (strcmp(place, screen_last_place) != 0)) {
        strcpy(screen_last_place, place);
        Screen_SetText(SCREEN_OBJ_PLACE, place);
    }
    screen_last_act_kind = kind;

    /* 总状态：等待原因 Wxx 与主阶段一起显示。 */
    phase_text = Screen_PhaseText(mis_phase);
    if ((mis_wait != 0U) && ((mis_phase == 1U) || (mis_phase == 2U))) {
        sprintf(mode, "%s W%u", phase_text, (unsigned)mis_wait);
    } else {
        strncpy(mode, phase_text, sizeof(mode) - 1U);
        mode[sizeof(mode) - 1U] = '\0';
    }
    if (strcmp(mode, screen_last_mode) != 0) {
        strcpy(screen_last_mode, mode);
        Screen_SetText(SCREEN_OBJ_MODE, mode);
    }

    /* 已完成件数。 */
    if ((int32_t)mis_count != screen_last_count) {
        screen_last_count = (int32_t)mis_count;
        Screen_SetNumber(SCREEN_OBJ_COUNT, screen_last_count);
    }
}

/* ---------------- 接收中断与按钮事件 ---------------- */

/* ---------------- UART4屏幕接收记录 ---------------- */

/* 中断和主循环都可写入；临界区只复制一条记录，不等待串口。 */
static void Screen_Trace_Push(uint8_t kind, uint8_t id, uint8_t result,
                              const uint8_t *data, uint8_t length, uint32_t time_us)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t next, i;
    Screen_Trace_Record *record;
    __disable_irq();
    screen_trace_seq++;
    next = (uint8_t)((screen_trace_write + 1U) % SCREEN_TRACE_QUEUE_SIZE);
    if (next == screen_trace_read) screen_trace_stats.trace_drops++;
    else
    {
        record = &screen_trace_queue[screen_trace_write];
        record->seq = screen_trace_seq;
        record->time_us = time_us;
        record->kind = kind; record->id = id; record->result = result;
        record->length = length;
        for (i = 0U; i < length; i++) record->data[i] = data[i];
        __DMB();
        screen_trace_write = next;
    }
    if (!mask) __enable_irq();
}

static void Screen_Trace_FlushRaw(void)
{
    if (!screen_raw_length) return;
    Screen_Trace_Push(1U, 0U, 0U, screen_raw_data, screen_raw_length, screen_raw_first_us);
    screen_raw_length = 0U;
}

/* 没有完整按钮帧也记录：20ms未收到下一字节，上传剩余原始字节。 */
void Screen_Trace_Service(uint32_t now)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (screen_raw_length && (uint32_t)(now - screen_raw_last_us) >= 20000U)
        Screen_Trace_FlushRaw();
    if (!mask) __enable_irq();
}

uint8_t Screen_Trace_Pop(Screen_Trace_Record *record)
{
    uint32_t mask;
    if (record == 0) return 0U;
    mask = __get_PRIMASK(); __disable_irq();
    if (screen_trace_read == screen_trace_write)
    {
        if (!mask) __enable_irq();
        return 0U;
    }
    *record = screen_trace_queue[screen_trace_read];
    screen_trace_read = (uint8_t)((screen_trace_read + 1U) % SCREEN_TRACE_QUEUE_SIZE);
    if (!mask) __enable_irq();
    return 1U;
}

void Screen_Trace_GetStats(Screen_Trace_Stats *stats)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *stats = screen_trace_stats;
    stats->rx_bytes = screen_rx_byte_count;
    if (!mask) __enable_irq();
}

void Screen_Trace_Handled(uint8_t id, uint8_t result)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    screen_trace_stats.last_id = id;
    screen_trace_stats.last_result = result;
    Screen_Trace_Push(3U, id, result, 0, 0U, RTOS_Get_RealTime_Us());
    if (!mask) __enable_irq();
}

static uint8_t Screen_PushEvent(uint8_t type, uint8_t id)
{
    uint8_t next = (uint8_t)((screen_evt_write + 1U) % SCREEN_EVT_QUEUE_SIZE);

    if (next == screen_evt_read) {
        screen_trace_stats.event_drops++;
        return 0U;
    }
    screen_evt_queue[screen_evt_write].type = type;
    screen_evt_queue[screen_evt_write].id = id;
    __DMB();
    screen_evt_write = next;
    return 1U;
}

static void Screen_RxByte(uint8_t data)
{
    uint32_t now = RTOS_Get_RealTime_Us();
    screen_rx_byte_count++;
    if (!screen_raw_length) screen_raw_first_us = now;
    screen_raw_last_us = now;
    screen_raw_data[screen_raw_length++] = data;
    if (screen_raw_length >= SCREEN_TRACE_DATA_SIZE) Screen_Trace_FlushRaw();

    switch (screen_rx_state) {
    case 0U:
        if (data == SCREEN_BTN_HEAD) {
            screen_rx_state = 1U;
        }
        break;
    case 1U:
        screen_rx_id = data;
        screen_rx_state = 2U;
        break;
    case 2U:
        Screen_Trace_FlushRaw();
        if (data == SCREEN_BTN_TAIL) {
            uint8_t queued = Screen_PushEvent((uint8_t)SCREEN_EVENT_BUTTON, screen_rx_id);
            screen_trace_stats.frames++;
            Screen_Trace_Push(2U, screen_rx_id, queued ? 1U : 2U, 0, 0U, now);
        }
        else {
            screen_trace_stats.bad_tail++;
            Screen_Trace_Push(2U, screen_rx_id, 3U, 0, 0U, now);
        }
        screen_rx_state = 0U;
        break;
    default:
        screen_rx_state = 0U;
        break;
    }
}

static void Screen_IRQHandler(void)
{
    uint8_t data;

    if (USART_GetITStatus(screen_usart.USARTx, USART_IT_RXNE) == SET) {
        data = (uint8_t)RCS_USART_Accept_Char(screen_usart.USARTx);
        Screen_RxByte(data);
        USART_ClearITPendingBit(screen_usart.USARTx, USART_IT_RXNE);
    }
}

uint8_t Screen_PopEvent(Screen_Event *event)
{
    uint32_t mask;

    if (event == 0) {
        return 0U;
    }
    mask = __get_PRIMASK();
    __disable_irq();
    if (screen_evt_read == screen_evt_write) {
        if (!mask) {
            __enable_irq();
        }
        return 0U;
    }
    *event = screen_evt_queue[screen_evt_read];
    screen_evt_read = (uint8_t)((screen_evt_read + 1U) % SCREEN_EVT_QUEUE_SIZE);
    if (!mask) {
        __enable_irq();
    }
    return 1U;
}

uint32_t Screen_GetRxBytes(void)
{
    return screen_rx_byte_count;
}

uint32_t Screen_GetTxCommands(void)
{
    return screen_tx_count;
}

uint32_t Screen_GetTxDrops(void)
{
    return screen_tx_drop_count;
}

/* ---------------- 初始化与刷新任务 ---------------- */

static void Screen_Task(void *p_arg)
{
    (void)p_arg;

    /* 等串口屏启动完成，避免开机指令被吞掉。 */
    delay_ms(SCREEN_BOOT_MS);
    Screen_SetNumber(SCREEN_OBJ_GRAB_COUNT, 0);
    Screen_SetNumber(SCREEN_OBJ_PLACE_COUNT, 0);
    Screen_ShowPage(0);
    Screen_Flush();

    while (1) {
        Screen_Refresh();
        Screen_Flush();
        delay_ms(SCREEN_REFRESH_MS);
    }
}

void Screen_Init(RCS_PIN_USART usart_map)
{
    if (screen_ready) {
        return;
    }

    screen_usart = usart_map;
    screen_tx_read = screen_tx_write = 0U;
    screen_evt_read = screen_evt_write = 0U;
    screen_rx_state = 0U;
    screen_tx_drop_count = 0U;
    screen_tx_count = 0U;
    screen_rx_byte_count = 0U;
    screen_trace_read = screen_trace_write = screen_raw_length = 0U;
    screen_trace_seq = screen_raw_first_us = screen_raw_last_us = 0U;
    memset(&screen_trace_stats, 0, sizeof(screen_trace_stats));
    screen_grab_ok_count = 0U;
    screen_place_ok_count = 0U;

    RCS_USART_Config(usart_map.USARTx,
                     usart_map.GPIOx,
                     usart_map.GPIO_Pin_Tx,
                     usart_map.GPIO_Pin_Rx,
                     Screen_IRQHandler,
                     SCREEN_BAUD_RATE,
                     SCREEN_PRI);

    screen_ready = 1U;
    OSTaskCreate(Screen_Task,
                 (void *)0,
                 &screen_task_stk[NORMAL_TASK_STK_SIZE - 1],
                 SCREEN_TASK_PRIO);
}
