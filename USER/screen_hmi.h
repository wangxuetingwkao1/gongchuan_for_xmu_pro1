#ifndef SCREEN_HMI_H_
#define SCREEN_HMI_H_

#include <stdint.h>
#include "RCS_Pin_Mapping.h"

/* ������ͨ�Ų����������� USART HMI ���� Program.s �е� baud һ�¡� */
#define SCREEN_BAUD_RATE   115200U

/* ҳ��ؼ����������� USART HMI ������Ŀؼ�������ȫһ�¡� */
#define SCREEN_OBJ_TASK    "t0"   /* ��ά�������� */
#define SCREEN_OBJ_STAGE   "t1"   /* վ��/�׶� */
#define SCREEN_OBJ_GRAB    "t2"   /* ץȡ/ץ��״̬ */
#define SCREEN_OBJ_PLACE   "t3"   /* ����/���״̬ */
#define SCREEN_OBJ_MODE    "t4"   /* ����/�Ӿ�/ֹͣ����״̬ */
#define SCREEN_OBJ_COUNT   "n0"   /* ����ɼ��� */
#define SCREEN_OBJ_GRAB_COUNT  "n1"   /* 抓取成功次数 */
#define SCREEN_OBJ_PLACE_COUNT "n2"   /* 放置/码垛成功次数 */

/* ��������ť�¼�����ť�����¼���д printh A5 xx 5A��id �� xx�� */
/* 屏幕按钮编号：与“按下事件”里的 printh A5 xx 5A 对应。 */
#define SCREEN_BTN_START   1U

typedef enum
{
    SCREEN_EVENT_NONE = 0,
    SCREEN_EVENT_BUTTON = 1
} Screen_Event_Type;

typedef struct
{
    uint8_t type;  /* Screen_Event_Type */
    uint8_t id;    /* ��ť�Զ����� */
} Screen_Event;

/**
 * @brief ��ʼ�����������ڲ����������ȼ�ˢ������ֻ����һ�Ρ�
 * @param usart_map ���ڼ�����ӳ�䣬Ĭ��ʹ�� USART4_MAP��PC10=TX��PC11=RX����
 * @note ���з��Ͷ���ˢ����������ɣ��������� 5ms ��������
 */
void Screen_Init(RCS_PIN_USART usart_map);

/**
 * @brief ��������ǰ����/����״̬ˢ��һ��ҳ�棬������ˢ���������ڵ��á�
 */
void Screen_Refresh(void);

/** @brief д�벢���������룻�������µĶ�ά�벻�Ḳ�ǣ�ֱ�� ClearTaskCode�� */
void Screen_SetTaskCode(const char *text);

/** @brief ��������������룬��һ���յ���Ч��ά���������ʾ�� */
void Screen_ClearTaskCode(void);

/** @brief �޸������ı��ؼ������� Screen_SetText("t4", "READY")�� */
void Screen_SetText(const char *object, const char *text);

/** @brief �޸��������ֿؼ������� Screen_SetNumber("n0", 3)�� */
void Screen_SetNumber(const char *object, int32_t value);

/** @brief 抓取成功后屏幕抓取计数+1（在0x43反馈发出后调用）。 */
void Screen_ReportGrabSuccess(void);

/** @brief 放置/码垛成功后屏幕放置计数+1（在0x43反馈发出后调用）。 */
void Screen_ReportPlaceSuccess(void);

/** @brief �л�ҳ�棬���� Screen_ShowPage(1)�� */
void Screen_ShowPage(uint8_t page);

/** @brief ȡһ��������ť�¼�������1��ʾȡ����0��ʾû�С� */
uint8_t Screen_PopEvent(Screen_Event *event);

/* UART4 接收诊断：只记录真实屏幕接收，不把电脑按钮当作屏幕输入。
 * kind：1原始字节块，2按钮解析，3主循环处理。
 * 解析result：1已入事件队列，2事件队列满，3帧尾错误。
 * 处理result：1已开放全流程并排队发送45，2任务忙/停止拦截，3视觉发送队列满，4未知按钮。
 * 日志队列满只丢日志，不影响原有按钮处理；丢失数量单独上报。 */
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

/** @brief 串口屏收发计数。 */
uint32_t Screen_GetRxBytes(void);
uint32_t Screen_GetTxCommands(void);
uint32_t Screen_GetTxDrops(void);

#endif
