#ifndef VISION_COMM_H_
#define VISION_COMM_H_

#include <stdint.h>
#include "RCS_Pin_Mapping.h"

/* Commands:6 payload bytes. 0x31/0x33:10 payload bytes,14 bytes total. QR max60 ASCII. */
#define VISION_COMM_PAYLOAD_SIZE   6U
#define VISION_COMM_PAYLOAD_MAX   12U   /* XY + car tray slot + float32 yaw */
#define VISION_COMM_TARGET_FRAME_SIZE 14U /* 0x31/0x33完整帧，包含帧头。 */
#define VISION_COMM_OBSERVATION_FRAME_SIZE 16U /* 0x35: 12-byte payload */
#define VISION_COMM_QR_MAX_LENGTH 60U

/* 最近一帧通过完整协议校验后的帧类型。 */
typedef enum
{
    VISION_COMM_FRAME_NONE = 0,
    VISION_COMM_FRAME_COMMAND,
    VISION_COMM_FRAME_QRCODE
} Vision_Comm_Frame_Type;

/* STM32完成任务后发送给视觉端的响应类型。 */
typedef enum
{
    VISION_COMM_RESPONSE_MOVE_DONE    = 0x39,
    VISION_COMM_RESPONSE_ROTATE_DONE  = 0x40,
    VISION_COMM_RESPONSE_CRANE_DONE   = 0x43,
    VISION_COMM_RESPONSE_SCREEN_START = 0x45  /* 串口屏“启动”按钮，转发给上位机 */
} Vision_Comm_Response;

/*
 * 视觉接收结果，只保存协议数据，不执行对应功能码。
 * valid_frame_count在一整帧提交完成后递增，可用于判断是否收到新数据。
 */
typedef struct
{
    uint8_t last_frame_type;                       /* Vision_Comm_Frame_Type */
    uint8_t function_code;                         /* 最近有效帧的功能码 */
    uint8_t payload[VISION_COMM_PAYLOAD_MAX];      /* 普通帧原始载荷(6/10/12 字节) */
    uint8_t payload_len;                           /* 本帧载荷长度: 0x35=12, 0x31/33/36=10, 其余=6 */

    uint8_t qr_length;                             /* 二维码有效字符数 */
    char qr_text[VISION_COMM_QR_MAX_LENGTH + 1U]; /* 末尾自动补'\0' */

    uint32_t valid_frame_count;  /* 通过校验的总帧数 */
    uint32_t xor_error_count;    /* XOR校验失败总数 */
    uint32_t format_error_count; /* 功能码、长度或帧尾错误总数 */
} Vision_Comm_Rx;

extern volatile Vision_Comm_Rx vision_comm_rx;
extern volatile uint32_t vision_rx_queue_drops;
uint8_t Vision_Comm_Pop(Vision_Comm_Rx *frame,uint32_t *received_us);

/* 调试副本独立于业务接收队列；完整校验后的命令帧逐帧记录，包含无效ID。 */
typedef struct
{
    uint32_t seq, time_us;
    uint8_t code, length, business_queue_dropped;
    uint8_t payload[VISION_COMM_PAYLOAD_MAX];
} VisionTrace_Frame;
extern volatile uint32_t vision_trace_drops;
void VisionTrace_Enable(uint8_t enabled);
uint8_t VisionTrace_Pop(VisionTrace_Frame *frame);


/**
 * @brief 配置视觉串口并开始中断接收，串口参数固定为115200、8N1。
 * @param usart_map 使用的STM32串口及引脚映射。
 * @note 本函数只建立接收协议，不发送响应，也不执行任何功能码。
 */
void Vision_Comm_Init(RCS_PIN_USART usart_map);

/**
 * @brief 发送一次任务完成响应，供后续任务状态机在完成时调用。
 * @param response 移动完成、旋转完成或塔吊完成。
 * @note 完整帧复制入队，由TXE中断串行发送；业务入口在主控制任务调用。
 */
void Vision_Comm_Send_Response(Vision_Comm_Response response);

/* 0x24/0x25共用普通10字节封装；六字节载荷立即复制，不保留调用者指针。 */
uint8_t Vision_Comm_Send_Data(uint8_t code,const uint8_t *payload,uint8_t length);
uint8_t Vision_Comm_Send_Command(uint8_t code, const uint8_t payload[6]);
extern volatile uint32_t vision_tx_queue_drops;

#endif
