#include "vision_comm.h"
#include "rcs.h"

/*
 * 普通帧：[0x39][功能码][载荷][XOR][0xFF]；0x31/0x33载荷10字节，其余6字节
 * 二维码：[0x3A][0x81][长度N][N字节ASCII][XOR][0xFF]
 * XOR范围不包含帧头、XOR字节本身和帧尾。
 */
#define VISION_COMM_BAUD              115200U
#define VISION_COMM_COMMAND_HEAD      0x39U
#define VISION_COMM_QR_HEAD           0x3AU
#define VISION_COMM_QR_FUNCTION       0x81U
#define VISION_COMM_FRAME_TAIL        0xFFU
#define VISION_COMM_COMMAND_BODY_SIZE 9U      /* 10字节帧: 功能码+6载荷+XOR+尾 */
#define VISION_COMM_COMMAND_BODY_MAX  (VISION_COMM_OBSERVATION_FRAME_SIZE - 1U)     /* 最长16字节帧: 功能码+12载荷+XOR+尾 */
#define VISION_COMM_RESPONSE_SIZE     4U

/* 逐字节接收状态，普通帧定长，二维码帧根据长度字段变长。 */
typedef enum
{
    VISION_COMM_WAIT_HEAD = 0,
    VISION_COMM_READ_COMMAND,
    VISION_COMM_READ_QR_FUNCTION,
    VISION_COMM_READ_QR_LENGTH,
    VISION_COMM_READ_QR_DATA,
    VISION_COMM_READ_QR_XOR,
    VISION_COMM_READ_QR_TAIL
} Vision_Comm_Parse_State;

/* 可直接加入Keil Watch观察，只有完整帧校验成功后才更新有效数据。 */
volatile Vision_Comm_Rx vision_comm_rx;

/* 以下变量仅由视觉串口接收中断使用。 */
static RCS_PIN_USART vision_comm_usart;
static uint8_t vision_comm_state;
static uint8_t vision_comm_index;
static uint8_t vision_comm_qr_length;
static uint8_t vision_comm_qr_xor;
static uint8_t vision_comm_received_xor;
static uint8_t vision_comm_command_buffer[VISION_COMM_COMMAND_BODY_MAX];
static uint8_t vision_comm_body_size;
volatile uint8_t vis_bad_code, vis_bad_len, vis_bad_why;  /* diag: last rejected frame */
static uint8_t vision_comm_qr_buffer[VISION_COMM_QR_MAX_LENGTH];

#define VISION_RX_QUEUE_SIZE 32U
static Vision_Comm_Rx rx_queue[VISION_RX_QUEUE_SIZE];
static uint32_t rx_time[VISION_RX_QUEUE_SIZE];
static volatile uint8_t rx_read,rx_write;
volatile uint32_t vision_rx_queue_drops;

#define VISION_TRACE_SIZE 64U
static VisionTrace_Frame trace_queue[VISION_TRACE_SIZE];
static volatile uint8_t trace_read, trace_write, trace_enabled;
static uint32_t trace_sequence;
volatile uint32_t vision_trace_drops;

void VisionTrace_Enable(uint8_t enabled)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (enabled && trace_enabled) {if (!mask) __enable_irq(); return;}
    trace_enabled = enabled; trace_read = trace_write = 0; vision_trace_drops = 0;
    if (!mask) __enable_irq();
}

uint8_t VisionTrace_Pop(VisionTrace_Frame *frame)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (trace_read == trace_write) {if (!mask) __enable_irq(); return 0;}
    *frame = trace_queue[trace_read];
    trace_read = (uint8_t)((trace_read + 1U) % VISION_TRACE_SIZE);
    if (!mask) __enable_irq();
    return 1;
}

static void VisionTrace_Record(uint8_t business_dropped)
{
    VisionTrace_Frame *f;
    uint8_t next, i;
    if (!trace_enabled || vision_comm_rx.last_frame_type != VISION_COMM_FRAME_COMMAND) return;
    trace_sequence++;
    next = (uint8_t)((trace_write + 1U) % VISION_TRACE_SIZE);
    if (next == trace_read) {vision_trace_drops++; return;}
    f = &trace_queue[trace_write];
    f->seq = trace_sequence; f->time_us = RTOS_Get_RealTime_Us();
    f->code = vision_comm_rx.function_code; f->length = vision_comm_rx.payload_len;
    f->business_queue_dropped = business_dropped;
    for (i = 0; i < f->length; i++) f->payload[i] = vision_comm_rx.payload[i];
    __DMB(); trace_write = next;
}

static void Vision_Comm_Queue(void)
{
    uint8_t next=(uint8_t)((rx_write+1U)%VISION_RX_QUEUE_SIZE);
    VisionTrace_Record(next == rx_read);
    if(next==rx_read) {vision_rx_queue_drops++;return;}
    rx_queue[rx_write]=vision_comm_rx;
    rx_time[rx_write]=RTOS_Get_RealTime_Us();
    __DMB();rx_write=next;
}
uint8_t Vision_Comm_Pop(Vision_Comm_Rx *frame,uint32_t *received_us)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    if(rx_read==rx_write) {if(mask==0U)__enable_irq();return 0U;}
    *frame=rx_queue[rx_read];*received_us=rx_time[rx_read];
    rx_read=(uint8_t)((rx_read+1U)%VISION_RX_QUEUE_SIZE);
    if(mask==0U) {__enable_irq();}
    return 1U;
}
/* ==================== 视觉发送队列 ==================== */
#define VISION_TX_QUEUE_SIZE 96U
#define VISION_TX_LEGACY_RESERVE 51U /* 给最多50次43和一次手动反馈留位置。 */
typedef struct { uint8_t bytes[14], length; } Vision_Tx_Frame;
static Vision_Tx_Frame tx_queue[VISION_TX_QUEUE_SIZE];
static volatile uint8_t tx_read, tx_write;
static uint8_t tx_offset;
volatile uint32_t vision_tx_queue_drops;

//@brief 复制完整帧后才打开TXE中断；ISR发完当前帧才切下一帧。
static uint8_t Vision_Tx_Push(const uint8_t *bytes, uint8_t length)
{
    if (!vision_comm_usart.USARTx) return 0U;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t next = (uint8_t)((tx_write + 1U) % VISION_TX_QUEUE_SIZE);
    uint8_t used = (uint8_t)((tx_write + VISION_TX_QUEUE_SIZE - tx_read) % VISION_TX_QUEUE_SIZE);
    if (next == tx_read || (length != 4U && used >= VISION_TX_QUEUE_SIZE - VISION_TX_LEGACY_RESERVE - 1U))
    {
        vision_tx_queue_drops++;
        if (!mask) __enable_irq();
        return 0U;
    }
    for (uint8_t i = 0U; i < length; i++) tx_queue[tx_write].bytes[i] = bytes[i];
    tx_queue[tx_write].length = length;
    __DMB();
    tx_write = next;
    USART_ITConfig(vision_comm_usart.USARTx, USART_IT_TXE, ENABLE);
    if (!mask) __enable_irq();
    return 1U;
}

uint8_t Vision_Comm_Send_Data(uint8_t code,const uint8_t *payload,uint8_t length)
{
    uint8_t frame[14]={0x39,code},sum=code;
    if (length!=6 && length!=10) return 0;
    for (uint8_t i=0;i<length;i++) { frame[i+2]=payload[i];sum^=payload[i]; }
    frame[length+2]=sum;frame[length+3]=0xff;
    return Vision_Tx_Push(frame,length+4);
}

uint8_t Vision_Comm_Send_Command(uint8_t code, const uint8_t payload[6])
{
    uint8_t frame[10] = {0x39U, code}, checksum = code;
    for (uint8_t i = 0U; i < 6U; i++)
    {
        frame[i + 2U] = payload[i];
        checksum ^= payload[i];
    }
    frame[8] = checksum;
    frame[9] = 0xffU;
    return Vision_Tx_Push(frame, sizeof(frame));
}

static void Vision_Comm_IRQHandler(void);
static void Vision_Comm_Receive_Byte(uint8_t data);
static void Vision_Comm_Resync(uint8_t data);

/**
 * @brief 初始化接收结果、解析状态和视觉串口。
 */
void Vision_Comm_Init(RCS_PIN_USART usart_map)
{
    vision_comm_rx = (Vision_Comm_Rx){0};
    rx_read=rx_write=0U;
    tx_read = tx_write = tx_offset = 0U;
    vision_tx_queue_drops = 0U;
    vision_comm_usart = usart_map;
    Vision_Comm_Resync(0U);

    RCS_USART_Config(usart_map.USARTx,
                     usart_map.GPIOx,
                     usart_map.GPIO_Pin_Tx,
                     usart_map.GPIO_Pin_Rx,
                     Vision_Comm_IRQHandler,
                     VISION_COMM_BAUD,
                     VISION_PRI);

    USART_ITConfig(usart_map.USARTx, USART_IT_TXE, DISABLE);
}

/**
 * @brief 按视觉端定义发送固定4字节任务完成响应。
 */
void Vision_Comm_Send_Response(Vision_Comm_Response response)
{
    uint8_t frame[VISION_COMM_RESPONSE_SIZE];

    if ((response != VISION_COMM_RESPONSE_MOVE_DONE) &&
        (response != VISION_COMM_RESPONSE_ROTATE_DONE) &&
        (response != VISION_COMM_RESPONSE_CRANE_DONE) &&
        (response != VISION_COMM_RESPONSE_SCREEN_START)) {
        return;
    }

    /* 调试模式下 PidTune 顶替了视觉串口, 视觉未初始化时直接返回, 防止空指针 */
    if (vision_comm_usart.USARTx == 0) {
        return;
    }

    frame[0] = (uint8_t)response;
    frame[1] = VISION_COMM_FRAME_TAIL;
    frame[2] = VISION_COMM_FRAME_TAIL;
    frame[3] = (uint8_t)response;
    (void)Vision_Tx_Push(frame, VISION_COMM_RESPONSE_SIZE);
}

/**
 * @brief 视觉串口RXNE中断入口，每次读取并解析一个字节。
 */
static void Vision_Comm_IRQHandler(void)
{
    uint8_t data;
    if (USART_GetITStatus(vision_comm_usart.USARTx, USART_IT_TXE) == SET)
    {
        if (tx_read == tx_write)
        {
            USART_ITConfig(vision_comm_usart.USARTx, USART_IT_TXE, DISABLE);
        }
        else
        {
            Vision_Tx_Frame *f = &tx_queue[tx_read];
            USART_SendData(vision_comm_usart.USARTx, f->bytes[tx_offset++]);
            if (tx_offset >= f->length)
            {
                tx_offset = 0U;
                tx_read = (uint8_t)((tx_read + 1U) % VISION_TX_QUEUE_SIZE);
            }
        }
    }

    if (USART_GetITStatus(vision_comm_usart.USARTx, USART_IT_RXNE) == SET) {
        data = (uint8_t)RCS_USART_Accept_Char(vision_comm_usart.USARTx);
        Vision_Comm_Receive_Byte(data);
        USART_ClearITPendingBit(vision_comm_usart.USARTx, USART_IT_RXNE);
    }
}

/**
 * @brief 视觉协议逐字节状态机。
 * @param data 当前串口收到的一个字节。
 */
static void Vision_Comm_Receive_Byte(uint8_t data)
{
    uint8_t index;
    uint8_t checksum = 0U;

    switch (vision_comm_state) {
    case VISION_COMM_WAIT_HEAD:
        /* 忽略噪声，直到出现普通帧头或二维码帧头。 */
        Vision_Comm_Resync(data);
        break;

    case VISION_COMM_READ_COMMAND:
        /* 帧头之后第1字节是功能码 -> 据此决定本帧长度:
         *   0x31/0x33 用14字节帧(10载荷, 含uint16 ID及float32 yaw)
         *   0x35用16字节帧(12载荷)，其余10字节帧(6载荷)
         * 注意: float32 里可能含 0xFF, 绝不能"遇0xFF就截帧", 只能按长度收。 */
        if (vision_comm_index == 0U) {
            vision_comm_body_size = VISION_COMM_COMMAND_BODY_SIZE;
            if ((data == 0x31U) || (data == 0x33U) || (data == 0x36U)) {
                /* 帧头已经单独接收：完整14字节，剩余13字节。 */
                vision_comm_body_size = VISION_COMM_TARGET_FRAME_SIZE - 1U;
            }
        }
        if (vision_comm_index == 0U && data == 0x35U)
            vision_comm_body_size = VISION_COMM_OBSERVATION_FRAME_SIZE - 1U;
        vision_comm_command_buffer[vision_comm_index++] = data;
        if (vision_comm_index < vision_comm_body_size) {
            break;
        }
        {
            uint8_t tail_i = (uint8_t)(vision_comm_body_size - 1U);
            uint8_t xor_i  = (uint8_t)(vision_comm_body_size - 2U);

            if (vision_comm_command_buffer[tail_i] != VISION_COMM_FRAME_TAIL) {
                vision_comm_rx.format_error_count++;
                vis_bad_code = vision_comm_command_buffer[0];
                vis_bad_len  = vision_comm_body_size;
                vis_bad_why  = 1U;   /* 1=tail mismatch */
            } else {
                checksum = 0U;
                for (index = 0U; index < xor_i; index++) {
                    checksum ^= vision_comm_command_buffer[index];
                }

                if (checksum != vision_comm_command_buffer[xor_i]) {
                    vision_comm_rx.xor_error_count++;
                    vis_bad_code = vision_comm_command_buffer[0];
                    vis_bad_len  = vision_comm_body_size;
                    vis_bad_why  = 2U;   /* 2=xor mismatch */
                } else {
                    /* 先提交帧内容，最后递增计数，避免任务读到半帧数据。 */
                    vision_comm_rx.function_code = vision_comm_command_buffer[0];
                    vision_comm_rx.payload_len   = (uint8_t)(xor_i - 1U);   /* 去掉功能码/XOR/帧尾 */
                    for (index = 0U; index < vision_comm_rx.payload_len; index++) {
                        vision_comm_rx.payload[index] = vision_comm_command_buffer[index + 1U];
                    }
                    vision_comm_rx.last_frame_type = VISION_COMM_FRAME_COMMAND;
                    vision_comm_rx.valid_frame_count++;
                    Vision_Comm_Queue();
                }
            }
        }
        Vision_Comm_Resync(data);
        break;

    case VISION_COMM_READ_QR_FUNCTION:
        /* 二维码帧只接受project-main定义的0x81功能码。 */
        if (data != VISION_COMM_QR_FUNCTION) {
            vision_comm_rx.format_error_count++;
            Vision_Comm_Resync(data);
        } else {
            vision_comm_qr_xor = data;
            vision_comm_state = VISION_COMM_READ_QR_LENGTH;
        }
        break;

    case VISION_COMM_READ_QR_LENGTH:
        /* 长度只描述ASCII数据区，不包含XOR和帧尾。 */
        if (data > VISION_COMM_QR_MAX_LENGTH) {
            vision_comm_rx.format_error_count++;
            Vision_Comm_Resync(data);
        } else {
            vision_comm_qr_length = data;
            vision_comm_qr_xor ^= data;
            vision_comm_index = 0U;
            vision_comm_state = (data == 0U) ?
                                VISION_COMM_READ_QR_XOR :
                                VISION_COMM_READ_QR_DATA;
        }
        break;

    case VISION_COMM_READ_QR_DATA:
        /* 接收二维码原始ASCII，并同步累计XOR。 */
        vision_comm_qr_buffer[vision_comm_index++] = data;
        vision_comm_qr_xor ^= data;
        if (vision_comm_index >= vision_comm_qr_length) {
            vision_comm_state = VISION_COMM_READ_QR_XOR;
        }
        break;

    case VISION_COMM_READ_QR_XOR:
        vision_comm_received_xor = data;
        vision_comm_state = VISION_COMM_READ_QR_TAIL;
        break;

    case VISION_COMM_READ_QR_TAIL:
        if (data != VISION_COMM_FRAME_TAIL) {
            vision_comm_rx.format_error_count++;
        } else if (vision_comm_received_xor != vision_comm_qr_xor) {
            vision_comm_rx.xor_error_count++;
        } else {
            /* 校验成功后复制到公开缓冲区，并补字符串结束符。 */
            for (index = 0U; index < vision_comm_qr_length; index++) {
                vision_comm_rx.qr_text[index] = (char)vision_comm_qr_buffer[index];
            }
            vision_comm_rx.qr_text[vision_comm_qr_length] = '\0';
            vision_comm_rx.qr_length = vision_comm_qr_length;
            vision_comm_rx.function_code = VISION_COMM_QR_FUNCTION;
            vision_comm_rx.last_frame_type = VISION_COMM_FRAME_QRCODE;
            vision_comm_rx.valid_frame_count++;
                    Vision_Comm_Queue();
        }
        Vision_Comm_Resync(data);
        break;

    default:
        vision_comm_rx.format_error_count++;
        Vision_Comm_Resync(data);
        break;
    }
}

/**
 * @brief 清空当前半帧；若当前字节恰好是帧头，则直接开始下一帧。
 */
static void Vision_Comm_Resync(uint8_t data)
{
    vision_comm_index = 0U;
    vision_comm_qr_length = 0U;
    vision_comm_qr_xor = 0U;
    vision_comm_received_xor = 0U;

    if (data == VISION_COMM_COMMAND_HEAD) {
        vision_comm_state = VISION_COMM_READ_COMMAND;
    } else if (data == VISION_COMM_QR_HEAD) {
        vision_comm_state = VISION_COMM_READ_QR_FUNCTION;
    } else {
        vision_comm_state = VISION_COMM_WAIT_HEAD;
    }
}
