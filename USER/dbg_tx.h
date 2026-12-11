#ifndef AGV_DBG_TX_H
#define AGV_DBG_TX_H

/* 只供dbg_link.c使用：完整记录入队，TXE每次发一个字节，不等待TC。
 * 队满立即返回；ACK优先于参数表，参数表优先于可抽样的观测数据。
 * UART接收中断沿用原入口。视觉串口、CAN和机构控制不使用此队列。 */
#define DBG_TX_PACKET_MAX 768U
#define DBG_TX_SLOTS 5U
#define DBG_TX_REPLY 0U
#define DBG_TX_BULK 1U
#define DBG_TX_LIVE 2U
typedef struct { uint16_t size; uint8_t data[DBG_TX_PACKET_MAX]; } DbgTx_Packet;
static DbgTx_Packet tx_packets[3][DBG_TX_SLOTS];
static volatile uint8_t tx_head[3], tx_tail[3];
static volatile uint16_t tx_credit;
static volatile uint8_t tx_active = 3U;
static uint16_t tx_offset;
static uint32_t tx_last_us, tx_fraction;
static USART_TypeDef *tx_uart;
volatile uint32_t dbg_tx_bytes, dbg_tx_skipped, dbg_tx_highwater;
volatile uint32_t dbg_state_skipped, dbg_event_skipped;
volatile uint32_t dbg_update_us, dbg_update_max_us, dbg_loop_gap_us, dbg_loop_gap_max_us;
static uint8_t dbg_transport_bt04 = DBG_LINK_BT04;

static uint8_t DbgTx_CanPush(uint8_t kind)
{
    return (uint8_t)((tx_head[kind] + 1U) % DBG_TX_SLOTS) != tx_tail[kind];
}
static uint16_t DbgTx_Depth(void)
{
    uint8_t i; uint16_t n = 0U;
    for (i=0U; i<3U; i++) n += (tx_head[i]+DBG_TX_SLOTS-tx_tail[i]) % DBG_TX_SLOTS;
    return n;
}
static uint8_t DbgTx_Push(uint8_t kind, const void *data, uint16_t size)
{
    uint8_t head; uint16_t depth;
    if (!size) return 1U;
    if (size > DBG_TX_PACKET_MAX || !DbgTx_CanPush(kind)) { dbg_tx_skipped++; return 0U; }
    head = tx_head[kind];
    memcpy(tx_packets[kind][head].data, data, size);
    tx_packets[kind][head].size = size;
    __DMB(); /* 先复制数据，再发布队头；中断不能读到半包。 */
    tx_head[kind] = (uint8_t)((head + 1U) % DBG_TX_SLOTS);
    depth = DbgTx_Depth();
    if (depth > dbg_tx_highwater) dbg_tx_highwater = depth;
    return 1U;
}
static void DbgTx_CancelBulk(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    /* 已经开始的记录必须发完；只丢弃尚未发送的旧快照/旧表。 */
    tx_head[DBG_TX_BULK] = tx_active == DBG_TX_BULK ?
        (uint8_t)((tx_tail[DBG_TX_BULK]+1U)%DBG_TX_SLOTS) : tx_tail[DBG_TX_BULK];
    if (!mask) __enable_irq();
}
/* 拉表/换曲线时清掉尚未发送的旧遥测，避免旧定位延后到达冒充新值。 */
static void DbgTx_CancelLive(void)
{
    uint32_t mask=__get_PRIMASK(); uint8_t keep;
    __disable_irq();
    keep=tx_active == DBG_TX_LIVE ? 1U : 0U;
    dbg_tx_skipped+=(tx_head[DBG_TX_LIVE]+DBG_TX_SLOTS-tx_tail[DBG_TX_LIVE])%DBG_TX_SLOTS-keep;
    tx_head[DBG_TX_LIVE]=keep ? (uint8_t)((tx_tail[DBG_TX_LIVE]+1U)%DBG_TX_SLOTS) : tx_tail[DBG_TX_LIVE];
    if (!mask) __enable_irq();
}
static void DbgTx_Init(USART_TypeDef *uart, uint32_t now)
{
    tx_uart=uart; USART_ITConfig(tx_uart,USART_IT_TXE,DISABLE);
    memset((void *)tx_head,0,sizeof(tx_head)); memset((void *)tx_tail,0,sizeof(tx_tail));
    tx_active=3U; tx_offset=tx_credit=0U; tx_last_us=now; tx_fraction=0U;
    dbg_tx_bytes=dbg_tx_skipped=dbg_tx_highwater=0U;
    dbg_state_skipped=dbg_event_skipped=0U;
    dbg_update_us=dbg_update_max_us=dbg_loop_gap_us=dbg_loop_gap_max_us=0U;
    USART_ITConfig(tx_uart,USART_IT_TXE,DISABLE);
}
static void DbgTx_Service(uint32_t now)
{
    uint32_t elapsed=(uint32_t)(now-tx_last_us), earned, mask;
    uint32_t cap = DBG_LINK_BT04 ? 32U : 320U;
    if (elapsed > 100000U) elapsed=100000U; /* 无连接时不积累长时间突发额度。 */
    tx_fraction += elapsed * DBG_TX_BYTES_PER_SEC;
    earned=tx_fraction/1000000U; tx_fraction%=1000000U; tx_last_us=now;
    mask=__get_PRIMASK(); __disable_irq();
    earned += tx_credit; tx_credit=(uint16_t)(earned>cap?cap:earned);
    if (tx_credit && DbgTx_Depth()) USART_ITConfig(tx_uart,USART_IT_TXE,ENABLE);
    if (!mask) __enable_irq();
}
static void DbgTx_Irq(void)
{
    DbgTx_Packet *p; uint8_t i;
    if (!tx_uart) return;
    if (!(tx_uart->SR & USART_SR_TXE) || !(tx_uart->CR1 & USART_CR1_TXEIE)) return;
    if (!tx_credit) { USART_ITConfig(tx_uart,USART_IT_TXE,DISABLE); return; }
    if (tx_active == 3U)
    {
        for (i=0U; i<3U; i++) if (tx_tail[i]!=tx_head[i]) { tx_active=i; break; }
        if (tx_active == 3U) { USART_ITConfig(tx_uart,USART_IT_TXE,DISABLE); return; }
        tx_offset=0U;
    }
    p=&tx_packets[tx_active][tx_tail[tx_active]];
    USART_SendData(tx_uart,p->data[tx_offset++]); tx_credit--; dbg_tx_bytes++;
    if (tx_offset == p->size)
    {
        tx_tail[tx_active]=(uint8_t)((tx_tail[tx_active]+1U)%DBG_TX_SLOTS);
       tx_active=3U;
    }
    if (!tx_credit || !DbgTx_Depth()) USART_ITConfig(tx_uart,USART_IT_TXE,DISABLE);
}
#endif
