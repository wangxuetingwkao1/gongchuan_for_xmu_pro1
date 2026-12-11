#ifndef PID_TUNE_H_
#define PID_TUNE_H_

#include <stdint.h>
#include "RCS_Pin_Mapping.h"

/* ============================================================================
 * 上位机 PID 调试模块
 *
 * 功能: 把伸缩电机(ID6)的"目标角度 / 编码器实际角度 / 目标速度 / 实际速度 /
 *       输出电流 / 误差"以 VOFA+ JustFloat 协议实时发到串口, 同时接收上位机
 *       下发的调参命令, 免重烧改 PID。
 *
 * 串口: 调试期临时占用视觉串口 USART6(TX=PC6, RX=PC7), 115200/460800 8N1。
 *       PID_TUNE_ENABLE=0 即恢复原视觉功能(见 UpctrlTask.c)。
 *
 * 协议:
 *   板子 -> 上位机 (每控制周期发一帧, JustFloat):
 *       6 个 float(小端) + 帧尾 00 00 80 7F
 *       通道顺序见 PidTune_Channel
 *   上位机 -> 板子 (ASCII, 以 \n 结尾, 大小写不敏感):
 *       A kp ki kd    设置伸缩"角度环"PID
 *       S kp ki kd    设置伸缩"速度环"PID
 *       L kp ki kd    设置升降"角度环"PID
 *       M kp ki kd    设置升降"速度环"PID
 *       T <deg>       直接把伸缩目标角度设为 deg (绝对, 电机转子度)
 *       U <deg>       直接把升降目标角度设为 deg
 *       H             保持: 把伸缩/升降目标锁到当前角度(急停)
 *       Z             复位 PID 积分与微分状态(去积累)
 *       P             心跳, 回 ACK
 *   回显: 收到有效命令后回一行 "OK <cmd>\n", 出错回 "ERR\n"
 * ========================================================================== */

/* 1=启用调试通道(占用USART6, 视觉暂时不可用); 0=恢复视觉 */
#ifndef PID_TUNE_ENABLE
#define PID_TUNE_ENABLE 0
#endif

/* 调试串口波特率(需与上位机一致)。115200 任何 USB-TTL 都稳, 推荐用这个。 */
#define PID_TUNE_BAUD   5000000U   /* 5M: 需 USB-TTL 驱动支持, 线尽量短 */
/* 遥测发送分频: 每 N 个控制周期发一帧。控制周期5ms, N=2 -> 100Hz 上报。
 * 波特率越低, 分频就应越大, 否则阻塞发送会拖累控制循环。 */
#define PID_TUNE_TX_DIV 2U
/* 调试串口中断优先级(与视觉一致: 抢占0/子优先级2) */
#define PID_TUNE_PRI    0x02U

/* ============================================================================
 * 安全限制(非常重要: 按你的机构实际行程/电机改这些值!)
 * --------------------------------------------------------------------------
 * 目的: 防止手滑下发一个离谱的目标角/增益, 把机构怼到机械限位或剧烈振荡。
 * ========================================================================== */
/* 允许的目标角范围(电机转子度, 绝对)。超出直接拒绝, 不下发。
 * 默认给的是"有限但宽松"的范围, 请改成你机构真实可达范围。 */
#define PID_TUNE_TARGET_MIN    (-20000.0f)
#define PID_TUNE_TARGET_MAX    ( 20000.0f)
/* 允许的PID增益上限(绝对值)。超出直接拒绝。 */
#define PID_TUNE_MAX_KP        (2000.0f)
#define PID_TUNE_MAX_KI        ( 200.0f)
#define PID_TUNE_MAX_KD        ( 500.0f)

/* 失联看门狗: 上位机需周期发 'K'(心跳)。连续这么多个控制周期(×5ms)没收到
 * 任何命令, 就自动"保持"(目标锁当前角)并解除武装, 防止工具断了电机还在走。
 * 100 周期 = 500ms。设为 0 可关闭看门狗。 */
#define PID_TUNE_TIMEOUT_CYCLES  100U

/* 遥测通道顺序(上位机按此解析, 勿随意改动顺序) */
typedef enum
{
    PID_TUNE_CH_TARGET_ANGLE = 0, /* 目标角度(转子度) */
    PID_TUNE_CH_ACT_ANGLE,        /* 编码器实际角度(转子度) */
    PID_TUNE_CH_TARGET_SPEED,     /* 角度环输出=速度环目标(rpm) */
    PID_TUNE_CH_ACT_SPEED,        /* 实际转速(rpm) */
    PID_TUNE_CH_CURRENT,          /* 速度环输出=电流 */
    PID_TUNE_CH_ERROR,            /* 角度误差 = 目标 - 实际 */
    PID_TUNE_CH_COUNT
} PidTune_Channel;

/* 遥测缓冲, 可在 Keil Watch 展开观察 */
extern float pid_tune_ch[PID_TUNE_CH_COUNT];

/* 诊断计数(Watch 可看) */
extern volatile uint32_t pid_tune_tx_cnt;
extern volatile uint32_t pid_tune_rx_cnt;
extern volatile uint32_t pid_tune_cmd_ok;
extern volatile uint32_t pid_tune_cmd_err;
extern char              pid_tune_last_line[64];

/* 看门狗状态(Watch 可看): armed=1 表示处于"上位机在线"状态 */
extern volatile uint8_t  pid_tune_armed;
extern volatile uint16_t pid_tune_idle_cycles;

/* 初始化: 绑定串口并开启接收中断 */
void PidTune_Init(RCS_PIN_USART usart_map);

/* 周期调用(建议与控制周期同频, 在 Mech_Update 之后): 发遥测 + 处理命令 */
void PidTune_Update(void);

#endif /* PID_TUNE_H_ */
