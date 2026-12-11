#include "pid_tune.h"

#include <string.h>

#include "RCS_Motor_Upctrl.h"
#include "RCS_Debug.h"
#include "RCS_Usart.h"
#include "mechanism_control.h"

/* -------------------------------------------------------------------------- */
#define PID_TUNE_RX_BUF   64U

/* 遥测缓冲: 顺序必须与 PidTune_Channel 一致 */
float pid_tune_ch[PID_TUNE_CH_COUNT];

/* 诊断计数 */
volatile uint32_t pid_tune_tx_cnt;
volatile uint32_t pid_tune_rx_cnt;
volatile uint32_t pid_tune_cmd_ok;
volatile uint32_t pid_tune_cmd_err;
char              pid_tune_last_line[64];

/* 看门狗状态 */
volatile uint8_t  pid_tune_armed;
volatile uint16_t pid_tune_idle_cycles;

/* 串口与接收状态(仅中断/本模块使用) */
static RCS_PIN_USART     s_usart;
static volatile uint8_t  s_rx_buf[PID_TUNE_RX_BUF];
static volatile uint8_t  s_rx_idx;
static volatile uint8_t  s_rx_ready;
static uint8_t           s_tx_div_cnt;

/* -------------------------------------------------------------------------- */
static void        PidTune_IrqHandler(void);
static void        PidTune_ApplyLine(char* line);
static void        PidTune_SendAck(const char* s);
static const char* SkipSpace(const char* p);
static uint8_t     ParseFloat(const char** pp, float* out);
static uint8_t     ParseGains(const char* p, float* kp, float* ki, float* kd);
static uint8_t     GainsOk(float kp, float ki, float kd);
static void        ResetPidState(PID_Struct* pid);
static void        PidTune_Hold(void);

/**
 * @brief 串口接收中断: 逐字节收, 满一行(\\n 或 \\r)置 ready 供主循环处理。
 */
static void PidTune_IrqHandler(void)
{
    USART_TypeDef* u = s_usart.USARTx;
    uint8_t d;

    if (USART_GetITStatus(u, USART_IT_RXNE) != SET)
    {
        return;
    }

    d = (uint8_t)RCS_USART_Accept_Char(u);

    if (s_rx_ready == 0U)
    {
        if ((d == '\n') || (d == '\r'))
        {
            if (s_rx_idx > 0U)
            {
                s_rx_buf[s_rx_idx] = 0U;
                s_rx_ready = 1U;
                s_rx_idx = 0U;
            }
        }
        else if (s_rx_idx < (PID_TUNE_RX_BUF - 1U))
        {
            s_rx_buf[s_rx_idx] = d;
            s_rx_idx++;
        }
        else
        {
            s_rx_idx = 0U; /* 行太长: 丢弃重同步 */
        }
    }

    USART_ClearITPendingBit(u, USART_IT_RXNE);
}

static const char* SkipSpace(const char* p)
{
    while ((*p == ' ') || (*p == '\t') || (*p == ','))
    {
        p++;
    }
    return p;
}

/**
 * @brief 极简浮点解析(支持可选符号/整数/小数), 不依赖 strtof。
 * @return 1=解析到数字; 0=没有数字。
 */
static uint8_t ParseFloat(const char** pp, float* out)
{
    const char* p = SkipSpace(*pp);
    int   sign = 1;
    float val = 0.0f;
    float frac = 0.1f;
    uint8_t any = 0U;

    if ((*p == '+') || (*p == '-'))
    {
        if (*p == '-')
        {
            sign = -1;
        }
        p++;
    }
    while ((*p >= '0') && (*p <= '9'))
    {
        val = val * 10.0f + (float)(*p - '0');
        p++;
        any = 1U;
    }
    if (*p == '.')
    {
        p++;
        while ((*p >= '0') && (*p <= '9'))
        {
            val += (float)(*p - '0') * frac;
            frac *= 0.1f;
            p++;
            any = 1U;
        }
    }
    if (any == 0U)
    {
        return 0U;
    }

    *out = (sign < 0) ? -val : val;
    *pp = p;
    return 1U;
}

/**
 * @brief 解析最多3个增益; 仅 Kp 必填, 缺省项保持原值(填 -999 表示不改)。
 */
static uint8_t ParseGains(const char* p, float* kp, float* ki, float* kd)
{
    float v;

    *kp = -999.0f;
    *ki = -999.0f;
    *kd = -999.0f;

    if (ParseFloat(&p, &v) != 0U)
    {
        *kp = v;
    }
    else
    {
        return 0U;
    }
    if (ParseFloat(&p, &v) != 0U)
    {
        *ki = v;
    }
    if (ParseFloat(&p, &v) != 0U)
    {
        *kd = v;
    }
    return 1U;
}

static void ApplyGains(PID_Struct* pid, float kp, float ki, float kd)
{
    if (kp > -998.0f) { pid->P = kp; }
    if (ki > -998.0f) { pid->I = ki; }
    if (kd > -998.0f) { pid->D = kd; }
    ResetPidState(pid);
}

static void ResetPidState(PID_Struct* pid)
{
    /* 只清积分与微分状态; 不动 Last_Current: Mech_PID_Ctrl 的 D 是对测量值求导,
     * 若把 Last_Current 清 0 会在下一拍产生巨大微分尖峰。 */
    pid->Integral   = 0.0f;
    pid->Last_Error = 0.0f;
    pid->Last_Diff  = 0.0f;
}

/* 增益安全校验: 只校验被显式给出的项(-999 表示"不改"); 超上限返回0(拒绝) */
static uint8_t GainsOk(float kp, float ki, float kd)
{
    if ((kp > -998.0f) && ((kp > PID_TUNE_MAX_KP) || (kp < -PID_TUNE_MAX_KP))) { return 0U; }
    if ((ki > -998.0f) && ((ki > PID_TUNE_MAX_KI) || (ki < -PID_TUNE_MAX_KI))) { return 0U; }
    if ((kd > -998.0f) && ((kd > PID_TUNE_MAX_KD) || (kd < -PID_TUNE_MAX_KD))) { return 0U; }
    return 1U;
}

/* 失联/超限保护: 把目标锁到当前角, 让电机停住并清积分 */
static void PidTune_Hold(void)
{
    ext_motor.Out_Angle  = MotorNode_Get_Angle(&ext_motor);
    lift_motor.Out_Angle = MotorNode_Get_Angle(&lift_motor);
    ResetPidState(&ext_ang_pid);
    ResetPidState(&lift_ang_pid);
}

static void PidTune_SendAck(const char* s)
{
    RCS_USART_Send_Data(s_usart.USARTx, (uint8_t*)s, (uint8_t)strlen(s));
}

/**
 * @brief 处理一条完整命令, 大小写不敏感。
 */
static void PidTune_ApplyLine(char* line)
{
    char  cmd;
    float kp, ki, kd, v;

    /* 存最近一条命令, 便于 Watch 观察 */
    strncpy(pid_tune_last_line, line, sizeof(pid_tune_last_line) - 1U);
    pid_tune_last_line[sizeof(pid_tune_last_line) - 1U] = '\0';

    cmd = line[0];
    if ((cmd >= 'a') && (cmd <= 'z'))
    {
        cmd = (char)(cmd - 'a' + 'A');
    }

    switch (cmd)
    {
    case 'A': /* 伸缩角度环 */
        if ((ParseGains(line + 1, &kp, &ki, &kd) != 0U) && (GainsOk(kp, ki, kd) != 0U))
        {
            ApplyGains(&ext_ang_pid, kp, ki, kd);
            pid_tune_cmd_ok++;
            PidTune_SendAck("OK A\n");
        }
        else { pid_tune_cmd_err++; PidTune_SendAck("ERR A\n"); }
        break;

    case 'S': /* 伸缩速度环 */
        if ((ParseGains(line + 1, &kp, &ki, &kd) != 0U) && (GainsOk(kp, ki, kd) != 0U))
        {
            ApplyGains(&ext_spd_pid, kp, ki, kd);
            pid_tune_cmd_ok++;
            PidTune_SendAck("OK S\n");
        }
        else { pid_tune_cmd_err++; PidTune_SendAck("ERR S\n"); }
        break;

    case 'L': /* 升降角度环 */
        if ((ParseGains(line + 1, &kp, &ki, &kd) != 0U) && (GainsOk(kp, ki, kd) != 0U))
        {
            ApplyGains(&lift_ang_pid, kp, ki, kd);
            pid_tune_cmd_ok++;
            PidTune_SendAck("OK L\n");
        }
        else { pid_tune_cmd_err++; PidTune_SendAck("ERR L\n"); }
        break;

    case 'M': /* 升降速度环 */
        if ((ParseGains(line + 1, &kp, &ki, &kd) != 0U) && (GainsOk(kp, ki, kd) != 0U))
        {
            ApplyGains(&lift_spd_pid, kp, ki, kd);
            pid_tune_cmd_ok++;
            PidTune_SendAck("OK M\n");
        }
        else { pid_tune_cmd_err++; PidTune_SendAck("ERR M\n"); }
        break;

    case 'T': /* 伸缩目标角度 */
        {
            const char* p = line + 1;
            if ((ParseFloat(&p, &v) != 0U) &&
                (v >= PID_TUNE_TARGET_MIN) && (v <= PID_TUNE_TARGET_MAX))
            {
                ext_motor.Out_Angle = v;
                ResetPidState(&ext_ang_pid);
                pid_tune_cmd_ok++;
                PidTune_SendAck("OK T\n");
            }
            else { pid_tune_cmd_err++; PidTune_SendAck("ERR T range\n"); }
        }
        break;

    case 'U': /* 升降目标角度 */
        {
            const char* p = line + 1;
            if ((ParseFloat(&p, &v) != 0U) &&
                (v >= PID_TUNE_TARGET_MIN) && (v <= PID_TUNE_TARGET_MAX))
            {
                lift_motor.Out_Angle = v;
                ResetPidState(&lift_ang_pid);
                pid_tune_cmd_ok++;
                PidTune_SendAck("OK U\n");
            }
            else { pid_tune_cmd_err++; PidTune_SendAck("ERR U range\n"); }
        }
        break;

    case 'K': /* 心跳(静默, 不回包, 避免刷屏) */
        break;

    case 'H': /* 保持: 目标锁当前角 */
        ext_motor.Out_Angle  = MotorNode_Get_Angle(&ext_motor);
        lift_motor.Out_Angle = MotorNode_Get_Angle(&lift_motor);
        ResetPidState(&ext_ang_pid);
        ResetPidState(&lift_ang_pid);
        pid_tune_cmd_ok++;
        PidTune_SendAck("OK H\n");
        break;

    case 'Z': /* 复位PID状态 */
        ResetPidState(&ext_ang_pid);
        ResetPidState(&ext_spd_pid);
        ResetPidState(&lift_ang_pid);
        ResetPidState(&lift_spd_pid);
        pid_tune_cmd_ok++;
        PidTune_SendAck("OK Z\n");
        break;

    case 'P': /* 心跳 */
        PidTune_SendAck("ACK\n");
        break;

    default:
        pid_tune_cmd_err++;
        PidTune_SendAck("ERR\n");
        break;
    }
}

/**
 * @brief 初始化调试串口(会顶替视觉的接收中断)。
 */
void PidTune_Init(RCS_PIN_USART usart_map)
{
    s_usart   = usart_map;
    s_rx_idx  = 0U;
    s_rx_ready = 0U;
    s_tx_div_cnt = 0U;

    pid_tune_tx_cnt  = 0U;
    pid_tune_rx_cnt  = 0U;
    pid_tune_cmd_ok  = 0U;
    pid_tune_cmd_err = 0U;

    RCS_USART_Config(usart_map.USARTx,
                     usart_map.GPIOx,
                     usart_map.GPIO_Pin_Tx,
                     usart_map.GPIO_Pin_Rx,
                     PidTune_IrqHandler,
                     PID_TUNE_BAUD,
                     PID_TUNE_PRI);

    /* 上电横幅: 用串口助手/上位机都能看到, 用来确认"板子在发/波特率对/线接对" */
    PidTune_SendAck("PIDTUNE READY\n");
}

/**
 * @brief 周期任务: 处理一条已到达命令 + 发送一帧遥测。
 */
void PidTune_Update(void)
{
    /* 1) 处理命令 */
    if (s_rx_ready != 0U)
    {
        char line[PID_TUNE_RX_BUF];
        uint8_t i = 0U;

        while ((i < (PID_TUNE_RX_BUF - 1U)) && (s_rx_buf[i] != 0U))
        {
            line[i] = (char)s_rx_buf[i];
            i++;
        }
        line[i] = '\0';
        s_rx_ready = 0U;
        pid_tune_rx_cnt++;

        if (i > 0U)
        {
            pid_tune_idle_cycles = 0U;   /* 收到任何命令 = 上位机在线 */
            pid_tune_armed = 1U;
            PidTune_ApplyLine(line);
        }
    }

    /* 2) 失联看门狗: 上位机在线才允许保持目标; 断联超时 -> 锁当前角停住 */
#if (PID_TUNE_TIMEOUT_CYCLES > 0U)
    if (pid_tune_armed != 0U)
    {
        if (pid_tune_idle_cycles < 60000U)
        {
            pid_tune_idle_cycles++;
        }
        if (pid_tune_idle_cycles > PID_TUNE_TIMEOUT_CYCLES)
        {
            PidTune_Hold();
            pid_tune_armed = 0U;
            pid_tune_idle_cycles = 0U;
        }
    }
#endif

    /* 3) 组帧: 顺序与 PidTune_Channel 一致 */
    pid_tune_ch[PID_TUNE_CH_TARGET_ANGLE] = ext_motor.Out_Angle;
    pid_tune_ch[PID_TUNE_CH_ACT_ANGLE]    = MotorNode_Get_Angle(&ext_motor);
    pid_tune_ch[PID_TUNE_CH_TARGET_SPEED] = (float)ext_motor.Out_Spd;
    pid_tune_ch[PID_TUNE_CH_ACT_SPEED]    = (float)ext_motor.Now_Speed;
    pid_tune_ch[PID_TUNE_CH_CURRENT]      = (float)ext_motor.Out_Current;
    pid_tune_ch[PID_TUNE_CH_ERROR]        = pid_tune_ch[PID_TUNE_CH_TARGET_ANGLE]
                                          - pid_tune_ch[PID_TUNE_CH_ACT_ANGLE];

    /* 分频发送: 波特率低时降低上报频率, 避免阻塞发送拖累控制循环 */
    s_tx_div_cnt++;
    if (s_tx_div_cnt >= PID_TUNE_TX_DIV)
    {
        s_tx_div_cnt = 0U;
        JustFloat_Printf(pid_tune_ch, PID_TUNE_CH_COUNT, s_usart);
        pid_tune_tx_cnt++;
    }
}
