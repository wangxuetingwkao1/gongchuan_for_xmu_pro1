#ifndef DBG_LINK_H_
#define DBG_LINK_H_

#include <stdint.h>
#include "RCS_Pin_Mapping.h"

/* ============================================================================
 * 通用调试链路 (Debug Link)  —  给上位机 pid_tuner 用的在线调参/观测通道
 *
 * 物理层 : 独立一路串口(不抢视觉口), USART1(PA9=TX/PA10=RX)，BT04/USB由下面define选择
 * 上行   : JustFloat, 每组 N 个 float(小端) + 帧尾 00 00 80 7F (VOFA 兼容)
 *          发哪些量由命令 R 选择, 顺序 = 上位机请求的顺序
 * 下行   : ASCII 行, \n 结尾, 大小写不敏感
 *   R id,id,...  选上行通道(<=DBG_TX_MAX); R 空 = 回默认组
 *   Q            dump 参数表: 每行 "#id,name,type,unit,min,max,rw,scope,desc"
 *   B id,id,...  低频状态组，VF行分批回传；曲线仍使用R通道
 *   Q id         回读一个值 -> "V <id> <value>"
 *   W id value   写可写参数(只读/越界 -> ERR) -> "OK W <id>"
 *   T/U <deg>    伸缩/升降 目标角(转子度, 带量程保护)
 *   H            保持(底盘停 + 舵机锁当前角 + ext/lift 锁当前角)
 *   Z            复位四个 PID 积分/微分
 *   D 0/1        关闭/开启状态诊断DS和视觉逐帧EV记录，不改变业务动作
 *   P/K          P回ACK，K静默；当前面板不自动发K
 *   JE/JL/JG/JT/JC <rel>  相对: 伸缩/升降/云台/料盘/夹爪(度)
 *   JD/JK <mm>            相对: 伸缩/升降(mm)
 *   AE/AL/AG/AT/AC <abs>  绝对: 伸缩/升降(转子度)/云台/料盘/夹爪(舵机度)
 *   S <on> <amp_mm> <period_ms>  底盘伺服阶跃测试(合成目标, 不依赖视觉/定位)
 * 安全   : H软件停止；失联看门狗当前关闭；参数量程和只读保护
 * ========================================================================== */

#define DBG_TX_MAX          44U
#define DBG_RX_BUF          256U    /* Up to44 telemetry IDs; uint8 indices require buffer<=256. */
#define DBG_TIMEOUT_CYCLES  0U    /* 0=关看门狗(调试期); 之前=100(500ms->Hold_All, 疑似卡死点) */
/* 1=BT04，0=CH343；同一调试口，切换后重新编译烧录。失联不停车。 */
/* 调试口二选一：改 DBG_LINK_MODE 即可。0=CH343/460800，1=BT04/115200。 */
#define DBG_LINK_MODE_CH343 0
#define DBG_LINK_MODE_BT04  1
#ifndef DBG_LINK_MODE
#define DBG_LINK_MODE       DBG_LINK_MODE_CH343  /* USART1 调试口，460800 */
#endif
#ifndef DBG_LINK_BT04
#define DBG_LINK_BT04       (DBG_LINK_MODE == DBG_LINK_MODE_BT04)
#endif
#if DBG_LINK_BT04
#define DBG_BAUD            115200U
#define DBG_TX_BYTES_PER_SEC 3200U /* 所有调试消息合计；给BT04无线出口留余量 */
#define DBG_FAST_MAX        12U
#define DBG_WAVE_PERIOD_US  50000U /* 快速12通道20Hz */
#define DBG_STATE_PERIOD_US 200000U
#define DBG_EVENT_PERIOD_US 200000U
#else
#define DBG_BAUD            460800U
#define DBG_TX_BYTES_PER_SEC 32000U
#define DBG_FAST_MAX        DBG_TX_MAX
#define DBG_WAVE_PERIOD_US  10000U
#define DBG_STATE_PERIOD_US 0U
#define DBG_EVENT_PERIOD_US 0U
#endif
#define DBG_PRI             0x02U
#define DBG_TX_DIV          2U      /* 上报分频: 5ms x 2 = 100Hz */
#define DBG_TARGET_MIN      (-50000.0f)   /* T/U 目标角范围(转子度) */
#define DBG_TARGET_MAX      (50000.0f)

typedef enum { DBG_T_F32 = 0, DBG_T_U8, DBG_T_U32 } DbgType;

/* 表是 const; 值通过 ptr 指向可变的全局变量 -> 运行期照样改 */
typedef struct
{
    uint16_t    id;
    const char* name;
    DbgType     type;
    void*       ptr;
    float       min;      /* 写范围(min==max 表示不校验) */
    float       max;
    const char* unit;
    uint8_t     rw;       /* 1=可写 0=只读 */
    char        scope;    /* 'G'抓取 'P'放置 'B'都 'V'视觉 'M'机构 'S'系统 */
    const char* desc;
} DbgItem;

/* 参数ID: 只追加, 不改已有编号(否则上位机保存的 JSON 会错位) */
typedef enum
{
    /* A 底盘视觉伺服(rw) */
    DBG_SERVO_MODE = 1, DBG_SERVO_KP, DBG_SERVO_KSQRT, DBG_SERVO_KI, DBG_SERVO_KD, DBG_SERVO_ISUM,
    DBG_SERVO_VMAX, DBG_SERVO_DEAD, DBG_SERVO_STABLE, DBG_SERVO_DIRX, DBG_SERVO_DIRY, DBG_SERVO_HOLDYAW,
    DBG_SERVO_TX, DBG_SERVO_TY,
    DBG_RING_GAIN, DBG_RING_VMAX, DBG_RING_DEAD, DBG_RING_STABLE, DBG_RING_DIRX, DBG_RING_DIRY,
    /* B 底盘伺服观测(ro) */
    DBG_SDBG_DIST, DBG_SDBG_VX, DBG_SDBG_VY, DBG_SDBG_STATE, DBG_SDBG_CALLS,
    /* C 机构PID(rw) */
    DBG_EASP, DBG_EASI, DBG_EASD, DBG_EAAP, DBG_EAAI, DBG_EAAD,
    DBG_ELSP, DBG_ELSI, DBG_ELSD, DBG_ELAP, DBG_ELAI, DBG_ELAD,
    DBG_EASO, DBG_EAAO, DBG_ELSO, DBG_ELAO,
    /* D 机构标定/阈值(rw) */
    DBG_EXT_K, DBG_LIFT_K, DBG_EXT_DIR, DBG_LIFT_DIR, DBG_GIM_ZERO, DBG_GIM_BACK, DBG_GIM_DIR,
    DBG_DBG_ERR, DBG_OPEN, DBG_CLOSE,
    /* E 抓取参数(rw) */
    DBG_G_EXT, DBG_G_DOWN, DBG_G_PLACE_GIM, DBG_G_HOME_GIM, DBG_G_PICK_GIM, DBG_G_EXTPOS,
    DBG_G_LIFTTOP, DBG_G_LIFTPOS, DBG_CLAW_DLY, DBG_TRAY1, DBG_TRAY2, DBG_TRAY3,
    DBG_G3_REP, DBG_ALIGN, DBG_C42TGT, DBG_AUTO,
    /* F 放置参数(rw) */
    DBG_P_LIFTTOP, DBG_P_PICKEXT, DBG_P_PICKDOWN, DBG_P_EXT, DBG_P_DOWN, DBG_P_PICKGIM, DBG_P_PLACEGIM,
    /* G 状态机/诊断(ro) */
    DBG_S_GRAB, DBG_S_G3, DBG_S_P, DBG_S_PCNT, DBG_S_PTH, DBG_S_GATE, DBG_S_MRET, DBG_S_MARM,
    DBG_S_MAGE, DBG_S_PHOLD, DBG_S_TWAIT, DBG_S_TERR, DBG_S_C42S, DBG_S_C42T, DBG_S_C42M,
    DBG_S_RAGE, DBG_S_RSKIP, DBG_S_G3T, DBG_S_PT,
    /* H 视觉(ro) */
    DBG_V_OBJCNT, DBG_V_OBJX, DBG_V_OBJY, DBG_V_OBJZ, DBG_V_OBJUS,
    DBG_V_RINGCNT, DBG_V_RINGX, DBG_V_RINGY, DBG_V_RID, DBG_V_RSTB, DBG_V_RUS, DBG_V_RSEL,
    DBG_V_VFC, DBG_V_FERR, DBG_V_XERR, DBG_V_FUNC, DBG_V_LFT,
    /* I 机构实时(ro) */
    DBG_M_ENOWA, DBG_M_LNOWA, DBG_M_ENOWS, DBG_M_LNOWS, DBG_M_ENOWC, DBG_M_LNOWC,
    DBG_M_EOUT, DBG_M_LOUT, DBG_M_EDIST, DBG_M_LDIST,
    DBG_M_GA, DBG_M_GT, DBG_M_TA, DBG_M_TT, DBG_M_CA, DBG_M_CT,
    /* J 系统(ro) */
    DBG_SYS_YAW, DBG_SYS_YAWSPD, DBG_SYS_TICK,
    /* 底盘阶跃测试 */
    DBG_ST_ON, DBG_ST_AMP, DBG_ST_PER, DBG_ST_PHASE, DBG_ST_CNT,
    /* 追加(不动上面的号): 三连放入口 */
    DBG_S_PLT,
    /* 追加: 全场定位快照 */
    DBG_GPS_X, DBG_GPS_Y, DBG_GPS_Z,
    /* 追加: 底盘轮速环 PID(4轮) + 轮速遥测(4轮 目标/实际) */
    DBG_AGVSP0_P, DBG_AGVSP0_I, DBG_AGVSP0_D,
    DBG_AGVSP1_P, DBG_AGVSP1_I, DBG_AGVSP1_D,
    DBG_AGVSP2_P, DBG_AGVSP2_I, DBG_AGVSP2_D,
    DBG_AGVSP3_P, DBG_AGVSP3_I, DBG_AGVSP3_D,
    DBG_AGVW0_T, DBG_AGVW0_A, DBG_AGVW1_T, DBG_AGVW1_A,
    DBG_AGVW2_T, DBG_AGVW2_A, DBG_AGVW3_T, DBG_AGVW3_A,
    DBG_RAMPMS,
    DBG_FFGAIN,
     DBG_HOLDCASE,
     /* 追加: 码垛(0x44 action=0 触发的独立状态机) */
     DBG_STK_LAYER, DBG_STK_DZ, DBG_STK_DEAD, DBG_ST, DBG_STK_ERR, DBG_STK_SLOT,
     /* 追加: 0x61 整车旋转(陀螺闭环) */
     DBG_ROT_DIR, DBG_ROT_DEAD, DBG_ROT_KP, DBG_ROT_TO, DBG_ROT_BUSY, DBG_ROT_ERR, DBG_ROT_N,
     /* 追加: 0x61 收到的目标角/速度(只读, 面板显示"收到的偏航角") */
     DBG_ROT_TGT, DBG_ROT_SPD,
     /* 追加: 0x31(14字节帧) 视觉yaw 纠航向 */
     DBG_YAW_KP, DBG_YAW_DEAD, DBG_YAW_MAX, DBG_YAW_LIMIT, DBG_YAW_DIR, DBG_YAW_NOW, DBG_YAW_OK, DBG_V_RYAW,
     /* 追加: 码垛面板入口 */
     DBG_STK_TEST, DBG_STK_SLOT_SEL,
     /* append: vision parser diag */
     DBG_V_BADCODE, DBG_V_BADLEN, DBG_V_BADWHY,
     /* append: stacking pre-align */
     DBG_STK_AUTO, DBG_STK_PREALIGN, DBG_STK_TX, DBG_STK_TY, DBG_STK_ODLY,
     /* append: grab-back machine */
     DBG_BACK_TEST, DBG_BACK_LOOP, DBG_BACK_TX, DBG_BACK_TY, DBG_BACK_EXT, DBG_BACK_DOWN, DBG_BACK_ST,
     DBG_BACK_DEAD, DBG_BACK_YDEAD, DBG_BACK_EN,
     /* append: servo response scale */
     DBG_SRV_SCALE_N, DBG_SRV_SCALE_S,
     /* append: stacking gain/vmax + 4-wheel speed pid (one set) */
     DBG_STACK_GAIN, DBG_STACK_VMAX, DBG_STKSP_P, DBG_STKSP_I, DBG_STKSP_D,
     DBG_ID_END
} DbgId;

void DbgLink_Init(RCS_PIN_USART usart_map);
void DbgLink_Update(void);
void DbgLink_SampleWheels(void);

/* 阶跃测试状态(UpctrlTask 里伺服调用依据; 0=关) */
extern volatile uint8_t  dbg_step_on;
extern volatile float    dbg_step_amp;
extern volatile uint16_t dbg_step_period_ms;
extern volatile uint8_t  dbg_step_phase;
extern volatile uint32_t dbg_step_cnt;

#endif /* DBG_LINK_H_ */
