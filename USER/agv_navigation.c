#include "agv_navigation.h"
#include "loc_source.h"
#include "rcs.h"
#include "GPS_Action.h"
#include <math.h>

extern volatile uint8_t nav_start_area;
volatile float nav_turn_dead = 1.0f; /* 主表转完、到站复核使用同一个角度窗口 */

/* ==================== 启停区1跑点 ==================== */
/* 两区均按1→2→4→5→6→8→9→10→11运行。X/Y单位mm，yaw单位度。 */
/* 点3/7仅保留旧表项，原料直接去粗加工。 */

/* 点1：扫码区。 */
volatile Action_Pose qr_point = {-1064.647f, 146.962f, -90.0f};
volatile AgvNav_Setting qr_point_route = {NAV_XY, 1U};

/* 点2：第一轮原料。 */
volatile Action_Pose material_1 = {-105.996f, 1024.97f, 0.0f};
/* 扫码后保持-90°沿+Y前进，再转向原料区。 */
volatile AgvNav_Setting material_1_route = {NAV_YX, 1U};

/* 点3：第一轮原料到粗加工过渡。 */
volatile Action_Pose raw_exit_1 = {-1010.094f, 1050.0f, 180.0f};
volatile AgvNav_Setting raw_exit_1_route = {NAV_YX, 1U};

/* 点4：第一轮粗加工。 */
volatile Action_Pose process_1 = {-1815.648f, 1002.975f, 180.0f};
volatile AgvNav_Setting process_1_route = {NAV_XY, 1U};

/* 点5：第一轮暂存。 */
volatile Action_Pose storage_1 = {-1033.073f, 1788.047f, 90.0f};
volatile AgvNav_Setting storage_1_route = {NAV_YX, 1U};

/* 点6：第二轮原料。 */
volatile Action_Pose material_2 = {-151.031f, 1063.701f, 0.0f};
volatile AgvNav_Setting material_2_route = {NAV_XY, 1U};

/* 点7：第二轮原料到粗加工过渡。 */
volatile Action_Pose raw_exit_2 = {-1010.359f, 1050.0f, 180.0f};
volatile AgvNav_Setting raw_exit_2_route = {NAV_YX, 1U};

/* 点8：第二轮粗加工。 */
volatile Action_Pose process_2 = {-1808.772f, 985.537f, 180.0f};
volatile AgvNav_Setting process_2_route = {NAV_XY, 1U};

/* 点9：第二轮码垛。 */
volatile Action_Pose storage_2 = {-1033.073f, 1788.046f, 90.0f};
volatile AgvNav_Setting storage_2_route = {NAV_YX, 1U};

/* 点10：返程过渡。保持90°接点11的Y段。 */
volatile Action_Pose to_start = {-200.0f, 1923.0f, 90.0f};
volatile AgvNav_Setting to_start_route = {NAV_XY, 1U};

/* 点11：返回所选启停区。 */
volatile Action_Pose start_point = {53.658f, 20.815f, 0.0f};
volatile AgvNav_Setting start_point_route = {NAV_YX, 1U};

const AgvNav_Point nav_points[AGV_NAV_POINT_COUNT] = {
    {&qr_point, &qr_point_route}, /* 1 扫码区 */
    {&material_1, &material_1_route}, /* 2 第一轮原料 */
    {&raw_exit_1, &raw_exit_1_route}, /* 3 第一轮原料到粗加工过渡 */
    {&process_1, &process_1_route}, /* 4 第一轮粗加工 */
    {&storage_1, &storage_1_route}, /* 5 第一轮暂存 */
    {&material_2, &material_2_route}, /* 6 第二轮原料 */
    {&raw_exit_2, &raw_exit_2_route}, /* 7 第二轮原料到粗加工过渡 */
    {&process_2, &process_2_route}, /* 8 第二轮粗加工 */
    {&storage_2, &storage_2_route}, /* 9 第二轮码垛 */
    {&to_start, &to_start_route}, /* 10 返程过渡 */
    {&start_point, &start_point_route}, /* 11 返回所选启停区 */
};

/* 旧地图只随路线保存和回读。两区均按实测点运行，不根据矩形干预底盘。 */
volatile AgvField_Rect field_outer = {-2100.0f, 0.0f, 0.0f, 2100.0f, 1U};
volatile AgvField_Rect field_blocks[4] =
{
    {-1850.0f, -1100.0f, 250.0f, 1000.0f, 1U},
    {-1850.0f, -1100.0f, 1100.0f, 1850.0f, 1U},
    {-1000.0f, -250.0f, 250.0f, 1000.0f, 1U},
    {-1000.0f, -250.0f, 1100.0f, 1850.0f, 1U}
};
volatile uint8_t field_reverse_x = 0U;
volatile uint8_t field_reverse_y = 0U;
volatile uint8_t field_axes_confirmed = 1U;
volatile uint8_t field_warn_only = 1U; /* 旧面板兼容 */
volatile uint8_t field_guard_enabled = 0U;
volatile uint8_t field_center_mode = 1U;
volatile uint8_t nav_simple_version = 2U; /* 只读：主表点号1～11 */
volatile float field_lookahead_s = 0.3f;
volatile float field_edge_tolerance_mm = 5.0f;
volatile uint8_t field_fault; /* 2数值无效，6轴向改变 */
volatile uint8_t field_hit; /* 6数值无效 */
volatile uint8_t field_limit; /* 0正常，2数值无效 */
volatile uint8_t field_clear_fault;
volatile uint8_t field_local_debug;

/* 旧协议保留字段，仅供旧文件迁移；新保护算法完全不读取这些尺寸/扩边值。 */
volatile float field_body_length_mm = 300.0f;
volatile float field_body_width_mm = 300.0f;
volatile float field_margin_mm = 0.0f;
volatile float field_edge_margin_mm = 0.0f;

/* ==================== 面板编辑缓冲 ==================== */
volatile uint8_t nav_edit_point = 1U;
volatile uint8_t nav_edit_kind; /* 兼容字段，只允许0=目标；旧转向点操作拒绝 */
volatile uint8_t nav_edit_cmd;
volatile uint8_t nav_edit_order, nav_edit_ready, nav_edit_result;
volatile uint32_t nav_edit_seq;
volatile float nav_edit_x, nav_edit_y, nav_edit_yaw;
volatile uint8_t field_edit_index = 1U;
volatile uint8_t field_edit_cmd, field_edit_ready, field_edit_result;
volatile uint32_t field_edit_seq;
volatile float field_edit_x_min, field_edit_x_max, field_edit_y_min, field_edit_y_max;

/* ==================== 执行状态 ==================== */
/* 点1/2转向模式：1先转后走（默认），0边走边转。其余运行点始终先转。
 * 转速由mis_nav_turn_speed控制；转完后平移仍持续纠航向，不因小角差反复原地转。 */
volatile uint8_t nav_turn_first = 1U;
volatile float nav_small_lateral_mm = 200.0f; /* 区2回启停区，末段X差值在此范围内直接低速补齐。 */
volatile uint8_t nav_turning; /* 只读：1正在起步前原地转向 */
volatile uint8_t nav_phase; /* 0空闲1第一轴2第二轴3复核XY/yaw4到位5先转向 */
volatile uint8_t nav_axis; /* 0第一轴，1第二轴 */
volatile uint8_t nav_fault; /* 1目标未启用，4参数错误 */
static uint8_t active_point;
#define NAV_AXIS_SEGMENTS 2U
static Action_Pose segments[NAV_AXIS_SEGMENTS];
static uint8_t segment_index;
static uint32_t verify_start_rx;
static uint8_t turn_ready; /* 当前目标航向已经完成起步前转向 */
static uint8_t axis_order; /* 进段时锁存先X还是先Y */
static Action_Pose final_target;
volatile uint8_t nav_stage; /* 1正在走原料过渡点3/7，其余0 */
volatile uint8_t nav_conflict, nav_conflict_hit; /* 保留旧调试编号，恒为0 */
volatile float nav_command_x, nav_command_y, nav_command_yaw; /* 当前真正执行的小段目标 */

static uint8_t Rect_Valid(const volatile AgvField_Rect *b)
{
    return b->ready == 1U && isfinite(b->x_min) && isfinite(b->x_max) &&
           isfinite(b->y_min) && isfinite(b->y_max) && b->x_min < b->x_max && b->y_min < b->y_max;
}

uint8_t AgvField_Ready(void)
{
    if (!field_axes_confirmed || !Rect_Valid(&field_outer) || !isfinite(field_lookahead_s) ||
        field_lookahead_s < 0.05f || field_lookahead_s > 2 || !isfinite(field_edge_tolerance_mm) ||
        field_edge_tolerance_mm < 0 || field_edge_tolerance_mm > 10) return 0;
    for (uint8_t i = 0; i < 4; i++) if (!Rect_Valid(&field_blocks[i])) return 0;
    return 1;
}

/* 旧接口仅检查输入数值。跑点和相对移动在各自入口检查定位是否在线。 */
uint8_t AgvField_PathSafe(float x0, float y0, float x1, float y1, float yaw0, float yaw1)
{
    if (isfinite(x0) && isfinite(y0) && isfinite(x1) && isfinite(y1) &&
        isfinite(yaw0) && isfinite(yaw1)) return 1U;
    field_fault = 2U;
    field_hit = 6U;
    return 0U;
}

uint8_t AgvField_FilterBodyMotion(float *vx, float *vy, float *omega)
{
    field_limit = 0U;
    if (isfinite(*vx) && isfinite(*vy) && isfinite(*omega)) return 1U;
    field_fault = 2U;
    field_hit = 6U;
    field_limit = 2U;
    return 0U;
}

uint8_t AgvField_AllowBodyMotion(float vx, float vy, float omega)
{
    return AgvField_FilterBodyMotion(&vx, &vy, &omega);
}

void AgvNav_Reset(void)
{
    active_point = 0; nav_phase = 0; nav_axis = 0; nav_fault = 0;
    nav_stage = nav_conflict = nav_conflict_hit = 0;
    segment_index = 0U;
    verify_start_rx = 0U;
    turn_ready = nav_turning = 0U;
    Action_Localization_ResetArrival();
}

static uint8_t Raw_Transition(uint8_t point)
{
    return point == AGV_NAV_RAW_TRANSITION_1 || point == AGV_NAV_RAW_TRANSITION_2;
}

/* 过渡和下一粗加工点共用一个航向；现场改粗加工角时立即生效。 */
Action_Pose AgvNav_Get_Target(uint8_t point)
{
    if (point == 0U || point > AGV_NAV_POINT_COUNT) return (Action_Pose){0};
    Action_Pose target = *nav_points[point - 1U].target;
    if (Raw_Transition(point)) target.yaw = nav_points[point].target->yaw;
    return target;
}

/* 运行一个主表目标。目标被拆成两条轴向直线，每条直线单独转向后前进/后退。 */
uint8_t AgvNav_Run(uint8_t index,float speed,float turn_speed)
{
    const AgvNav_Point *point;
    const Action_Pose *target;
    const uint8_t to_process = index == 4U || index == 8U;
    const uint8_t straight = index == 5 || index == 6 || index == 9 || index == 10 || index == 11;
    if (index < 1 || index > AGV_NAV_POINT_COUNT || !isfinite(speed) || speed <= 0 ||
        !isfinite(turn_speed) || turn_speed < 0 || !isfinite(nav_turn_dead) || nav_turn_dead <= 0)
    { nav_fault = 4; return 0; }
    point = &nav_points[index-1U];
    if (!(point->setting->ready & NAV_TARGET_READY)) { nav_fault = 1; return 0; }
    if (active_point != index)
    {
        Action_Pose start = action_localization_pose;
        Action_Pose goal = AgvNav_Get_Target(index);
        uint8_t order = point->setting->order;
        AgvNav_Reset();
        if (order > NAV_YX || !AgvField_PathSafe(start.x, start.y, goal.x, goal.y, start.yaw, goal.yaw))
        {
            nav_fault = 4U;
            return 0;
        }
        final_target = goal;
        axis_order = order;
        segments[0] = (Action_Pose){order == NAV_XY ? goal.x : start.x,
                                    order == NAV_XY ? start.y : goal.y, 0};
        segments[1] = (Action_Pose){goal.x, goal.y, 0};
        /* 原料原地转到粗加工表角（默认180°），两轴都保持，转弯处不再掉头。
         * 其他点按实际轴分配行驶方向，最后按本站表角复核。 */
        nav_stage = Raw_Transition(index);
        if (to_process || nav_stage)
            segments[0].yaw = segments[1].yaw = goal.yaw;
        else
            segments[order == NAV_XY ? 1 : 0].yaw = index <= 2U ? -90.0f : 90.0f;
        active_point = index;
    }
    if (nav_phase == 4U) return 1;
    Action_Pose here = action_localization_pose;
    /* 先Y后X时，第一段只看Y是否到折点，剩余X由下一段消化。先X后Y同理。
     * 第二段到达后，切到站姿复核，不能根据几毫米残差重新算车头。 */
    while (segment_index < NAV_AXIS_SEGMENTS)
    {
        target = &segments[segment_index];
        float dx = fabsf(target->x - here.x), dy = fabsf(target->y - here.y);
        float remaining = straight ? (segment_index == axis_order ? dx : dy) : fmaxf(dx, dy);
        if (remaining > (segment_index == 0 ? NAV_CORNER_MM : NAV_FINISH_MM))
            break;
        segment_index++;
        /* 区2点11的末段X仅约28mm。沿Y到位后直接以站姿复核XY，
         * 避免90°→0°→90°折返。若实车偏差大，仍走独立X段。 */
        if (nav_start_area == 2U && index == 11U && axis_order == NAV_YX &&
            segment_index == 1U && fabsf(final_target.x - here.x) <= nav_small_lateral_mm &&
            fabsf(remainderf(final_target.yaw - target->yaw, 360.0f)) <= nav_turn_dead)
            segment_index = NAV_AXIS_SEGMENTS;
        turn_ready = nav_turning = 0U;
        Action_Localization_ResetArrival();
        if (segment_index == NAV_AXIS_SEGMENTS)
            verify_start_rx = Loc_Get().t_us;
    }
    uint8_t verify = segment_index == NAV_AXIS_SEGMENTS;
    nav_axis = verify ? 1U : segment_index;
    nav_phase = verify ? 3U : segment_index + 1U;
    target = verify ? &final_target : &segments[segment_index];
    nav_command_x = target->x;
    nav_command_y = target->y;
    nav_command_yaw = target->yaw;

    /* 每段只在起步时原地转一次。进段后保持该段航向，边走边修。 */
    if (!turn_ready && (straight || to_process || nav_turn_first || nav_stage))
    {
        float error = remainderf(target->yaw - here.yaw, 360.0f);
        if (nav_turning || fabsf(error) > nav_turn_dead)
        {
            nav_phase = 5U;
            nav_turning = 1U;
            if (!Action_Localization_NavMoveTo(here.x, here.y, target->yaw, speed, turn_speed, 0U))
                return 0;
            nav_turning = 0U;
            turn_ready = 1U;
            Action_Localization_ResetArrival();
            return 0;
        }
    }
    turn_ready = 1U;
    float x = target->x, y = target->y;
    uint8_t longitudinal = straight && !verify;
    if (longitudinal)
    {
        /* 当前轴决定行驶速度，另一个轴的偏差不能让车停下来转圈。 */
        if (segment_index == axis_order) y = here.y;
        else x = here.x;
    }
    /* 转到站姿后允许低速XY补偏，消除转向产生的偏移，再确认新定位帧。 */
    if (verify)
        speed = fminf(speed, NAV_TRIM_SPEED);
    if (!Action_Localization_NavMoveTo(x, y, target->yaw, speed, turn_speed, longitudinal))
        return 0;
    if (!verify || Loc_Get().t_us == verify_start_rx) return 0;
    Action_Localization_ResetArrival();
    nav_phase = 4U;
    return 1;
}

/* 编辑只在停车时应用；读取与清故障不启动运动。 */
void AgvNav_Edit(uint8_t busy)
{
    uint8_t op = nav_edit_cmd;
    /* 老面板或旧路线即便写入开关，也不恢复地图拦截。 */
    field_guard_enabled = 0U;
    field_warn_only = 1U;
    if (field_clear_fault) { field_clear_fault = 0; field_fault = 0; field_hit = 0; field_limit = 0; }
    if (op)
    {
        nav_edit_cmd = 0; nav_edit_result = 3;
        if (nav_edit_point >= 1 && nav_edit_point <= AGV_NAV_POINT_COUNT && nav_edit_kind == 0)
        {
            const AgvNav_Point *p = &nav_points[nav_edit_point - 1U];
            if (op == 1)
            {
                Action_Pose target = AgvNav_Get_Target(nav_edit_point);
                nav_edit_x = target.x; nav_edit_y = target.y; nav_edit_yaw = target.yaw;
                nav_edit_order = p->setting->order; nav_edit_ready = p->setting->ready; nav_edit_result = 1;
            }
            else if (busy) nav_edit_result = 2;
            else if (op == 4 || op == 5)
            {
                p->setting->ready = op == 4 ? 0U : nav_edit_ready & 1U;
                nav_edit_ready = p->setting->ready; nav_edit_result = 1;
            }
            else if (op == 2 || op == 3)
            {
                if (op == 3)
                {
                    if (!Action_Localization_Ready())
                    { nav_edit_result = 4; nav_edit_seq++; return; }
                    nav_edit_x = action_localization_pose.x; nav_edit_y = action_localization_pose.y;
                }
                if (Raw_Transition(nav_edit_point)) nav_edit_yaw = AgvNav_Get_Target(nav_edit_point).yaw;
                if (isfinite(nav_edit_x) && isfinite(nav_edit_y) && isfinite(nav_edit_yaw) && nav_edit_order <= 1)
                {
                    p->target->x = nav_edit_x; p->target->y = nav_edit_y; p->target->yaw = nav_edit_yaw;
                    p->setting->order = nav_edit_order; p->setting->ready = 1;
                    nav_edit_ready = 1; nav_edit_result = 1;
                }
            }
        }
        nav_edit_seq++;
    }
    op = field_edit_cmd;
    if (op)
    {
        field_edit_cmd = 0; field_edit_result = 3;
        if (field_edit_index >= 1 && field_edit_index <= 5)
        {
            volatile AgvField_Rect *b = field_edit_index == 1 ? &field_outer : &field_blocks[field_edit_index-2U];
            if (op == 1)
            {
                field_edit_x_min = b->x_min; field_edit_x_max = b->x_max;
                field_edit_y_min = b->y_min; field_edit_y_max = b->y_max;
                field_edit_ready = b->ready; field_edit_result = 1;
            }
            else if (busy) field_edit_result = 2;
            else if (op == 3) { b->ready = 0; field_edit_ready = 0; field_edit_result = 1; }
            else if (op == 2 && isfinite(field_edit_x_min) && isfinite(field_edit_x_max) &&
                isfinite(field_edit_y_min) && isfinite(field_edit_y_max) && field_edit_x_min < field_edit_x_max &&
                field_edit_y_min < field_edit_y_max && field_edit_ready <= 1)
            {
                b->x_min = field_edit_x_min; b->x_max = field_edit_x_max;
                b->y_min = field_edit_y_min; b->y_max = field_edit_y_max; b->ready = field_edit_ready;
                field_edit_result = 1; field_fault = 0; field_hit = 0;
            }
        }
        field_edit_seq++;
    }
}

static uint8_t axes_profile_changed;
void AgvNav_AxesRebase(void) { axes_profile_changed=1U; }

//@brief 轴向改变时旧地图/跑点全部失效；切换整套区域时重新记录该区轴向。
uint8_t AgvNav_CheckAxes(void)
{
    static uint8_t initialized, previous_x, previous_y;
    uint8_t i;
    if (!initialized || axes_profile_changed)
    {
        axes_profile_changed=0U;
        previous_x = field_reverse_x;
        previous_y = field_reverse_y;
        initialized = 1;
        return 0;
    }
    if (previous_x == field_reverse_x && previous_y == field_reverse_y)
    {
        return 0;
    }
    previous_x = field_reverse_x;
    previous_y = field_reverse_y;
    field_axes_confirmed = 0;
    field_outer.ready = 0;
    for (i = 0; i < 4; i++)
    {
        field_blocks[i].ready = 0;
    }
    for (i = 0; i < AGV_NAV_POINT_COUNT; i++)
    {
        nav_points[i].setting->ready = 0;
    }
    field_fault = 6;
    field_hit = 6;
    AgvNav_Reset();
    return 1;
}
