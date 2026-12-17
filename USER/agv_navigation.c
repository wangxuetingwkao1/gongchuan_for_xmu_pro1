#include "agv_navigation.h"
#include "loc_source.h"
#include "rcs.h"
#include "GPS_Action.h"
#include <math.h>

extern volatile uint8_t nav_start_area;

/* ==================== 启停区1跑点 ==================== */
/* 点号即行驶顺序。X/Y为实测场地坐标，单位mm；yaw单位度。 */
/* 点3/7默认取原料与粗加工X中值、原料Y，航向用同轮粗加工点。 */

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

/* 点10：返程过渡。 */
volatile Action_Pose to_start = {-200.0f, 1923.0f, 0.0f};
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

/* ==================== 中心安全线：运行时不再扣车长/车宽 ==================== */
/* 规则图初版：场地2400方形、起始中心离两侧地面边约150mm。
 * 外框已经是车体中心可用范围；四禁区也已经换算成中心禁止进入的范围。
 * 此处仅在生成初版时按规则最大300方车各扩150mm，运行时绝不再扩第二遍。
 * 现场采集：车摆到仍安全的位置，直接填当前定位中心XY；替换这些估算线。
 */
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
volatile uint8_t field_warn_only = 1U; /* 1只记录几何冲突，继续行驶；0冲突时拦截减速 */
volatile uint8_t field_guard_enabled = 0U; /* 区1关闭估算地图几何检查。 */
volatile uint8_t field_center_mode = 1U; /* 只读：此版地图使用中心安全线 */
volatile uint8_t nav_simple_version = 2U; /* 只读：主表点号1～11 */
volatile float field_lookahead_s = 0.3f; /* 边缘减速前瞻，秒 */
volatile float field_edge_tolerance_mm = 5.0f; /* 外框定位噪声容差，不作用于禁区 */
volatile uint8_t field_fault; /* 当前/最近原因：1地图2参数3外框4禁区5定位 */
volatile uint8_t field_hit; /* 1外框，2~5禁区1~4，6数据/地图 */
volatile uint8_t field_limit; /* 0未限速，1边缘减速/恢复方向，2本次方向被拦截 */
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
/* 跑点转向模式：1先转后走（默认），0边走边转；运行中建议不切换。
 * 转速由mis_nav_turn_speed控制；转完后平移仍持续纠航向，不因小角差反复原地转。 */
volatile uint8_t nav_turn_first = 1U;
volatile float nav_small_lateral_mm = 200.0f; /* 两轮粗加工入口横差约159/180mm，直接横移。 */
volatile uint8_t nav_turning; /* 只读：1正在起步前原地转向 */
volatile uint8_t nav_phase; /* 0空闲1第一轴2第二轴3复核XY/yaw4到位5先转向 */
volatile uint8_t nav_axis; /* 0第一轴，1第二轴 */
volatile uint8_t nav_fault; /* 1目标未启用2地图未就绪3路线穿界4参数错误 */
static uint8_t active_point;
#define NAV_AXIS_SEGMENTS 2U
static Action_Pose segments[NAV_AXIS_SEGMENTS];
static uint8_t segment_index;
static uint32_t verify_start_rx;
static uint8_t turn_ready; /* 当前目标航向已经完成起步前转向 */
static uint8_t axis_order; /* 进段时锁存先X还是先Y */
static Action_Pose final_target;
volatile uint8_t nav_stage; /* 1正在走原料过渡点3/7，其余0 */
volatile uint8_t nav_conflict, nav_conflict_hit; /* 本次规划的首个几何冲突，提醒而非新增启动条件 */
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

static uint8_t Inside(float x, float y, const volatile AgvField_Rect *b)
{
    return x > b->x_min + 0.01f && x < b->x_max - 0.01f &&
           y > b->y_min + 0.01f && y < b->y_max - 0.01f;
}

/* 线段穿过禁区内部时，返回首次进入比例；不能只检查终点。 */
static uint8_t Segment_Entry(float x, float y, float dx, float dy,
                             const volatile AgvField_Rect *b, float *entry)
{
    float low = 0, high = 1;
    float p[2] = {x, y}, d[2] = {dx, dy};
    float min[2] = {b->x_min + 0.01f, b->y_min + 0.01f};
    float max[2] = {b->x_max - 0.01f, b->y_max - 0.01f};
    for (uint8_t a = 0; a < 2; a++)
    {
        if (fabsf(d[a]) < 0.00001f)
        {
            if (p[a] < min[a] || p[a] > max[a]) return 0;
        }
        else
        {
            float first = (min[a] - p[a]) / d[a], last = (max[a] - p[a]) / d[a];
            if (first > last) { float temp = first; first = last; last = temp; }
            low = fmaxf(low, first); high = fminf(high, last);
            if (low > high) return 0;
        }
    }
    *entry = low;
    return 1;
}

/* 已因误差进入禁区时，只允许朝最近边退出；不允许穿过整个禁区。 */
static uint8_t Escape_Direction(float x, float y, float dx, float dy, const volatile AgvField_Rect *b)
{
    float dist[4] = {x - b->x_min, b->x_max - x, y - b->y_min, b->y_max - y};
    uint8_t side = 0;
    for (uint8_t i = 1; i < 4; i++) if (dist[i] < dist[side]) side = i;
    return (side == 0 && dx < 0) || (side == 1 && dx > 0) ||
           (side == 2 && dy < 0) || (side == 3 && dy > 0);
}

uint8_t AgvField_PathSafe(float x0, float y0, float x1, float y1, float yaw0, float yaw1)
{
    float entry, tol = field_edge_tolerance_mm;
    if (!isfinite(x0) || !isfinite(y0) || !isfinite(x1) || !isfinite(y1) || !isfinite(yaw0) || !isfinite(yaw1))
    { field_fault = 2; field_hit = 6; return 0; }
    if (!field_guard_enabled) return 1;
    if (!AgvField_Ready()) { field_fault = 1; field_hit = 6; return field_warn_only; }
    if (x1 < field_outer.x_min - tol || x1 > field_outer.x_max + tol ||
        y1 < field_outer.y_min - tol || y1 > field_outer.y_max + tol)
    { field_fault = 3; field_hit = 1; return field_warn_only; }
    float first_entry = 2;
    uint8_t first_hit = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        const volatile AgvField_Rect *b = &field_blocks[i];
        if (Inside(x0, y0, b))
        {
            if (!Inside(x1, y1, b) && Escape_Direction(x0, y0, x1-x0, y1-y0, b)) continue;
            entry = 0;
        }
        else if (!Segment_Entry(x0, y0, x1-x0, y1-y0, b, &entry)) continue;
        if (entry < first_entry) { first_entry = entry; first_hit = i + 2U; }
    }
    if (first_hit) { field_fault = 4; field_hit = first_hit; return field_warn_only; }
    field_fault = 0; field_hit = 0;
    return 1;
}

/* 保护输出：越靠边越减速；拦截向禁区/场外走的方向，不把整套任务锁死。 */
uint8_t AgvField_FilterBodyMotion(float *vx, float *vy, float *omega)
{
    float original_x = *vx, original_y = *vy;
    float x = action_localization_pose.x, y = action_localization_pose.y;
    float r, c, s, fx, fy, before_x, before_y, t, entry, scale = 1;
    field_limit = 0;
    if (!isfinite(*vx) || !isfinite(*vy) || !isfinite(*omega))
    { field_fault = 2; field_hit = 6; return 0; }
    if (*vx == 0 && *vy == 0 && *omega == 0) return 1;
    if (!field_guard_enabled) return 1;
    if (field_local_debug && !AgvField_Ready()) { field_fault = 0; field_hit = 0; return 1; }
    if (!AgvField_Ready()) { field_fault = 1; field_hit = 6; field_limit = field_warn_only ? 3U : 2U; return field_warn_only; }
    if (!Action_Localization_Ready())
    { field_fault = 5; field_hit = 6; field_limit = 2; return 0; }
    if (!isfinite(x) || !isfinite(y) || !isfinite(action_localization_pose.yaw))
    { field_fault = 2; field_hit = 6; field_limit = 2; return 0; }
    field_fault = 0; field_hit = 0;
    r = action_localization_pose.yaw * 0.01745329252f; c = cosf(r); s = sinf(r) * ACTION_COORD_ROT_DIR;
    fx = (c * *vx - s * *vy) * ACTION_FIELD_XY_DIR * (field_reverse_x ? -1.0f : 1.0f);
    fy = (s * *vx + c * *vy) * ACTION_FIELD_XY_DIR * (field_reverse_y ? -1.0f : 1.0f);
    t = field_lookahead_s;
    if (field_warn_only)
    {
        /* 调试只提示：检查当前中心及前瞻路径，绝不修改本次速度/转速。 */
        uint8_t current_fault = 0, current_hit = 0;
        if (x < field_outer.x_min-field_edge_tolerance_mm || x > field_outer.x_max+field_edge_tolerance_mm ||
            y < field_outer.y_min-field_edge_tolerance_mm || y > field_outer.y_max+field_edge_tolerance_mm)
        { current_fault = 3; current_hit = 1; }
        for (uint8_t i=0;i<4;i++)
            if (Inside(x,y,&field_blocks[i])) { current_fault = 4; current_hit = i+2U; break; }
        AgvField_PathSafe(x,y,x+fx*t,y+fy*t,action_localization_pose.yaw,action_localization_pose.yaw);
        if (current_fault) { field_fault = current_fault; field_hit = current_hit; }
        field_limit = field_fault ? 3U : 0U;
        return 1;
    }
    before_x = fx; before_y = fy;
    if (x < field_outer.x_min-field_edge_tolerance_mm || x > field_outer.x_max+field_edge_tolerance_mm ||
        y < field_outer.y_min-field_edge_tolerance_mm || y > field_outer.y_max+field_edge_tolerance_mm)
    { field_fault = 3; field_hit = 1; }
    if (fx > 0) fx = fminf(fx, fmaxf(0,(field_outer.x_max+field_edge_tolerance_mm-x)/t));
    if (fx < 0) fx = fmaxf(fx, fminf(0,(field_outer.x_min-field_edge_tolerance_mm-x)/t));
    if (fy > 0) fy = fminf(fy, fmaxf(0,(field_outer.y_max+field_edge_tolerance_mm-y)/t));
    if (fy < 0) fy = fmaxf(fy, fminf(0,(field_outer.y_min-field_edge_tolerance_mm-y)/t));
    if (fabsf(fx-before_x) > 0.01f || fabsf(fy-before_y) > 0.01f) field_hit = 1;
    for (uint8_t i = 0; i < 4; i++)
    {
        const volatile AgvField_Rect *b = &field_blocks[i];
        if (Inside(x,y,b))
        {
            field_fault = 4; field_hit = i+2U;
            if (!Escape_Direction(x,y,fx,fy,b)) { fx = 0; fy = 0; }
            continue;
        }
        if (Segment_Entry(x,y,fx*t,fy*t,b,&entry))
        {
            float candidate = fmaxf(0,entry-0.001f);
            if (candidate < scale) { scale = candidate; field_hit = i+2U; }
        }
    }
    fx *= scale; fy *= scale;
    fx *= ACTION_FIELD_XY_DIR * (field_reverse_x ? -1.0f : 1.0f);
    fy *= ACTION_FIELD_XY_DIR * (field_reverse_y ? -1.0f : 1.0f);
    *vx = c * fx + s * fy; *vy = -s * fx + c * fy;
    if (fabsf(*vx-original_x) > 0.01f || fabsf(*vy-original_y) > 0.01f)
        field_limit = fabsf(*vx)+fabsf(*vy) < 0.01f ? 2U : 1U;
    return 1;
}

uint8_t AgvField_AllowBodyMotion(float vx, float vy, float omega)
{
    return AgvField_FilterBodyMotion(&vx,&vy,&omega) && (field_limit == 0 || field_limit == 3);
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

/* 固定段航向表：[启停区1/2][点号][X/Y轴段]。
 * 运行时不再根据当前位姿自动挑转向方向；改点位后如航向也要变，必须同步改表。
 * 区1点2固定为先Y(-90°)再X(0°)，到站不再多转180°。
 * 点4/8原料到粗加工直连：第一段保持原料区0°，两轴拐角再转180°；区2旧点7的90/180不用于直连。
 * 点3/7过渡点退出运行路径，点表和对应旧航向保留兼容。 */
static const float nav_segment_yaw[2][AGV_NAV_POINT_COUNT][NAV_AXIS_SEGMENTS] =
{
    {
        {0.0f, -90.0f}, {-90.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 180.0f},
        {90.0f, 0.0f}, {0.0f, 90.0f}, {0.0f, 0.0f}, {0.0f, 180.0f},
        {90.0f, 0.0f}, {0.0f, 90.0f}, {90.0f, 0.0f}
    },
    {
        {0.0f, -90.0f}, {-90.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 180.0f},
        {90.0f, 0.0f}, {0.0f, 90.0f}, {90.0f, 180.0f}, {0.0f, 180.0f},
        {90.0f, 0.0f}, {0.0f, 90.0f}, {90.0f, 0.0f}
    }
};

/* 运行一个主表目标。目标被拆成两条轴向直线，每条直线单独转向后前进/后退。 */
uint8_t AgvNav_Run(uint8_t index,float speed,float turn_speed)
{
    const AgvNav_Point *point;
    const Action_Pose *target;
    const uint8_t straight = index == 5 || index == 6 || index == 9 || index == 10 || index == 11;
    if (index < 1 || index > AGV_NAV_POINT_COUNT || !isfinite(speed) || speed <= 0 ||
        !isfinite(turn_speed) || turn_speed < 0) { nav_fault = 4; return 0; }
    point = &nav_points[index-1U];
    if (!(point->setting->ready & NAV_TARGET_READY)) { nav_fault = 1; return 0; }
    if (field_guard_enabled && !field_warn_only && !AgvField_Ready()) { nav_fault = 2; return 0; }
    if (active_point != index)
    {
        Action_Pose start = action_localization_pose;
        Action_Pose goal = AgvNav_Get_Target(index);
        uint8_t order = point->setting->order;
        AgvNav_Reset();
        if (!isfinite(goal.x) || !isfinite(goal.y) || !isfinite(goal.yaw) || order > NAV_YX)
        {
            nav_fault = 4U;
            return 0;
        }
        final_target = goal;
        axis_order = order;
        segments[0] = (Action_Pose){order == NAV_XY ? goal.x : start.x,
                                    order == NAV_XY ? start.y : goal.y, 0};
        segments[1] = (Action_Pose){goal.x, goal.y, 0};
        uint8_t zone = nav_start_area == 2U ? 1U : 0U;
        segments[0].yaw = nav_segment_yaw[zone][index - 1U][0];
        segments[1].yaw = nav_segment_yaw[zone][index - 1U][1];
        nav_stage = Raw_Transition(index);
        for (uint8_t i = 0; i < NAV_AXIS_SEGMENTS; i++)
        {
            uint8_t allowed = AgvField_PathSafe(start.x,start.y,segments[i].x,segments[i].y,start.yaw,segments[i].yaw);
            if (field_fault && !nav_conflict) { nav_conflict = field_fault; nav_conflict_hit = field_hit; }
            if (!allowed) { nav_fault = 3; return 0; }
            start = segments[i];
        }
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
    if (!turn_ready && (straight || nav_turn_first || nav_stage))
    {
        float error = remainderf(target->yaw - here.yaw, 360.0f);
        if (nav_turning || fabsf(error) > NAV_TURN_DEG)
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
