#include "agv_route_profiles.h"
#include "agv_actions.h"
#include "agv_mission.h"

/* 两套路线各用自己的现场定位原点，绝不按规则图镜像换算。
 * 区1源码仍在agv_navigation.c；区2在下方。写回源码并重烧才能跨断电保留。
 * 切换不向Action发指令、不清定位、不启动任务；现场先建立所选区的定位原点。 */
volatile uint8_t nav_start_area_boot = 1U; /* 上电选择1或2，面板写回源码时同步 */
volatile uint8_t nav_start_area = 1U; /* 只读：当前运行表属于哪个启停区 */
volatile uint8_t nav_area_request = 1U;
volatile uint8_t nav_area_cmd; /* 写1申请切换，处理后清0 */
volatile uint8_t nav_area_result; /* 1成功（含同区），2任务占用，3区域号错误 */
volatile uint32_t nav_area_seq;

/* 启停区2独立实测表：零值只是未采集占位，ready=0禁止当成有效跑点。 */
volatile AgvRouteProfile nav_start_area2 = {
    {
        {{999.1f,165.5f,-90.0f},{NAV_XY,1U}}, /* 1 qr_point */
        {{1969.706f,1038.219f,0.0f},{NAV_YX,1U}}, /* 2 material_1 */
        {{1105.639f,1238.191f,180.0f},{NAV_YX,1U}}, /* 3 raw_exit_1 */
        {{194.006f,1203.524f,180.0f},{NAV_XY,1U}}, /* 4 process_1 */
        {{1166.367f,1967.894f,90.0f},{NAV_YX,1U}}, /* 5 storage_1 */
        {{1974.193f,1008.412f,0.0f},{NAV_XY,1U}}, /* 6 material_2 */
        {{1112.706f,1239.933f,180.0f},{NAV_YX,1U}}, /* 7 raw_exit_2 */
        {{212.799f,1145.333f,180.0f},{NAV_XY,1U}}, /* 8 process_2 */
        {{1123.198f,1930.169f,90.0f},{NAV_YX,1U}}, /* 9 storage_2 */
        {{224.792f,1967.366f,90.0f},{NAV_XY,1U}}, /* 10 to_start */
        {{196.927f,-33.617f,90.0f},{NAV_YX,1U}} /* 11 start_point */
    },
    {
        {0.0f,0.0f,0.0f,0.0f,0U},
        {0.0f,0.0f,0.0f,0.0f,0U},
        {0.0f,0.0f,0.0f,0.0f,0U},
        {0.0f,0.0f,0.0f,0.0f,0U},
        {0.0f,0.0f,0.0f,0.0f,0U}
    },
    {300.0f,300.0f,0.0f,0.0f,0.3f,0.0f,0.0f,5.0f},
    {0U,1U,1U}
};

static AgvRouteProfile area1;
static uint8_t initialized;

static void Profile_Save(volatile AgvRouteProfile *p)
{
    uint8_t i;
    for (i=0; i<AGV_NAV_POINT_COUNT; i++)
    {
        p->points[i].target = AgvNav_Get_Target(i + 1U);
        p->points[i].route = *nav_points[i].setting;
    }
    p->rectangles[0] = field_outer;
    for (i=0; i<4; i++) p->rectangles[i+1U] = field_blocks[i];
    p->settings[0]=field_body_length_mm; p->settings[1]=field_body_width_mm;
    p->settings[2]=field_margin_mm; p->settings[3]=field_edge_margin_mm;
    p->settings[4]=field_lookahead_s; p->settings[5]=field_reverse_x;
    p->settings[6]=field_reverse_y; p->settings[7]=field_edge_tolerance_mm;
    p->flags[0]=field_axes_confirmed; p->flags[1]=field_guard_enabled; p->flags[2]=field_warn_only;
}

static void Profile_Load(const volatile AgvRouteProfile *p)
{
    uint8_t i;
    for (i=0; i<AGV_NAV_POINT_COUNT; i++)
    {
        *nav_points[i].target = p->points[i].target;
        *nav_points[i].setting = p->points[i].route;
    }
    field_outer=p->rectangles[0];
    for (i=0; i<4; i++) field_blocks[i]=p->rectangles[i+1U];
    field_body_length_mm=p->settings[0]; field_body_width_mm=p->settings[1];
    field_margin_mm=p->settings[2]; field_edge_margin_mm=p->settings[3];
    field_lookahead_s=p->settings[4]; field_reverse_x=(uint8_t)p->settings[5];
    field_reverse_y=(uint8_t)p->settings[6]; field_edge_tolerance_mm=p->settings[7];
    field_axes_confirmed=p->flags[0]; field_guard_enabled=p->flags[1]; field_warn_only=p->flags[2];
    nav_edit_cmd=field_edit_cmd=0U; /* 旧区域待处理的编辑不能写进新区 */
    field_fault=field_hit=field_limit=0U;
    AgvNav_Reset();
    AgvNav_AxesRebase();
}

void AgvRouteProfiles_Init(void)
{
    if (initialized) return;
    initialized=1U;
    Profile_Save(&area1);
    if (nav_start_area_boot==2U)
    {
        Profile_Load(&nav_start_area2);
        nav_start_area=nav_area_request=2U;
    }
}

void AgvRouteProfiles_Update(void)
{
    uint8_t requested;
    AgvRouteProfiles_Init();
    if (!nav_area_cmd) return;
    requested=nav_area_request;
    nav_area_cmd=0U;
    if (requested<1U || requested>2U) nav_area_result=3U;
    else if (mis_nav_running || act_kind!=AGV_ACT_NONE || base_rel_active ||
             ((!mis_stop) && (mis_phase==1U || mis_phase==2U)) ||
             ring_shift_state==1U || ring_shift_state==2U) nav_area_result=2U;
    else
    {
        if (requested!=nav_start_area)
        {
            Profile_Save(nav_start_area==1U ? &area1 : &nav_start_area2);
            Profile_Load(requested==1U ? &area1 : &nav_start_area2);
            nav_start_area=requested;
        }
        nav_area_result=1U;
    }
    nav_area_seq++;
}
