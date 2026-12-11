#ifndef AGV_NAVIGATION_H
#define AGV_NAVIGATION_H
#include <stdint.h>
#include "action_localization.h"

#define AGV_NAV_POINT_COUNT 11U
#define AGV_NAV_RAW_TRANSITION_1 3U
#define AGV_NAV_RAW_TRANSITION_2 7U
#define AGV_NAV_RETURN_TRANSITION 10U
#define NAV_XY 0U
#define NAV_YX 1U
#define NAV_TARGET_READY 1U

typedef struct
{
    float x;
    float y;
} AgvNav_XY;
typedef struct
{
    uint8_t order; /* 0先X后Y，1先Y后X */
    uint8_t ready; /* 1启用，0停用 */
} AgvNav_Setting;
typedef struct
{
    volatile Action_Pose *target;
    volatile AgvNav_Setting *setting;
} AgvNav_Point;
typedef struct
{
    float x_min;
    float x_max;
    float y_min;
    float y_max;
    uint8_t ready; /* 1启用（可能是规则估算初值），0停用；现场以实测中心线替换 */
} AgvField_Rect;

extern const AgvNav_Point nav_points[AGV_NAV_POINT_COUNT];
Action_Pose AgvNav_Get_Target(uint8_t point);
extern volatile uint8_t field_warn_only,nav_stage,nav_conflict,nav_conflict_hit;
extern volatile float nav_command_x,nav_command_y,nav_command_yaw;
extern volatile uint8_t nav_turn_first, nav_turning; /* 1先转后走；只读转向状态 */
extern volatile Action_Pose qr_point;
extern volatile AgvNav_Setting qr_point_route;
extern volatile Action_Pose material_1;
extern volatile AgvNav_Setting material_1_route;
extern volatile Action_Pose raw_exit_1;
extern volatile AgvNav_Setting raw_exit_1_route;
extern volatile Action_Pose process_1;
extern volatile AgvNav_Setting process_1_route;
extern volatile Action_Pose storage_1;
extern volatile AgvNav_Setting storage_1_route;
extern volatile Action_Pose material_2;
extern volatile AgvNav_Setting material_2_route;
extern volatile Action_Pose raw_exit_2;
extern volatile AgvNav_Setting raw_exit_2_route;
extern volatile Action_Pose process_2;
extern volatile AgvNav_Setting process_2_route;
extern volatile Action_Pose storage_2;
extern volatile AgvNav_Setting storage_2_route;
extern volatile Action_Pose to_start;
extern volatile AgvNav_Setting to_start_route;
extern volatile Action_Pose start_point;
extern volatile AgvNav_Setting start_point_route;
extern volatile AgvField_Rect field_outer;
extern volatile AgvField_Rect field_blocks[4];
extern volatile float field_body_length_mm;
extern volatile float field_body_width_mm;
extern volatile float field_margin_mm;
extern volatile float field_edge_margin_mm;
extern volatile float field_lookahead_s;
extern volatile uint8_t field_axes_confirmed;
extern volatile uint8_t field_guard_enabled;
extern volatile uint8_t field_fault;
extern volatile uint8_t field_hit;
extern volatile uint8_t field_clear_fault;
extern volatile uint8_t nav_phase;
extern volatile uint8_t nav_axis;
extern volatile uint8_t nav_fault;
extern volatile uint8_t nav_edit_point;
extern volatile uint8_t nav_edit_kind;
extern volatile uint8_t nav_edit_cmd;
extern volatile uint8_t nav_edit_order;
extern volatile uint8_t nav_edit_ready;
extern volatile uint8_t nav_edit_result;
extern volatile uint32_t nav_edit_seq;
extern volatile float nav_edit_x;
extern volatile float nav_edit_y;
extern volatile float nav_edit_yaw;
extern volatile uint8_t field_edit_index;
extern volatile uint8_t field_edit_cmd;
extern volatile uint8_t field_edit_ready;
extern volatile uint8_t field_edit_result;
extern volatile uint32_t field_edit_seq;
extern volatile float field_edit_x_min;
extern volatile float field_edit_x_max;
extern volatile float field_edit_y_min;
extern volatile float field_edit_y_max;
void AgvNav_Edit(uint8_t busy);
void AgvNav_Reset(void);
uint8_t AgvNav_Run(uint8_t index, float speed, float turn_speed);
uint8_t AgvField_Ready(void);
uint8_t AgvField_PathSafe(float x0, float y0, float x1, float y1, float yaw0, float yaw1);
uint8_t AgvField_AllowBodyMotion(float vx, float vy, float omega);
uint8_t AgvField_FilterBodyMotion(float *vx, float *vy, float *omega);
extern volatile uint8_t field_limit, field_center_mode, nav_simple_version;
extern volatile float field_edge_tolerance_mm; /* 仅外边界判定容差，mm */
extern volatile uint8_t field_local_debug; /* 原地视觉调试可不采地图，跑点入口始终检查地图 */
extern volatile uint8_t field_reverse_x;
extern volatile uint8_t field_reverse_y;
uint8_t AgvNav_CheckAxes(void);
void AgvNav_AxesRebase(void); /* 整套区域切换后重建轴向检查基准，不清采点 */
#endif
