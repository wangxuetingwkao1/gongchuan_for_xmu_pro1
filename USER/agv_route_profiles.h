#ifndef AGV_ROUTE_PROFILES_H
#define AGV_ROUTE_PROFILES_H
#include "agv_navigation.h"

typedef struct
{
    Action_Pose target;
    AgvNav_Setting route;
} AgvRoutePoint;

typedef struct
{
    AgvRoutePoint points[AGV_NAV_POINT_COUNT];
    AgvField_Rect rectangles[5];
    float settings[8]; /* 长、宽、旧余量、旧边余量、前瞻、X反向、Y反向、外框容差 */
    uint8_t flags[3]; /* 轴向已确认、边界保护、只提示 */
} AgvRouteProfile;

extern volatile AgvRouteProfile nav_start_area2;
extern volatile uint8_t nav_start_area_boot, nav_start_area;
extern volatile uint8_t nav_area_request, nav_area_cmd, nav_area_result;
extern volatile uint32_t nav_area_seq;
void AgvRouteProfiles_Init(void);
void AgvRouteProfiles_Update(void);
#endif
