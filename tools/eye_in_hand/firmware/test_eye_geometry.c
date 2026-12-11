/* 主机回归，固定示例尺寸与实车标定无关。 */
#include "eye_geometry.h"
#include <assert.h>
#include <math.h>

static void CheckXY(EyePoint actual, float x, float y)
{
    assert(fabsf(actual.x - x) < 0.001f);
    assert(fabsf(actual.y - y) < 0.001f);
}

int main(void)
{
    EyePose camera_time = {100, 200, 0, 0, 80, 120};
    EyeMount mount = {10, 0, {12, -4, 30}, {{1,0,0}, {0,-1,0}, {0,0,-1}}};
    EyePoint hit;

    CheckXY(Eye_ToolXY(&camera_time, &mount), 190, 200);
    assert(Eye_ProjectToPlane(&camera_time, &mount, 0.2f, 0.1f, 50, &hit));
    CheckXY(hit, 222, 186);
    assert(Eye_ProjectToPlane(&camera_time, &mount, 0.2f, 0.1f, 0, &hit));
    CheckXY(hit, 232, 181);

    /* 底盘转90°而云台反转90°：支座随车转，爪仍向场地 x。 */
    camera_time.base_yaw_deg = 90;
    camera_time.wrist_yaw_deg = -90;
    assert(Eye_ProjectToPlane(&camera_time, &mount, 0, 0, 0, &hit));
    CheckXY(hit, 192, 206);

    /* 从采图到收到结果，臂已转动。目标保留在场地系，爪心取此刻反馈。 */
    EyePose now = camera_time;
    now.wrist_yaw_deg = 0;
    now.tcp_radius = 120;
    CheckXY(Eye_ToolXY(&now, &mount), 100, 330);
    CheckXY(hit, 192, 206);

    assert(!Eye_ProjectToPlane(&camera_time, &mount, 0, 0, 151, &hit));
    mount.camera_to_tool[2][2] = 0;
    assert(!Eye_ProjectToPlane(&camera_time, &mount, 0, 0, 0, &hit));
    CheckXY(hit, 192, 206);
    return 0;
}
