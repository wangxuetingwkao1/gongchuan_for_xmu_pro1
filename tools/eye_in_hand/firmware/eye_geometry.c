#include "eye_geometry.h"
#include <math.h>

static const float deg_to_rad = 0.01745329252f;

static EyePoint Rotate(float x, float y, float angle)
{
    float c = cosf(angle);
    float s = sinf(angle);
    EyePoint result = {c * x - s * y, s * x + c * y};
    return result;
}

EyePoint Eye_ToolXY(const EyePose *pose, const EyeMount *mount)
{
    float base = pose->base_yaw_deg * deg_to_rad;
    float wrist = (pose->base_yaw_deg + pose->wrist_yaw_deg) * deg_to_rad;
    EyePoint pivot = Rotate(mount->pivot_x, mount->pivot_y, base);
    EyePoint arm = Rotate(pose->tcp_radius, 0.0f, wrist);
    EyePoint tcp = {pose->base_x + pivot.x + arm.x, pose->base_y + pivot.y + arm.y};
    return tcp;
}

int Eye_ProjectToPlane(const EyePose *capture, const EyeMount *mount,
                       float u, float v, float plane_z, EyePoint *target)
{
    const float (*r)[3] = mount->camera_to_tool;
    float dx = r[0][0] * u + r[0][1] * v + r[0][2];
    float dy = r[1][0] * u + r[1][1] * v + r[1][2];
    float dz = r[2][0] * u + r[2][1] * v + r[2][2];
    float height = capture->tcp_z + mount->camera_in_tool[2] - plane_z;
    /* 本车镜头向下，接近水平的射线对高度误差极敏感。 */
    if (!(height > 0.0f && dz < -0.01f)) return 0;

    float distance = -height / dz;
    float x = mount->camera_in_tool[0] + distance * dx;
    float y = mount->camera_in_tool[1] + distance * dy;
    float wrist = (capture->base_yaw_deg + capture->wrist_yaw_deg) * deg_to_rad;
    EyePoint offset = Rotate(x, y, wrist);
    EyePoint tcp = Eye_ToolXY(capture, mount);
    EyePoint hit = {tcp.x + offset.x, tcp.y + offset.y};
    if (!isfinite(hit.x) || !isfinite(hit.y)) return 0;

    *target = hit;
    return 1;
}
