#include "coord_tf.h"
#include "action_localization.h"
#include "agv_navigation.h"
#include "arm_motor.h"
#include "math.h"
#include "mechanism_control.h"

/* 新视觉毫米坐标：原点为图像中心，x向右、y向下。
 * 模型三维值先按同一云台系记录；方向和外参仍需实车核对。
 * cam_grip_offset表示相机相对夹爪中心，不能直接冒充相机相对云台的平移。 */
float grip_org[3] = {44.8f, 187.3f, -17.3f};
float cam_grip_offset[3] = {2.6f, 139.4f, 1.9f};
float c2g_t[3] = {47.4f, 326.7f, -15.4f};
/* 沿用附件初始化矩阵。Cam_Set_Yaw(0)必须与此一致；实际安装轴向待实测。 */
float c2g_r[3][3] = {{0, -1, 0}, {-1, 0, 0}, {0, 0, -1}};
float cam_yaw;
float base_gim_yaw_deg = 180;
float base_gim_t[3] = {-75, 0, 0}; /* 旧安装初值，采集后填写新车实测值。 */
/* 实测标定值：mm/转子度；机构伸出、升降下降、云台逆时针为正。 */
float ext_k = 0.008241833f;
float lift_k = 0.008241833f;
float ext_dir = -1;  /* 伸出mm为正；实车电机正转回收，因此伸出目标使用负转子角。 */
float lift_dir = -1; /* 正=下降（实车实测） */
float gim_pos[3];
float gim_zero; /* 上电角0；不再保留旧PWM的-170偏置。 */
float gim_dir = 1;
float gim_backlash;

static Vec3 Rotate(Vec3 p, float degrees)
{
    float c = cosf(degrees * DEG2RAD), s = sinf(degrees * DEG2RAD);
    return (Vec3){c * p.x - s * p.y, s * p.x + c * p.y, p.z};
}
static Vec3 CameraVector(Vec3 p)
{
    /* 入口已是X右/Y下，不再换轴；Y对应云台系伸缩X轴，X对应云台系横向Y轴。 */
    return (Vec3){c2g_r[0][0] * p.x + c2g_r[0][1] * p.y + c2g_r[0][2] * p.z,
                  c2g_r[1][0] * p.x + c2g_r[1][1] * p.y + c2g_r[1][2] * p.z,
                  c2g_r[2][0] * p.x + c2g_r[2][1] * p.y + c2g_r[2][2] * p.z};
}
void Cam_Set_Yaw(float yaw)
{
    float c = cosf(yaw * DEG2RAD), s = sinf(yaw * DEG2RAD);
    cam_yaw = yaw;
    c2g_r[0][0] = s;
    c2g_r[0][1] = -c;
    c2g_r[0][2] = 0;
    c2g_r[1][0] = -c;
    c2g_r[1][1] = -s;
    c2g_r[1][2] = 0;
    c2g_r[2][0] = 0;
    c2g_r[2][1] = 0;
    c2g_r[2][2] = -1;
}
Vec3 Cam_To_Grip(Vec3 cam)
{
    Vec3 v = CameraVector(cam);
    /* 相机固定在夹爪上，二者相对变换不重复扣除升降/伸缩。 */
    return (Vec3){v.x + cam_grip_offset[0], v.y + cam_grip_offset[1], v.z + cam_grip_offset[2]};
}
Vec3 Cam_To_Gim(Vec3 cam)
{
    Vec3 v = Cam_To_Grip(cam);
    c2g_t[0] = grip_org[0] + cam_grip_offset[0];
    c2g_t[1] = grip_org[1] + cam_grip_offset[1];
    c2g_t[2] = grip_org[2] + cam_grip_offset[2];
    return (Vec3){v.x + grip_org[0] + arm_ext_now, v.y + grip_org[1],
                  v.z + grip_org[2] - arm_lift_now};
}
Vec3 Cam_Vec_To_Base(Vec3 cam)
{
    return Rotate(CameraVector(cam), base_gim_yaw_deg + gim_dir * (arm_yaw_now - arm_work_yaw));
}
Vec3 Cam_Grab_Error_To_Base(Vec3 cam, Vec3 target, float frame_angle, float home_angle)
{
    Vec3 a = Rotate(Cam_To_Gim(cam), base_gim_yaw_deg + gim_dir * (frame_angle - arm_work_yaw));
    Vec3 b = Rotate(Cam_To_Gim(target), base_gim_yaw_deg + gim_dir * (home_angle - arm_work_yaw));
    return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z};
}
Vec3 Cam_To_Base(Vec3 cam)
{
    Vec3 v = Rotate(Cam_To_Gim(cam), base_gim_yaw_deg + gim_dir * (arm_yaw_now - arm_work_yaw));
    return (Vec3){v.x + base_gim_t[0], v.y + base_gim_t[1], v.z + base_gim_t[2]};
}
Vec3 Cam_To_World(Vec3 cam)
{
    Vec3 v = Rotate(Cam_To_Base(cam), action_localization_pose.yaw);
    return (Vec3){
        action_localization_pose.x + v.x * ACTION_FIELD_XY_DIR * (field_reverse_x ? -1 : 1),
        action_localization_pose.y + v.y * ACTION_FIELD_XY_DIR * (field_reverse_y ? -1 : 1), v.z};
}
