#ifndef EYE_GEOMETRY_H
#define EYE_GEOMETRY_H

/* 右手场地系，长度 mm，俯视逆时针为正。板端轴号和符号在适配层换算。 */
typedef struct {
    float base_x, base_y, base_yaw_deg;
    float wrist_yaw_deg;        /* 相对车身前方，已归机械零位 */
    float tcp_radius, tcp_z;    /* 转轴到爪心的水平距离，以及爪心离地高度 */
} EyePose;

typedef struct {
    float pivot_x, pivot_y;     /* 转轴在车体系的位置 */
    float camera_in_tool[3];    /* 相机光心相对爪心，在工具系下表示 */
    float camera_to_tool[3][3]; /* 标定的旋转矩阵。工具 x 沿伸出方向，z 向上 */
} EyeMount;

typedef struct {
    float x, y;
} EyePoint;

/* 当前爪心在场地系的位置。pose 取编码器和 OPS9 实测值。 */
EyePoint Eye_ToolXY(const EyePose *pose, const EyeMount *mount);

/* 去畸变后的归一化像点 (u,v) 对应相机射线 (u,v,1)。
 * 按曝光时刻的位姿计算，目标平面与场地平行。成功返回 1，失败时不修改 target。
 * phase 决定平面高度：盘上块顶面、地面圆环、第一层块顶面要分别标定。 */
int Eye_ProjectToPlane(const EyePose *capture, const EyeMount *mount,
                       float u, float v, float plane_z, EyePoint *target);
#endif
