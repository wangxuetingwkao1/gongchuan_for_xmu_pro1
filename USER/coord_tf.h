#ifndef COORD_TF_H_
#define COORD_TF_H_

typedef struct
{
    float x;
    float y;
    float z;
} Vec3;

/* 随手相机：P_gim需叠加实时伸缩/升降。c2g_t仅零位平移，不能当固定外参。 */
extern float c2g_r[3][3]; /* 直接接收X右/Y下；Y对应云台系伸缩X轴，不再额外互换。 */
extern float c2g_t[3];
extern float cam_grip_offset[3];

/* 相机固定俯视，只保留绕云台z轴的安装偏角，单位：度。 */
extern float cam_yaw;

/* 云台正对时的云台系→车体系固定变换：旋转角(度)和平移(mm)。 */
extern float base_gim_yaw_deg;
extern float base_gim_t[3];

/* 夹爪零位、RM2006角度/毫米比例和云台安装参数。 */
extern float grip_org[3];
extern float ext_k;
extern float lift_k;
extern float gim_pos[3];
extern float gim_zero;
extern float gim_dir;
extern float gim_backlash;
extern float ext_dir;
extern float lift_dir;

/**
 * @brief 根据相机绕云台z轴的安装偏角更新c2g_r。
 * @param yaw 相机画面相对云台方向的小偏角，单位：度。
 * @note 相机x向右、y向下；俯视安装矩阵在coord_tf.c，先实测方向。
 */
void Cam_Set_Yaw(float yaw);

/** @brief 将视觉输出的相机坐标转换到随云台旋转的坐标系。 */
Vec3 Cam_To_Gim(Vec3 cam);

/** @brief 计算物料相对当前夹爪中心的位置，结果轴方向与云台系一致。 */
Vec3 Cam_To_Grip(Vec3 cam);

/** @brief 相机偏差转车体系X前/Y左；无平移、不使用全场yaw。
 * @note 轮组原生X右/Y前，不能直接将本函数x/y传给BaseMove_P2P。
 *       应使用BaseMove_BackRight(-x,-y,omega)。 */
Vec3 Cam_Vec_To_Base(Vec3 cam);
/** @brief 抓取时把帧接收角下的物块坐标与正对抓取点换算成车体系误差。 */
Vec3 Cam_Grab_Error_To_Base(Vec3 cam, Vec3 target, float frame_angle, float home_angle);

/** @brief 将相机坐标(位置)转换到车体系坐标(含平移)。 */
Vec3 Cam_To_Base(Vec3 cam);

/** @brief 将物料坐标转换到场地绝对坐标系。 */
Vec3 Cam_To_World(Vec3 cam);

#endif
