#ifndef LOC_SOURCE_H
#define LOC_SOURCE_H
#include <stdint.h>
typedef struct
{
    float x, y, yaw;
    uint32_t t_us;
    uint8_t valid, src;
} Loc_Pose;
extern volatile uint8_t loc_src, loc_request, loc_zero_cmd, loc_result;
extern volatile uint8_t loc_valid, loc_zeroed;
extern volatile float zone2_x, zone2_y, zone2_yaw;
extern volatile float g431_dir_x, g431_dir_y, g431_yaw_dir;
extern volatile float g431_yaw_off;
extern volatile float field_rot_deg; /* 仅XY安装旋转，航向不加此角。 */
extern volatile uint32_t loc_age_ms;
extern volatile float loc_x, loc_y, loc_yaw;
void Loc_Init(void);
void Loc_Update(void);
Loc_Pose Loc_Get(void);
float Loc_GetYaw(void);
void Loc_FieldVectorToSource(float *x, float *y); /* 当前场地向量还原到GPS处理后的原坐标轴。 */
float Loc_GetSourceYaw(void);
uint8_t Loc_Ready(void);
uint8_t Loc_Select(uint8_t src);
void Loc_Zero(uint8_t zone);
#endif
