#ifndef ROUTE_EXEC_H
#define ROUTE_EXEC_H
#include <stdint.h>
#define ROUTE_NODE_COUNT 18U
#define ROUTE_PATH_MAX 8U
typedef struct
{
    float x, y, yaw;
    uint8_t ready;
} RouteNode;
extern volatile RouteNode route_nodes[ROUTE_NODE_COUNT];
extern volatile uint8_t route_cmd, route_owner, route_owner_request, route_owner_cmd;
extern volatile uint8_t route_auto_work, route_batch, route_state, route_stage, route_busy;
extern volatile uint8_t route_error, route_phase, route_path_id, route_count, route_index;
extern volatile uint8_t route_node_now, route_node_next, route_station_owned, route_estop;
extern volatile uint8_t route_panel_id, route_panel_count, route_panel_nodes[ROUTE_PATH_MAX];
extern volatile uint8_t route_edit_node, route_edit_cmd, route_edit_ready, route_edit_result;
extern volatile uint8_t route_import_point;
extern volatile float route_edit_x, route_edit_y, route_edit_yaw;
extern volatile float route_speed, route_turn_speed, route_accel, route_node_radius;
extern volatile float route_final_dead, route_yaw_dead, route_timeout_s;
extern volatile float route_safe_lift, route_park_ext, route_park_yaw;
extern volatile float route_target_x, route_target_y, route_target_yaw;
extern volatile uint32_t route_rx_us, route_event_drops;
void RouteExec_OnRx(uint32_t received_us);
uint8_t RouteExec_OnFrame(uint8_t code, const uint8_t *data, uint8_t length);
uint8_t RouteExec_Update(void); /* 返回1：本周期占用底盘，不调用站内状态机。 */
uint8_t RouteExec_Owns(void);
uint8_t RouteExec_HasWork(void);
void RouteExec_Stop(void);
uint8_t RouteExec_StartVisionFlow(void);
void RouteExec_Status(uint8_t payload[10]);
uint8_t RouteExec_ShiftResend(void);
#endif
