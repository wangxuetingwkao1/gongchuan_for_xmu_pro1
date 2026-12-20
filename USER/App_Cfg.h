/**
 @brief 任务栈大小、优先级和循环延时。
 @tips uC/OS-II 的任务优先级不能重复，数值越小越优先。
**/
#ifndef  _APP_CFG_H_
#define  _APP_CFG_H_

#include "UpctrlTask.h"
#include "BleTask.h"
#include "ChassisTask.h"
/*******************任务优先级*******************/
#define STARTUP_TASK_PRIO		10
#define MainTask_PRIO			  11
#define chassis_task_PRIO		5//4
#define bluetooth_task_PRIO 8
#define upctrl_task_PRIO		4//5
#define my_gps_task_PRIO		7
/************栈大小，单位为 OS_STK 元素个数************/
#define STARTUP_TASK_STK_SIZE	256   
#define NORMAL_TASK_STK_SIZE	1024
/************每轮末尾的延时，单位 ms************/
#define UPCTRL_TASK_CYCLE_MS    5
#define BLE_TASK_CYCLE_MS       5
#endif

