/* ===========头文件=============================================*/
#include "rcs.h"
#include "ChassisTask.h"

/* ============任务栈=============================================*/
static OS_STK chassis_task_stk[NORMAL_TASK_STK_SIZE];

/* ============用户全局变量========================================*/


/* 保留底盘任务入口，运动指令由 UpctrlTask.c 统一调度。 */
void chassis_task(void *p_arg)
{
	p_arg = p_arg;
	while(1)   
	{
		//R2_Log_Outout();
		delay_ms(5);
	}
}
/* =============底盘任务初始化======================================*/
void ChassisTask_Init()
{
	/*-----自定义初始化区域--------------------------------------*/

	/*-----创建 uC/OS-II 任务------------------------------------*/
	OSTaskCreate(chassis_task,
	           (void *)0,
	           &chassis_task_stk[NORMAL_TASK_STK_SIZE - 1],
	           chassis_task_PRIO);

}
