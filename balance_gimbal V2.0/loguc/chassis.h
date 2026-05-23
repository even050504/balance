#ifndef _CHASSIS_H
#define _CHASSIS_H

#include "mode.h"
#include "bsp_delay.h"
#include "INS_task.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "bsp_pid.h"
#include "math.h"
#include "CAN_transmit.h"
#include "referee.h"
#include "CAN_receive.h"




/*系统整车运动状态标志位*/
typedef struct 
{
	bool IF_TURN_ROUND;//掉头状态
	bool Last_IF_TURN_ROUND;//上一次的掉头状态
	bool Resolve_FOLLOW_Alowd;//是否允许底盘跟随
	bool LAST_action_mode;
	float yaw_diff;
	float yaw_tar;
}CAR_ACT_FLAG_t;

typedef struct
{
	float Max_PowerBuffer;
	float Real_PowerBuffer;
	float Limit_k;
	float CHAS_LimitOutput;
	float CHAS_TotalOutput;
}Power_Limit_t;

typedef struct
{
	float Vx;
	float Vy;
	float Vz;
	float move_sen;
	float wheel_speed[4];
	uint16_t chassis_power_limit;
}chassis_move_t;

extern Power_Limit_t Power_Limit;
extern CAR_ACT_FLAG_t car_actFLAG;
extern chassis_move_t chassis_move;
extern pid_struct_t chassis_sp_pid[4];
extern pid_struct_t buffer_pid;
extern int direction;

#endif
