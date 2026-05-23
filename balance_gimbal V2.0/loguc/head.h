#ifndef _HEAD_H
#define _HEAD_H

#include "mode.h"
#include "bsp_delay.h"
#include "INS_task.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "bsp_pid.h"
#include "math.h"
#include "CAN_transmit.h"
#include "referee.h"

//鼠标限速
#define mouse_limit	 900
#define TURN_Safe_Angle 4.0f	//底盘与云台的偏差角度

typedef struct
{
	float Pitch_tar;
	float Yaw_tar;
	
	float Pitch_Vision_tar;
	float Yaw_Vision_tar;
	
	float Yaw_speed;
	float Pitch_speed;
	bool IF_GIMBAL_TURN_OVER;
	bool Resolve_FOLLOW_Alowd;
	
	float YAW_motor_speed_ref;    //yaw轴速度环结果  
	float PITCH_motor_speed_ref;    //yaw轴速度环结果  
	float YAW_INIT_speed_ref;
	
	float REF;
	float yaw_diff;     //底盘与云台正方向的差值
	
	int16_t YAW_INIT_ECD;//云台初始化的ecd目标值
} Gimbal_t;

extern Gimbal_t Gimbal;
extern bool Prev_GIMBAL_TURN_OVER;
extern float  g,s;

extern int flag_change;


#endif
