#ifndef __MODE_TASK_H
#define __MODE_TASK_H


#include "stdbool.h"
#include "bsp_dwt.h"

void StartMODETask(void const * argument);
void mode_init(void);
void Mode_controls(void); 
void gimbal_mode_task(void);
void vision_switch_task(void);
void shoot_mode_task(void);
void tirgger_mode_task(void);

typedef enum
{
	controller=0,
	keyboart=1,
}controls_t;//操作模式


typedef enum
{

	GIMBAL_WEAK = 0,
	GIMBAL_MIDDLE,	
	GIMBAL_READY,
  GIMBAL_NORMAL,   
	GIMBAL_TURN,
	GIMBAL_VISION,
}gimbal_state_t;//云台模式


typedef enum
{
	VISION_CLOSE = 0,
  VISION_ARMOR =1,
  VISION_SMALL_MECHANISM =2, //小符顺时针
  VISION_BIG_MECHANISM =3,	
	VISION_CAL_MECHANISM =4, //打符标定
}vision_switch_state_t;//视觉开关


typedef enum
{
	SHOOT_CLOSE = 0,
	SHOOT_OPEN = 1,
}shoot_state_t;//摩擦轮模式


typedef enum
{
	TIRGGER_WEAK = 0,
	TIRGGER_SINGLE,
	TIRGGER_LONG,
	TIRGGER_STATIC,
	TIRGGER_BACK,
}tirgger_state_t;//拨弹盘模式


typedef enum
{
	CHASSIS_WEAK = 0,
	CHASSIS_FOLLOW = 1,
	CHASSIS_TOP =2,
}chassis_state_t;//底盘模式

typedef struct 
{
	controls_t               controls_state;
  gimbal_state_t           gimbal_state;
  vision_switch_state_t    vision_switch_state;
  shoot_state_t            shoot_state;
	tirgger_state_t          tirgger_state;
	chassis_state_t          chassis_state;
}mode_t;//模式总控
extern mode_t mode;
	

typedef struct 
{
	float mode_delta;
  float gimbal_delta;
  float shoot_delta;
  float tirgger_delta;
	float sent_delta;
	float vision_delta;
	float chassis_delta;
	float vofa_delta;
	float referee_delta;
	float ins_delta;
}task_time_delta_t;//任务延时
extern task_time_delta_t task_time_delta;

#endif

