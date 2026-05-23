#ifndef __MODE_TASK_H
#define __MODE_TASK_H

#include "stdbool.h"

void chassis_mode_task(void);  
void jump_up(void);
void mode_init(void);
void chassis_stand_up(void);
void Mode_controls(void);
void chassis_top_along_stop(void);
bool if_jump_(void);
void chassis_mode_task_1(void);
void tirgger_mode_task(void);
typedef enum
{
	controller=0,
	keyboart=1,
}controls_t;//操作模式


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
  WEAK = 0,
	SINGLE,
	LONG,
}shoot_state_t;//拨弹盘模式

typedef enum
{
	VISION_CLOSE = 0,
  VISION_ARMOR =1,
  VISION_SMALL_MECHANISM =2, //小符顺时针
  VISION_BIG_MECHANISM =3,	
}vision_switch_state_t;//视觉开关


typedef enum
{
	CHASSIS_WEAK = 0,
	CHASSIS_FOLLOW,
	CHASSIS_TOP,
	CHASSIS_JUMP,
  CHASSIS_STAND,
}chassis_state_t;//底盘模式

typedef enum
{
	STAND_IF_SAFE=0,  //车体是否安全	
	STAND_GABLE_SYN,    //云台是否同步	
	STAND_LEG_WEAK,     //腿无力（仅上台阶）
	STAND_LEG_SHRINK,   //缩腿
	STAND_LEG_RESET,    //小板凳复位
	STAND_OUT,          //结束,正常起身
}chassis_stand_state_t;//底盘起立模式


typedef enum
{
	JUMP_READY = 0,
	JUMP_START = 1,
	JUMP_FLY =2,
	JUMP_STAY =3,
	JUMP_OUT =4,
}chassis_jump_state_t;//底盘跳跃模式


typedef struct 
{
	controls_t              controls_state;
	tirgger_state_t         tirgger_state;
	shoot_state_t           shoot_state;
	vision_switch_state_t    vision_switch_state;
	chassis_state_t         chassis_state;
	chassis_stand_state_t   chassis_stand_state;
	chassis_jump_state_t    chassis_jump_state;
	int last_chassis_stand_state;
  int last_chassis_jump_state;
  int last_chassis_state;
	int last_chassis_control_state;
	int last_rc_sr;
}mode_t;//模式总控 
extern mode_t mode;
extern float iwiw;

#endif

