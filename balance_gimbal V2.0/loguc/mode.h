#ifndef _MODE_H
#define _MODE_H
#include "main.h"
#include "remote_control.h"

#define YES true
#define NO  false

typedef enum
{
	controller=0,
	c_k=1,
	keyboart=2,
	k_c=3,
}controls_t;//操作模式

typedef enum
{
	follow=0,//跟随
	top=1,//小陀螺
	t_f=2,
	f_t=3,
	invariant=4,//下电
	
}chassis_t;//底盘模式（同时兼具上下电控制）

typedef enum
{
	stop=0,//不fa
	odd=1,//单发
	continuous=2,//连发
}pill_t;//发射模式

typedef enum
{
	zero=0,
	once=1,
	repeatedly=2,
}L_state_t;//按键状态（作鼠标长短按判断）

typedef enum
{
	armour=1,//z装甲板
	a_n=0,
	fan_min=2,//小符
	n_x=4,
	fan_max=3,//大符
	x_a=5,
}vision_t;//视觉模式切换

typedef enum
{
	close=0,//停用
	start=1,//启用
}vision_switch_t;//视觉开关切换

//

typedef enum 
{
	close_s=0,//停用
	c_s=1,
	start_s=2,//启用
	s_c=3,	
}shoot_t;//射击模式（摩擦轮）

typedef enum uint16_t
{
	DJI=0xc1,//停用
	D_S=0,
	SUPERCU=0xc6,//启用
	S_D=1,
}superelectric_t;//电容


typedef enum 
{
	close_m=0,//停用
	c_s_m=1,
	start_m=2,//启用
	s_c_m=3,
	
}magazine_t;//弹仓


typedef enum
{
	up=0,//抬头
	down=1,//平头
}flat_t;

typedef struct 
{
	controls_t controls;
	chassis_t chassis;
	pill_t pill;
	L_state_t ML_state;
	L_state_t PL_state;
	vision_t vision;
	vision_switch_t vision_switch;
	shoot_t shoot;
	superelectric_t superelectric;
	magazine_t magazine;
	flat_t tunnel_flag;
}mode_t;//模式总控



typedef enum
{
	STATE_NORMAL = 0,
	STATE_ERROR = 1,
}communite_state_t;//通信

communite_state_t communite_state_get(void);
extern mode_t mode;

#endif
