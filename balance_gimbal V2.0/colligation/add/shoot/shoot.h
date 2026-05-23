#ifndef __SHOOT_H
#define __SHOOT_H

#include "stdbool.h"
#include "struct_typedef.h"

 #define SHOOT_LEFT  5
#define SHOOT_RIGHT 6

void StartSHOOTTask(void const * argument);
void shoot_init(void);
void shoot_pid_calc(void);
void shoot_mode(void) ;
void speed_adjust(float speed_max,float speed_min,float real_speed,float up_num,float down_num,float *fix);
void shoot_speed_fix(void);
void temp_shoot(void);
bool Report_IF_Fric3508_SetSpeed(void);
void shoot_heat_detect(void);

typedef enum
{
	SHOOT_DETECT_OFF = 0,   //检测关闭
	SHOOT_DETECT_READY,     //检测准备
	SHOOT_DETECT_DEFINITE,  //检测确定
}shoot_heat_state_t;//发射热量检测模式


typedef struct 
{
	bool flag_mc;
	int   last_shoot_num;
  float lost_speed[3];
  float temp_num;
	float fix_num;
	int v_shoot;
	float shoot_left_sent_out;
	float shoot_right_sent_out;
	float shoot_left_out;
	float shoot_right_out;
	float shoot_average_speed;
//裁判系统相关
	shoot_heat_state_t shoot_heat_state;
	int real_shoot_heat;
	int real_shoot_num;
	float initial_speed;
	float last_initial_speed;
	float shoot_barrel_heat_limit;
	float shoot_barrel_heat_cool;
}SHOOT_t;
extern SHOOT_t SHOOT;


#endif
