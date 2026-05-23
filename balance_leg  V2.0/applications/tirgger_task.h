#ifndef __TIRGGER_TASK_H
#define __TIRGGER_TASK_H

#include "stdbool.h"


#define TIRGGER_motor  2
void StartTIRGGERTask(void const * argument);
void tirgger_init(void);
void tirgger_pid_calc(void);
void tirgger_mode(void);
void tirgger_retreat(void);
void tirgger_heat(void);

typedef struct 
{
	bool vision_fire;
	bool flag_if_single;
	bool flag_if_single_over;
	bool flag_if_back;
	bool flag_if_back_over;
	bool flag_if_flug[2];//0Õý²¦,1·´²¦
	bool flag_shoot_heat_warning; 
	float ecd; 
	float ecd_total;
	float v_tirgger;
	float limit_v;
  float tire_retreat_current;
	float tire_retreat_current_back;
	float pid_tirgger_single_out;
	float pid_tirgger_long_out;
	float pid_tirgger_out;
}TIRGGER_t;
extern TIRGGER_t TIRGGER;




#endif
