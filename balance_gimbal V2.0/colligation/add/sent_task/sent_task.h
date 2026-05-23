#ifndef __SENT_TASK_H
#define __SENT_TASK_H

#include "CAN_transmit.h"

#define CONST__MAX_POWERBUFFER 60
#define CONST__POWERBUFFER_Urgent 10
#define CONST__CHASSIS_TOTAL_OUTPUT_MAX 60000

void StartSENTTask(void const * argument);
void gimbal_sent_task(void);
void shoot_sent_task(void);
void tirgger_sent_task(void);
void gimbal_sent_error_task(void);
void shoot_sent_error_task(void);
void Signal_relay(void);
void gimbal_enable(void);
typedef struct
{
	float Max_PowerBuffer;
	float Real_PowerBuffer;
	float Limit_k;
	float CHAS_LimitOutput;
	float CHAS_TotalOutput;
} Power_Limit_t;
extern Power_Limit_t Power_Limit;

typedef struct
{
	int mos_shoot_1;
	int mos_shoot_2;
	int mos_pitch;
} MOS_t;
extern MOS_t MOS;
#endif
