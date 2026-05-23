#ifndef __SENT_TASK_H
#define __SENT_TASK_H
#include "stdbool.h"
#include "CAN_transmit.h"

void chassis_enable_task(void);
void StartSENTTask(void const * argument);
bool if_motor_enable(void);
void chassis_sent_task(void);
void if_leg_motor_can_break(void);
void shoot_sent_task(void);
void Signal_relay(void);
#endif
