#ifndef __BSP_CAN_H_
#define __BSP_CAN_H_

#include "can.h"

//是否开启超级电容
#define DJI_SOURCE         ((uint16_t)0xC1)
#define SUPERCU_SOURCE     ((uint16_t)0xC6)


extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern uint16_t ChassisPower,Power_Buffer,limit;

void can_filter_init(void);
void JUDGE_LED (void);
//void set_motor_current( CAN_HandleTypeDef *hcan,uint32_t id_range, int16_t v1, int16_t v2, int16_t v3, int16_t v4);
//void  Send_SupPower(CAN_HandleTypeDef *hcan, uint16_t Mode ,float limit_send);
#endif

