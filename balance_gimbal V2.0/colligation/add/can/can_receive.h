#ifndef __CAN_RECEIVE_H_
#define __CAN_RECEIVE_H_

#include "struct_typedef.h"
#include "CAN_transmit.h"
#include "can.h"

typedef struct
{
  // 以下是电机电调直接回传的数据
  int16_t ecd;                    //电机的编码器数值
  int16_t last_ecd;               //上一次电机的编码器数值
  int16_t  speed_rpm;              //电机的转速值
	int16_t  given_current;				 	//电机实际电流
	uint8_t temperate;							 //电机温度

  // 以下是计算出来的电机相关数据 
  int32_t  round_cnt;              //电机旋转的总圈数
  int32_t  total_ecd;              //电机旋转的总编码器数值
  int32_t  total_angle;            //电机旋转的总角度
  int32_t  set_current;						 //电机设定的电流值
	uint32_t msg_cnt;								//每次接收到一次信息就加一
  // 以下电机计算相关数据时的中间变量，可以忽略 
  uint16_t offset_ecd;
} moto_measure_t;

typedef struct
{
	float C_Vol;	//电容电压
	float C_Power;	//电容输出功率
	float Mode_C;	//电容状态码(198为正常状态，17为c板发送错误）
	float Real_Power;	//实际功率
	float PowerData[4];
}SuperCAp_t;

typedef struct
{
	float pm_voltage;	//电流计电压
	float pm_current;	//电流计电流
	float pm_power;	  //电流计功率
}PM_t;


//超级电容的ID
//#define SUPER_CAPACITANCE_ID    ((uint16_t)0x211)

extern moto_measure_t motor[8];
extern int aad;
extern PM_t pm;

extern SuperCAp_t SuperCAP;
void get_moto_offset(moto_measure_t *ptr, uint8_t data[]);
void encoder_data_handle(moto_measure_t *ptr, uint8_t data[]);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);
int motor_mode(CAN_HandleTypeDef *hcan);

#endif
