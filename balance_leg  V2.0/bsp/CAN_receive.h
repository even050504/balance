#ifndef __CAN_RECEIVE_H_
#define __CAN_RECEIVE_H_

#include "struct_typedef.h"
#include "CAN_transmit.h"
#include "fdcan.h"
#include "config.h"
#include "fdcan.h"
#include "stdbool.h"

/* 定义防死锁参数 */
#define BUS_OFF_RESTART_LIMIT  5     // 1秒内允许的最大连续重启次数
#define BUS_OFF_TIME_WINDOW    1000   // 时间窗口大小，单位：毫秒 (ms)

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


typedef enum 
{
  normol_cap=0,//正常超级电容模式
  just_out,//只电容放电
  wireless_in,//无线充电模式
}cap_state_t;

//新超电
typedef struct
{
  uint8_t cap_percent;//电容容量
  uint8_t If_wireless_wrong;//无线充电是否失败 ，失败需要上位机重置失败标志位
  uint8_t wireless_state;//当前无线充电状况
  uint8_t cap_wrong_code;//电容错误码
  cap_state_t cap_state;//当前电容情况
  float real_power;//当前真实功率
  float cap_v;//超电电压
	float cap_c;//电容电流
	float dcdc_c;
}SuperCAp_t;


////旧超电
//typedef struct
//{
//	float cap_v;	//电容电压
//	float C_Power;	//电容输出功率
//	float Mode_C;	//电容状态码(198为正常状态，17为c板发送错误）
//	float Real_Power;	//实际功率
//	float PowerData[4];
//}SuperCAp_t;


typedef struct
{
  int  break_cnt;
	bool if_break;
}Can_Break_t;


typedef struct
{
	float pm_voltage;	//电流计电压
	float pm_current;	//电流计电流
	float pm_power;	  //电流计功率
}PM_t;

//超级电容的ID
//#define SUPER_CAPACITANCE_ID    ((uint16_t)0x211)

extern Can_Break_t leg_motor[2][2];
extern Can_Break_t wheel_motor[2];
extern moto_measure_t motor[8];
extern int aad;
extern SuperCAp_t SuperCAP;
extern PM_t pm;
void get_moto_offset(moto_measure_t *ptr, uint8_t data[]);
void encoder_data_handle(moto_measure_t *ptr, uint8_t data[]);
void HAL_CAN_RxFifo0MsgPendingCallback(FDCAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(FDCAN_HandleTypeDef *hcan);
int motor_mode(FDCAN_HandleTypeDef *hcan);


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);


#endif
