#ifndef CAN_TRANSMIT_H
#define CAN_TRANSMIT_H


#include "can.h"
#include "can_receive.h"
#include "struct_typedef.h"

typedef struct 
{
	CAN_HandleTypeDef *hcan;
	uint32_t Tx_StdId;
} set_ID_t;

typedef struct {
    // 转换出的实际值
    float Position;
    float Velocity;
    float Angle;
    float Torque;  
    // 电调传回的值
    int Position_int;
    int Velocity_int;
    uint8_t T_MOS;
	  uint8_t ERR;
    int Torque_int;
    uint8_t T_Rotor;
    // 控制相关
    float Torque_SET;
    // 位置角度
    // 电机内部线圈的平均温度
    // 驱动 MOS 温度
    // 位置（弧度）
} DM_motor_measure_t;

#define P_MIN -3.141593f
#define P_MAX 3.141593f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f

extern set_ID_t can1_200;
extern set_ID_t can2_200;
extern set_ID_t can1_1FF;
extern set_ID_t can2_1FF;
extern set_ID_t dm_pitch;
extern set_ID_t dm_yaw;
extern set_ID_t C_to_H7;
extern DM_motor_measure_t yaw_dm;
extern DM_motor_measure_t pitch_dm;


 
void get_dm4310_motor_measure(DM_motor_measure_t *ptr, uint8_t rx_data[]);
void set_motor_current(set_ID_t set_ID,int16_t Motor_ID_1,int16_t Motor_ID_2,int16_t Motor_ID_3,int16_t Motor_ID_4);
void dm_motor_Ctrl(set_ID_t set_ID, float _pos, float _vel, float _KP, float _KD, float _torq);
void dm_motor_START(set_ID_t set_ID);
void dm_motor_STOP(set_ID_t set_ID);
void dm_motor_SetZERO(set_ID_t set_ID);
void dm_motor_ClearState(set_ID_t set_ID);
int float_to_uint(float x, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
float Absolute_angle_Solve(float output_Position);
#endif
