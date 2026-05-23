#ifndef CAN_TRANSMIT_H
#define CAN_TRANSMIT_H


#include "fdcan.h"
#include "can_receive.h"
#include "struct_typedef.h"

typedef union{
	uint32_t d;
	uint8_t  data[4];
}data_u32_t;


typedef struct 
{
	FDCAN_HandleTypeDef *hcan;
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
 

typedef struct {
    // 转换出的实际值
    int Velocity; //度每秒
    int Angle;    //度
    int Torque;   //A 
	  int8_t mode;  //抱闸状态  1代表抱闸释放指令，0代表抱闸锁死指令
	  int16_t err_state; //错误状态
//0x0002 电机堵转 
//0x0004 低压 
//0x0008 过压 
//0x0010 相电流过流 
//0x0040 功率超限 
//0x0080 标定参数写入错误 
//0x0100 超速 
//0x0800 元器件过温 
//0x1000 电机温度过温 
//0x2000 编码器校准错误 
//0x4000 编码器数据错误
	
	  //电机传回的值
	  int8_t temperature;
    int16_t  Torque_int; 
    int16_t Velocity_int;
	  int16_t Angle_int;
} MT_7025_motor_measure_t;



#define P_MIN -3.14f
#define P_MAX 3.14f
#define V_MIN -45.0f
#define V_MAX 45.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -54.0f
#define T_MAX 54.0f

extern DM_motor_measure_t leg[2][2];
extern MT_7025_motor_measure_t wheel[2];
extern set_ID_t can1_200; 
extern set_ID_t can2_200;
extern set_ID_t can3_200;
extern set_ID_t can1_1FF;
extern set_ID_t can2_1FF;
extern set_ID_t can3_1FF;
extern set_ID_t dm_pitch;
extern set_ID_t dm_yaw;

extern set_ID_t dm_left_joint1;
extern set_ID_t dm_left_joint4;
extern set_ID_t dm_right_joint1;
extern set_ID_t dm_right_joint4;
extern set_ID_t mt_left_wheel; 
extern set_ID_t mt_right_wheel;
extern set_ID_t H7_to_C;
extern set_ID_t mt_left_wheel_sent;
extern set_ID_t mt_right_wheel_sent;

extern set_ID_t mt_right_wheel_change_id ;
extern set_ID_t mt_left_wheel_change_id ;
 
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

void get_mt7025_motor_measure(MT_7025_motor_measure_t *ptr, uint8_t rx_data[]);
 void sent_get_mt7025_motor_measure(set_ID_t set_ID);
void mt_motor_Ctrl(set_ID_t set_ID, int  _torq);
void mt_motor_Stop(set_ID_t set_ID);
void mt_motor_Release(set_ID_t set_ID);
void mt_motor_Frequency_Set(set_ID_t set_ID);
void mt_motor_get_ecd(set_ID_t set_ID);
void mt_motor_active_get(set_ID_t set_ID , uint8_t cmd);
 void sent_get_mode_mt7025_motor_measure(set_ID_t set_ID);
 void get_mt7025_mode_motor_measure(MT_7025_motor_measure_t *ptr, uint8_t rx_data[]);
void mt_motor_change_id(set_ID_t set_ID);
#endif
