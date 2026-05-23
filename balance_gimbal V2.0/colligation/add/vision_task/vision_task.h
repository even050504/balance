//#ifndef __VISION_TASK_H
//#define __VISION_TASK_H

//#include "stdbool.h"

//bool IF_DISCERN(void);


//#endif
#ifndef __VISION_TASK_H
#define __VISION_TASK_H

#include "struct_typedef.h"
#include "stdbool.h"

#define CONST__HEAD_1                  0XA5     // 帧头A5
#define CONST__HEAD_2                  0X5A     // 帧头5A
#define CONST__HEAD_3                  0XB2     // 帧头B2
#define CONST__HEAD_4                  0XB3     // 帧头B3
#define CONST__TAIL                    0XAA     // 帧尾AA

#define CONST__RED                     1        // 红
#define CONST__BLUE                    2        // 蓝
#define CONST__UNKNOWN                 0        // 未知

#define ARMOR_NONE       -1 //没识别
#define ARMOR_OUTPOST    0  //烧饼
#define ARMOR_GUARD      6  //前哨战
#define ARMOR_BASE       7  //基地

// VisionMode
#define CONST__OFF                     0        // 视觉待机
#define CONST__ARMOR_PLATE             0        // 自瞄装甲板
#define CONST__SMALL_MECHANISM         1        // 小能量机关 顺时针
#define CONST__BIG_MECHANISM           2        // 大能量机关
#define CONST__SMALL_MECHANISM_ANTI    4        // 小能量机关 逆时针
//CONST__SMALL_MECHANISM_CLOC
void StartVISIONTask(void const * argument);
void vision_rx(uint8_t *buff);
void vision_tx(void);
bool IF_DISCERN(void);
bool judge_shoot(void);

typedef union
{
	float  d;
	uint8_t data[4];
}vision_data_float;

typedef union{
	uint16_t d;
	uint8_t  data[2];
}vision_data_u16;

//武科代码    /********************************************************************************************************8/
typedef struct{
	uint8_t head;                       // 帧头1
	vision_data_float time_stamp;
	uint8_t appear;
	uint8_t shoot_rate;
	vision_data_float PITCH;
	vision_data_float YAW;
	
	vision_data_float target_yaw;       // 暂时不用
	vision_data_float target_pitch;
	
	vision_data_float enable_yaw_diff;  // 发弹阈值
	vision_data_float enable_pitch_diff;
	
	vision_data_float v_yaw;            // 速度前馈
	vision_data_float v_pitch;
	vision_data_float a_yaw;            // 加速度前馈
	vision_data_float a_pitch;
	
  uint8_t detect_color;               // 目标车体颜色	
	uint8_t id;                         // 模式	
	float  distance;                   // 距离
}Rx_Vision_Message_t;
extern Rx_Vision_Message_t Rx_Vision_Message;

typedef __packed struct
{
	uint8_t  bytebit[8];
}Rx_Vision_ByteBit_t;  
extern Rx_Vision_ByteBit_t   Rx_Vision_ByteBit;



typedef struct{
	uint8_t head;                       // 帧头1
	vision_data_float time_stamp;       // 时间戳
	
	vision_data_float YAW;	            // 云台角度（弧度）
	vision_data_float PITCH;	
	vision_data_float ROLL;
	vision_data_float ins_sum;          // 发弹数量
	vision_data_float YAW_v;	          // 云台角速度
	vision_data_float PITCH_v;	
	vision_data_float ROLL_v;
	
	vision_data_float v_x;	            // 暂时不用
	vision_data_float v_y;	
	vision_data_float v_z;
	
	vision_data_float bullet_speed;     // 弹速
	vision_data_float controller_delay;  
	
	uint8_t reset_count;
	uint8_t Detect_Color;               // 目标车的颜色
	uint8_t mode;                       // 发弹模式
}Tx_Vision_Message_t;
extern Tx_Vision_Message_t Tx_Vision_Message;

typedef __packed struct
{
	uint8_t  bytebit[8];
}Tx_Vision_ByteBit_t;


////同济通信  /*************************************************************************************************/
//typedef struct{
//	uint8_t head[2];                       // 帧头1
//	uint8_t mode;
//	vision_data_float YAW;
//	vision_data_float v_yaw;            // 速度前馈	
//	vision_data_float a_yaw;            // 加速度前馈
//	
//	vision_data_float PITCH; 
//	vision_data_float v_pitch;
//	vision_data_float a_pitch;
//	
//  vision_data_u16 crc16;         
//}Rx_Vision_Message_t;
//extern Rx_Vision_Message_t Rx_Vision_Message;

//typedef __packed struct
//{
//	uint8_t  bytebit[8];
//}Rx_Vision_ByteBit_t;
//extern Rx_Vision_ByteBit_t   Rx_Vision_ByteBit;



//typedef struct{
//	uint8_t head[2];                       // 帧头1
//	uint8_t mode;
//	vision_data_float q[4];
//	vision_data_float YAW;
//	vision_data_float v_yaw;            // 速度前馈	
//	vision_data_float PITCH;
//	vision_data_float v_pitch;
//	vision_data_float bullet_speed;
//	vision_data_u16 bullet_count;
//  vision_data_u16 crc16;      
//}Tx_Vision_Message_t;
//extern Tx_Vision_Message_t Tx_Vision_Message;

//typedef __packed struct
//{
//	uint8_t  bytebit[8];
//}Tx_Vision_ByteBit_t;


////打符老代码   /*************************************************************************************************/
//typedef struct{
//	uint8_t head;
//	
//	vision_data_float PITCH;	
//	vision_data_float YAW;
//	
//	float ARMOR_PLATE_Yaw_Angle;
//	float ARMOR_PLATE_Pitch_Angle;
//	
//	float MECHANISM_Yaw_Angle;
//	float MECHANISM_Pitch_Angle;
//  
//  float Yaw_add;	
//  float Pitch_add;
//	
//	uint8_t Vision_Flag_Found;
//	uint8_t Vision_Flag_Fire;
//	uint8_t Vision_Flag_BIGok;	
//	
//	vision_data_float pitch_v;
//	vision_data_float yaw_v;
//	vision_data_float vision_state;// -1--充值   0--丢失   1--跳板未交换半径   2--跳板正常交换半径  3--丢失目标在预测  
//	
//	uint8_t tail;
//}Rx_Vision_Message_t;
//extern Rx_Vision_Message_t Rx_Vision_Message;

//typedef __packed struct
//{
//	uint8_t  bytebit[8];
//}Rx_Vision_ByteBit_t;
//extern Rx_Vision_ByteBit_t   Rx_Vision_ByteBit;



//typedef struct{
//	uint8_t head;                // 帧头1
//	
//	uint8_t MyColor;                // 当前车的颜色
//	uint8_t VisionMode;             // 视觉状态
//	uint8_t Big_Reset;

//	vision_data_float ROLL;
//	vision_data_float PITCH;
//	vision_data_float YAW;
//	
//	bool small_direction;
//	
//	uint8_t tail;                   // 帧尾
//}Tx_Vision_Message_t;
//extern Tx_Vision_Message_t Tx_Vision_Message;

//typedef __packed struct
//{
//	uint8_t  bytebit[8];
//}Tx_Vision_ByteBit_t;

#endif
