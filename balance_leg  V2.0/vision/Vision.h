//#ifndef NAUTILUS_Vision_H
//#define NAUTILUS_Vision_H
//#include "struct_typedef.h"
//#define CONST__HEAD_1                  0XA5     // 帧头A5
//#define CONST__TAIL                    0XAA     // 帧尾
//#define CONST__OFF                     0        // 视觉待机


//// MyColor
//#define CONST__UNKNOWN                 0        // 未知
//#define CONST__RED                     1        // 红
//#define CONST__BLUE                    2        // 蓝


//typedef union
//{
//	float d;
//	uint8_t data[4];
//}Vision_Data_float;


//typedef union
//{
//	uint32_t d;
//	uint8_t data[4];
//}Vision_Data_u32;

//typedef union
//{
//	int d;
//	uint8_t data[4];
//}Vision_Data_int;


//typedef struct
//{
//	float Vision_Yaw_Angle;
//	float Vision_Pitch_Angle;
//	uint8_t Vision_Flag_Found;
//	uint8_t Vision_Flag_Fire;
//	uint8_t ready;
//}Rx_Vision_Data_t;

//typedef struct
//{
//	uint8_t head;                 // 帧头
//	uint8_t MyColor;                // 当前车的颜色
//	uint8_t VisionMode;             // 视觉状态
//	uint8_t reset;
//	Vision_Data_float PITCH;
//	Vision_Data_float YAW;
//	Vision_Data_float ROLL;
//	uint8_t sentry;
//	uint8_t tail;                   // 帧尾
//}Tx_Vision_Data_t;

//typedef struct
//{
//	float vision_yaw;
//  float vision_pitch;
//  float vision_yaw_add;
//	
//}Vision_imformation_t;

//extern Rx_Vision_Data_t Rx_Vision_Data;
//extern Tx_Vision_Data_t Tx_Vision_Data;
//extern unsigned char Vision_Tx_buff[18];
//extern Vision_imformation_t Vision_imformation;

//void Vision_TASK(void const * argument);

//void Vision_Kalman_Init();
//void Vision_RX_Data_Handle(uint8_t *buff);
//void Vision_TX_Data_Handle(Tx_Vision_Data_t *data);
//void Vision_Send_Data();
//void Kalman_End_Handle();




























//#endif
