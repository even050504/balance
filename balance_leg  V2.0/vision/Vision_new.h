#ifndef NAUTILUS_Vision_H
#define NAUTILUS_Vision_H
#include "struct_typedef.h"
#define CONST__HEAD_1                  0XA5     // 帧头A5
#define CONST__TAIL                    0XAA     // 帧尾
#define CONST__OFF                     0        // 视觉待机


// MyColor
#define CONST__UNKNOWN                 0        // 未知
#define CONST__RED                     1        // 红
#define CONST__BLUE                    101        // 蓝

typedef enum
{
    VISION_0X06 = 0x06,   //0x06反前哨站
	
} Vision_Mode_t;


typedef union
{
	float d;
	uint8_t data[4];
}Vision_Data_float;


typedef union
{
	uint32_t d;
	uint8_t data[4];
}Vision_Data_u32;

typedef union
{
	int16_t d;
	uint8_t data[2];
}Vision_Data_u16;

typedef union
{
	int d;
	uint8_t data[4];
}Vision_Data_int;


typedef struct
{
	uint8_t startflag ;      //没有作用
  float yaw;               //角度值*100    (接受原始为int)
  float pitch;          //角度值*100     (接受原始为uint16_t)
  uint8_t  shootstatus ;   //
  int   time_stamp;        //写入数据的时间戳无用
  uint8_t  state;          //视觉反前哨状态无用
  uint8_t  num_id;            //识别目标的数字12345为地面兵种67为前哨和基地（需要测试
  uint8_t  crc;
	uint8_t  flag_found;
	uint8_t  found_ok;
	
	float last_yaw;               //角度值*100
	
}Rx_Vision_Data_t;

typedef struct
{
	
	uint8_t startflag;    //没作用
	uint8_t flag;         //视觉模式，0x06反前哨站，0x05辅助瞄准模式，0x07反静止小陀螺，0x08辅助吊射
	Vision_Data_int  yaw;          //角度值*100
	Vision_Data_u16  pitch;        //角度值*100
	Vision_Data_u16  roll;         //
	uint8_t MyColor;        //自己是蓝色给101，红色给1
	Vision_Data_int  time_stamp;     //电控时间戳，无用
	uint8_t right_clicked;    //按下右键的标志，只要按下右键就重新拟合打击
	uint8_t user_time_bias;   //系统人为延时，电控调试的参数，100ms左右
	uint8_t outpost_state;    //前哨站的什么状态  正反转  依靠操作手来判断  此位0为正转  否则为反转
	uint8_t crc;
	
}Tx_Vision_Data_t;

typedef struct
{
	uint8_t startflag ;      //没有作用
  float yaw;               //角度值*100    (接受原始为int)
  float pitch;          //角度值*100     (接受原始为int16_t)
  uint8_t  shootstatus ;   //
  int   time_stamp;        //写入数据的时间戳无用
  uint8_t  state;          //视觉反前哨状态无用
  uint8_t  num_id;            //识别目标的数字12345为地面兵种67为前哨和基地（需要测试
  uint8_t  crc;
	
	float last_yaw[3];               //角度值*100
	
}Rx_Vision_Data_Handle_t;

typedef struct
{
	float vision_yaw;
  float vision_pitch;
  float vision_yaw_add;
	
}Vision_imformation_t;

extern Rx_Vision_Data_t Rx_Vision_Data;
extern Tx_Vision_Data_t Tx_Vision_Data;
extern unsigned char Vision_Tx_buff[19];
extern Vision_imformation_t Vision_imformation;

extern int found_flag;
extern int vvddrr;
extern int found_time ;
extern int output_mode ;

void Vision_TASK(void const * argument);

void Vision_Kalman_Init(void);
void Vision_RX_Data_Handle(uint8_t *buff);
void Vision_TX_Data_Handle(Tx_Vision_Data_t *data);
void Vision_Send_Data(void);
void Kalman_End_Handle(void);
void Vision_RX_Data_Get(void);
void Output_Mode_Judge(void);
uint8_t getCRC(uint8_t* data, int length) ;



#endif
