#ifndef BSP_TRANSMIT_H
#define BSP_TRANSMIT_H
#include "struct_typedef.h"
#include "usart.h"
#include "stdio.h"
#include "remote_control.h"
#include "CAN_transmit.h"
#include "stdbool.h"

#define DATA_COUNT	16   //串口接收数据长度
#define DATA_COUNT_RX	80  //数据长度乘4,防止溢出

#define DATA_COUNT_TX  18    //串口发送数据长度

#define USART_RX_HAED   0XA5  //串口接收帧头
#define USART_RX_END    0XAA  //串口接收帧尾

#define USART_TX_HAED   0XA5  //串口发送帧头
#define USART_TX_END    0XAA  //串口发送帧尾

typedef union
{
    int32_t d;
    uint8_t data[4];
} usart_data_int;

typedef union
{
	float  d;
	uint8_t data[4];
}usart_data_float;


typedef union{
	uint16_t d;
	uint8_t  data[2];
}usart_data_u16;


typedef struct
{
	uint8_t            if_need_gimbal_ready;          //是否需要云台准备	
	uint8_t            if_need_weak;                  //是否无力	
	uint8_t            if_chassis_top;                //是否陀螺
	int                initial_speed;                 //弹速
	
	uint16_t           chassis_yaw_w;                 //底盘yaw转速
	uint16_t           chassis_pitch_w;               //底盘pitch转速
	
	uint16_t           heat_limit;                    //热量上限
	uint16_t           real_heat;                     //实际热量
	uint8_t            heat_cool;                     //热量冷却	
	
	uint8_t            if_gimbal_work;                //云台是否工作
	uint8_t            if_shoot_work;                 //发射机构是否工作
	
	uint8_t            chassis_mode;                  //底盘模式
	uint16_t           left_theta; 
	uint16_t           right_theta; 
	uint8_t            detect_color;                  //敌方颜色
	int                deal_left_theta;               
	int                deal_right_theta;
	float            data_1;
	float            data_2;
	float            data_3;
	float            data_4;
	float            data_5;
	
	
	int                transmit_break_cnt;
	bool               if_transmit_break;
}USART_Rx_data_t;


typedef struct
{
	uint8_t            if_gimbal_ready_over;  //云台是否准备好
	uint8_t            if_gimbal_turn_over;   //是否调头完成
	uint8_t            yaw_chassis_dirtection;//云台朝向 1正0负
	uint8_t            key_chassis_weak;      //无力按键
	uint8_t            controls_state;        //键鼠遥控器控制                        //1
  uint8_t            vision_fire;           //视觉开火判断                                
	uint8_t            left_shoot;            //左摩擦轮状态
	uint8_t            right_shoot;           //右摩擦轮状态
	
	uint8_t            rc_ctrl_sl;            //遥控器左拨杆                         
	uint8_t            rc_ctrl_sr;            //遥控器右拨杆                                
	uint8_t            shoot_state;           //发弹状态
	uint8_t            vision_mode;           //视觉模式                               //1+1=2
	
	int                rc_ctrl_ch0;           //右边上下通道+660
	int                rc_ctrl_ch2;           //右边左右通道（加负号)+660
	int                target_yaw;            //目标yaw差角+180                        //2+4=6
	
	uint8_t            rc_ctrl_key_w;
	uint8_t            rc_ctrl_key_s;
	uint8_t            rc_ctrl_key_a;
	uint8_t            rc_ctrl_key_d;
	uint8_t            rc_ctrl_key_q;
	uint8_t            rc_ctrl_key_e;
	uint8_t            rc_ctrl_key_r;
	uint8_t            rc_ctrl_key_shift;
	uint8_t            rc_ctrl_key_ctrl;
	uint8_t            rc_ctrl_key_f;
	uint8_t            rc_ctrl_key_g;   
	uint8_t            rc_ctrl_key_z;
	uint8_t            rc_ctrl_key_x;
	uint8_t            rc_ctrl_key_c;
	uint8_t            rc_ctrl_key_v;
	uint8_t            rc_ctrl_key_b;                                //6+2=8
}USART_Tx_data_t;


void USART_Data_Send_Handle( USART_Tx_data_t *data);
void Head1_data_Handle(uint8_t *buff,USART_Rx_data_t *data);
void USART_Data_Send( USART_Tx_data_t *data , uint8_t *buff);
void USART_Data_Send_init(USART_Tx_data_t *data_init);
void USART_Data_Receive_Handle( USART_Rx_data_t *data );
void H7_to_C_receive(USART_Rx_data_t *ptr, uint8_t rx_data[]);
void C_to_H7_trsndmit(set_ID_t set_ID);
extern USART_Rx_data_t USART_Rx_data;
extern USART_Tx_data_t  USART_Tx_data;

extern uint8_t USART_Rx_data_handle[DATA_COUNT_RX];
extern uint8_t USART_Tx_buff[DATA_COUNT_TX];

#endif
