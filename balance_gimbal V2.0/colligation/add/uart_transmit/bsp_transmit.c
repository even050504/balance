#include "bsp_transmit.h"
#include "cmsis_os.h"
#include "gimbal_task.h"
#include "shoot.h"
#include "can_receive.h"
#include <string.h>
#include "config.h"
#include "detect.h"
#include "mode_task.h"
#include "ins_task.h"
#include "can_receive.h"
#include "CAN_transmit.h"
#include "vision_task.h"
#include "can_receive.h"
#include "kalman.h"

USART_Rx_data_t USART_Rx_data;
USART_Tx_data_t  USART_Tx_data;

extKalman_t kalman_chassis_pitch;

uint8_t USART_Rx_data_handle[DATA_COUNT_RX];
uint8_t USART_Tx_buff[DATA_COUNT_TX] = {0};

extern uint16_t Get_CRC16_Check_Sum(const uint8_t * pchMessage, uint32_t dwLength);
extern const uint16_t W_CRC_TABLE[256];

void StartTransmit_data_Task(void const * argument)
{
	vTaskDelay(10);	
	KalmanCreate(&kalman_chassis_pitch,0.1f,150);
	USART_Data_Send_init(&USART_Tx_data);
  for(;;)
  {
		C_to_H7_trsndmit(C_to_H7);
		USART_Rx_data.transmit_break_cnt++;
		if(USART_Rx_data.transmit_break_cnt>300)
			USART_Rx_data.if_transmit_break = 1;
		else USART_Rx_data.if_transmit_break = 0;
		
    vTaskDelay(1);
  } 
}

void H7_to_C_receive(USART_Rx_data_t *ptr, uint8_t rx_data[])
{
	
   ptr->if_need_gimbal_ready = rx_data[0]&1;
	 ptr->if_need_weak  = (rx_data[0]>>1)&1;
	 ptr->detect_color = (rx_data[0]>>2)&3; 
	 ptr->if_chassis_top = (rx_data[0]>>4)&1;
	 ptr->initial_speed = rx_data[1];
	
//	 ptr->heat_limit = rx_data[2]|((rx_data[3]&1)<<8);
//	 ptr->real_heat = ((rx_data[3]>>1)&127)|((rx_data[4]&3)<<7);
	 
	 ptr->chassis_yaw_w = rx_data[2];
	 ptr->chassis_pitch_w = rx_data[3]|(rx_data[4]<<8);
	
//	 ptr->heat_cool = rx_data[5]&31;
	 ptr->if_gimbal_work = rx_data[5]&1;
	 ptr->if_shoot_work = (rx_data[5]>>1)&1;
	
   ptr->left_theta = (rx_data[5]>>5)|((rx_data[6]&63)<<3);
	 ptr->right_theta = (rx_data[6]>>6)|(rx_data[7]<<2);
	USART_Data_Receive_Handle( ptr);//接收数据赋值
}

void C_to_H7_trsndmit(set_ID_t set_ID)
{
	USART_Data_Send_Handle(&USART_Tx_data);  //发送数据赋值
	
	CAN_TxHeaderTypeDef tx_header;
	uint8_t tx_data[8];
	uint32_t send_mail_box;
	tx_header.StdId=set_ID.Tx_StdId;
	tx_header.IDE=CAN_ID_STD;
	tx_header.RTR=CAN_RTR_DATA;
	tx_header.DLC=0x08;
	
	tx_data[0]  = USART_Tx_data.if_gimbal_ready_over;
	tx_data[0] |= USART_Tx_data.if_gimbal_turn_over<<1;
	tx_data[0] |= USART_Tx_data.yaw_chassis_dirtection<<2;
	tx_data[0] |= USART_Tx_data.key_chassis_weak<<3;
	tx_data[0] |= USART_Tx_data.controls_state<<4;
  tx_data[0] |= USART_Tx_data.vision_fire<<5;
  tx_data[0] |= USART_Tx_data.left_shoot<<6;
	tx_data[0] |= USART_Tx_data.right_shoot<<7;
	
	
	tx_data[1]  = USART_Tx_data.rc_ctrl_sl;
	tx_data[1] |= USART_Tx_data.rc_ctrl_sr<<2;
	tx_data[1] |= USART_Tx_data.shoot_state<<4;
	tx_data[1] |= USART_Tx_data.vision_mode<<6;
	
	tx_data[2]  = USART_Tx_data.rc_ctrl_ch0&255;
	
	tx_data[3]  = USART_Tx_data.rc_ctrl_ch0>>8;
	tx_data[3] |= (USART_Tx_data.rc_ctrl_ch2<<3)&248;
	
	tx_data[4]  = (USART_Tx_data.rc_ctrl_ch2>>5)&63;
	tx_data[4] |= (USART_Tx_data.target_yaw<<6)&192;
	tx_data[5]  = (USART_Tx_data.target_yaw>>2)&127;
	
	tx_data[6]  = USART_Tx_data.rc_ctrl_key_w;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_s<<1;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_a<<2;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_d<<3;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_q<<4;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_e<<5;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_r<<6;
	tx_data[6] |= USART_Tx_data.rc_ctrl_key_f<<7;
	tx_data[7]  = USART_Tx_data.rc_ctrl_key_g;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_shift<<1;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_ctrl<<2;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_z<<3;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_x<<4;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_c<<5;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_v<<6;
	tx_data[7] |= USART_Tx_data.rc_ctrl_key_b<<7;

	HAL_CAN_AddTxMessage(set_ID.hcan,&tx_header,tx_data,&send_mail_box);
}

//发送数据初始化
void USART_Data_Send_init(USART_Tx_data_t *data_init)
{
	data_init->if_gimbal_ready_over = 0;
	data_init->if_gimbal_turn_over = 0; 	
	data_init->yaw_chassis_dirtection = 0;	
	data_init->key_chassis_weak = 1;	
	data_init->controls_state = 0;
	data_init->rc_ctrl_sl = 2;
	data_init->rc_ctrl_sr = 2;
	data_init->rc_ctrl_ch0 = 0;
	data_init->rc_ctrl_ch2 = 0;	
	data_init->target_yaw = 0; 
}


//发送数据赋值
void USART_Data_Send_Handle( USART_Tx_data_t *data)
{
	data->if_gimbal_ready_over =  GIMBAL.IF_READY_OVER; 
	if((mode.vision_switch_state == VISION_ARMOR && Rx_Vision_Message.id != 6 ) || mode.vision_switch_state == VISION_CLOSE)
	data->if_gimbal_turn_over = 1; 
	else  	data->if_gimbal_turn_over = 0; 
	
	if(GIMBAL.chassis_follow_yaw == YAW_CHASSIS_FRONT)
	 data->yaw_chassis_dirtection = 1;
	else data->yaw_chassis_dirtection = 0;
	
	if(toe_offline[DBUS_TOE].communication_state == COMMUNICATION_NONE)
	 data->key_chassis_weak = 1;
	else data->key_chassis_weak = 0;
	
	data->controls_state = mode.controls_state;
	data->vision_fire = judge_shoot();
	
	if(abs(motor[SHOOT_LEFT].speed_rpm) > 4000)	data->left_shoot = 1;
	else data->left_shoot = 0;
	if(abs(motor[SHOOT_RIGHT].speed_rpm) > 4000)	data->right_shoot = 1;
	else data->right_shoot = 0;  
	
	data->rc_ctrl_sl = rc_ctrl.rc.s_l;
	data->rc_ctrl_sr = rc_ctrl.rc.s_r;
	
if(mode.shoot_state != SHOOT_CLOSE)
{
	if(mode.controls_state == controller)
	{
		if(rc_ctrl.rc.WHEEL_State<=3)
	   data->shoot_state = rc_ctrl.rc.WHEEL_State;
		else data->shoot_state = 0;
	}
	else if(mode.controls_state == keyboart)
	 data->shoot_state = rc_ctrl.mouse.KEY_L_State;	
}
else data->shoot_state = 0;

	data->vision_mode = mode.vision_switch_state;
	
	data->rc_ctrl_ch0 = rc_ctrl.rc.ch0 + 660;
	data->rc_ctrl_ch2 = rc_ctrl.rc.ch1 + 660;

	if(yaw_dm.Angle - GIMBAL.chassis_follow_yaw>180)
	data->target_yaw = yaw_dm.Angle - GIMBAL.chassis_follow_yaw-360+180;
	else if(yaw_dm.Angle - GIMBAL.chassis_follow_yaw<-180)
	data->target_yaw = yaw_dm.Angle - GIMBAL.chassis_follow_yaw+360+180;
	else data->target_yaw = yaw_dm.Angle - GIMBAL.chassis_follow_yaw+180;
	
	data->rc_ctrl_key_w = rc_ctrl.keyboard.key_W;
	data->rc_ctrl_key_s = rc_ctrl.keyboard.key_S;
	data->rc_ctrl_key_a = rc_ctrl.keyboard.key_A;
	data->rc_ctrl_key_d = rc_ctrl.keyboard.key_D;
	data->rc_ctrl_key_q = rc_ctrl.keyboard.key_Q;
	data->rc_ctrl_key_e = rc_ctrl.keyboard.key_E;
	data->rc_ctrl_key_r = rc_ctrl.keyboard.key_R;
	data->rc_ctrl_key_f = rc_ctrl.keyboard.key_F;
	data->rc_ctrl_key_g = rc_ctrl.keyboard.key_G;
	data->rc_ctrl_key_shift = rc_ctrl.keyboard.key_Shift;
	data->rc_ctrl_key_ctrl = rc_ctrl.keyboard.key_CTRL;
	data->rc_ctrl_key_z = rc_ctrl.keyboard.key_Z;
	data->rc_ctrl_key_x = rc_ctrl.keyboard.key_X;
	data->rc_ctrl_key_c = rc_ctrl.keyboard.key_C;
	data->rc_ctrl_key_v = rc_ctrl.keyboard.key_V;
	data->rc_ctrl_key_b = rc_ctrl.keyboard.key_B;
}


/********************************************板件通讯数据接收********************************************/


//接收数据赋值
void USART_Data_Receive_Handle( USART_Rx_data_t *data )
{
		GIMBAL.IF_NEED_READY = data->if_need_gimbal_ready;
	  GIMBAL.IF_NEED_WEAK = data->if_need_weak;
		SHOOT.initial_speed = data->initial_speed/10.0f;
	  SHOOT.shoot_barrel_heat_cool = data->heat_cool;
	  SHOOT.shoot_barrel_heat_limit = data->heat_limit;
	  if(SHOOT.last_initial_speed != SHOOT.initial_speed)
			SHOOT.real_shoot_num++;
	  SHOOT.last_initial_speed = SHOOT.initial_speed;
		
		GIMBAL.chassis_yaw_forward_w = data->chassis_yaw_w/10.0f;
		GIMBAL.chassis_pitch_forward_w = (data->chassis_pitch_w-400)/100.0f;
		GIMBAL.kalman_chassis_pitch_forward_w = KalmanFilter(&kalman_chassis_pitch,GIMBAL.chassis_pitch_forward_w);
		
		if((USART_Rx_data.left_theta - 180) < 0)
		USART_Rx_data.deal_left_theta = (USART_Rx_data.left_theta - 180) + 360;
		else USART_Rx_data.deal_left_theta = (USART_Rx_data.left_theta - 180);
		if((USART_Rx_data.right_theta - 180) < 0)
		USART_Rx_data.deal_right_theta = (USART_Rx_data.right_theta - 180) + 360;
		else USART_Rx_data.deal_right_theta = (USART_Rx_data.right_theta - 180);
		
}

