#include "bsp_transmit.h"
#include "cmsis_os.h"
#include "chassis_task.h"
#include "referee.h"
#include "detect_task.h"
#include "mode_task.h"
#include "bsp_rc.h"
#include "CAN_receive.h"
#include "chassis_power_control.h"
#include "SuperCAP.h"
#include "CAN_transmit.h"
#include "ins_task.h"
#include "tof_f.h"
#include "tirgger_task.h"
#include "referee.h"

USART_Rx_data_t USART_Rx_data;
USART_Tx_data_t  USART_Tx_data;

uint8_t USART_Rx_data_handle[DATA_COUNT_RX] = {0};
uint8_t USART_Tx_buff[DATA_COUNT_TX] = {0};

extern uint16_t Get_CRC16_Check_Sum(const uint8_t * pchMessage, uint32_t dwLength);
extern const uint16_t W_CRC_TABLE[256];

void StartTransmit_Data_TTask(void const * argument)
{
	vTaskDelay(10);
	USART_Data_Send_init(&USART_Tx_data);
  for(;;)
  {
		TOFTask();
		USART_Rx_data.transmit_break_cnt++;
		if(USART_Rx_data.transmit_break_cnt>300)
		  USART_Rx_data.if_transmit_break = 1;
		else USART_Rx_data.if_transmit_break = 0;
	  H7_to_C_transmit(H7_to_C);	
    vTaskDelay(1);
  }
}

//发送数据初始化
void USART_Data_Send_init(USART_Tx_data_t *data_init)
{
	data_init->if_need_gimbal_ready = 0;
  data_init->initial_speed = 0;
	data_init->if_need_gimbal_weak = 0;
}



void H7_to_C_transmit(set_ID_t set_ID)
{
	USART_Data_Send_Handle( &USART_Tx_data);
		
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	
	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0]  = USART_Tx_data.if_need_gimbal_ready;
	tx_data[0] |= USART_Tx_data.if_need_gimbal_weak<<1;
	tx_data[0] |= USART_Tx_data.detect_color<<2;
	tx_data[0] |= USART_Tx_data.if_chassis_top<<4;
	tx_data[1]  = USART_Tx_data.initial_speed;
	
//	tx_data[2]  = USART_Tx_data.heat_limit;
//	tx_data[3]  = (USART_Tx_data.heat_limit>>8)&1;
//	tx_data[3] |= USART_Tx_data.real_heat<<1;
//	tx_data[4]  = USART_Tx_data.real_heat>>7;
	tx_data[2] = USART_Tx_data.chassis_yaw_w;
	tx_data[3] = USART_Tx_data.chassis_pitch_w;
	tx_data[4] = USART_Tx_data.chassis_pitch_w>>8;
	
//	tx_data[5]  = USART_Tx_data.heat_cool;    //5位
  tx_data[5] =  USART_Tx_data.if_gimbal_work;
	tx_data[5] |=  USART_Tx_data.if_shoot_work<<1;
	
	tx_data[5] |= USART_Tx_data.left_theta<<5;//3位
	tx_data[6]  = USART_Tx_data.left_theta>>3;//6位
	tx_data[6] |= USART_Tx_data.right_theta<<6;//2位
	tx_data[7]  = USART_Tx_data.right_theta>>2;//7位
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}




//发送数据赋值
void USART_Data_Send_Handle( USART_Tx_data_t *data)
{
	data->if_need_gimbal_ready = chassis.chassis_flag.if_need_gimbal_ready;
	data->if_need_gimbal_weak = chassis.chassis_flag.if_need_gimbal_weak;
	
	if(mode.chassis_state == CHASSIS_TOP) data->if_chassis_top = 1;
	else data->if_chassis_top = 0;
	
	if(shoot_data.initial_speed>=25) data->initial_speed = 250;
	else data->initial_speed = (int)(shoot_data.initial_speed*10);
	
	data->chassis_yaw_w = (int)(chassis.yaw_w*10);
	data->chassis_pitch_w = (int)(chassis.pitch_w*100)+400;
	
	data->if_gimbal_work = Report_IF_Gimbal_work();
	data->if_shoot_work = Report_IF_ArmorBooster_work();
	
	data->heat_limit = robot_status.shooter_barrel_heat_limit;
	data->heat_cool = robot_status.shooter_barrel_cooling_value;
	data->real_heat = power_heat_data.shooter_17mm_barrel_heat;
	
	data->left_theta = (int)((left_leg.theta + chassis.pitch)/0.01745f + 180);

	data->right_theta = (int)((right_leg.theta + chassis.pitch)/0.01745f + 180);

	data->chassis_mode = mode.chassis_state;
	//敌方颜色
	if( robot_status.robot_id <= 9 )
			data->detect_color = CONST__BLUE;
		else if( robot_status.robot_id >= 101 )
			data->detect_color = CONST__RED;
		else
			data->detect_color = CONST__UNKNOWN;

}
  


/********************************************板件通讯数据接收********************************************/

void C_to_H7_receive(USART_Rx_data_t *data, uint8_t buff[])
{
		data->if_gimbal_ready_over =    buff[0]&1;
    data->if_gimbal_turn_over =    (buff[0]>>1)&1;
		data->yaw_chassis_dirtection = (buff[0]>>2)&1;
		data->key_chassis_weak =       (buff[0]>>3)&1;
		data->controls_state =         (buff[0]>>4)&1;
    data->vision_fire =            (buff[0]>>5)&1;  
	  data->left_shoot =             (buff[0]>>6)&1; 
		data->right_shoot =            (buff[0]>>7)&1; 
	
		data->rc_ctrl_sl =              buff[1]&3;
		data->rc_ctrl_sr =             (buff[1]>>2)&3;
		data->shoot_state =            (buff[1]>>4)&3;
		data->vision_mode =            (buff[1]>>6)&3;
	
		data->rc_ctrl_ch0 = buff[2]|((buff[3]&7)<<8);
		data->rc_ctrl_ch2 = (buff[3]>>3)|(buff[4]&63)<<5;
    data->target_yaw = (buff[4]>>6)|(buff[5]<<2);				
	
		data->rc_ctrl_key_w =      buff[6]&1;
		data->rc_ctrl_key_s =     (buff[6]>>1)&1;
		data->rc_ctrl_key_a =     (buff[6]>>2)&1;
		data->rc_ctrl_key_d =     (buff[6]>>3)&1;
		data->rc_ctrl_key_q =     (buff[6]>>4)&1;
		data->rc_ctrl_key_e =     (buff[6]>>5)&1;
		data->rc_ctrl_key_r =     (buff[6]>>6)&1;
		data->rc_ctrl_key_f =     (buff[6]>>7)&1;
		data->rc_ctrl_key_g =      buff[7]&1;
		data->rc_ctrl_key_shift = (buff[7]>>1)&1;
		data->rc_ctrl_key_ctrl =  (buff[7]>>2)&1; 
		data->rc_ctrl_key_z =     (buff[7]>>3)&1;
		data->rc_ctrl_key_x =     (buff[7]>>4)&1;
		data->rc_ctrl_key_c =     (buff[7]>>5)&1;
		data->rc_ctrl_key_v =     (buff[7]>>6)&1;
		data->rc_ctrl_key_b =     (buff[7]>>7)&1;

	  USART_Data_Receive_Handle(&USART_Rx_data);
}


//接收数据赋值
void USART_Data_Receive_Handle( USART_Rx_data_t *data )
{
  chassis.chassis_flag.if_gamble_syn = data->if_gimbal_ready_over;
	chassis.chassis_flag.if_gimbal_turn_over = data->if_gimbal_turn_over;
	chassis.chassis_flag.yaw_chassis_dirtection = data->yaw_chassis_dirtection;
  chassis.chassis_flag.key_chassis_weak = 1;
	mode.controls_state = (controls_t)data->controls_state;
	mode.vision_switch_state = (vision_switch_state_t)data->vision_mode;
	mode.shoot_state = (shoot_state_t)data->shoot_state;
	chassis.target_angle = data->target_yaw - 180;
	TIRGGER.vision_fire = data->vision_fire;
	chassis.remote.rc_ctrl_sl = data->rc_ctrl_sl;
	chassis.remote.rc_ctrl_sr = data->rc_ctrl_sr;
	chassis.remote.rc_ctrl_ch0 = data->rc_ctrl_ch0 - 660;
	chassis.remote.rc_ctrl_ch2 = data->rc_ctrl_ch2 - 660;
	chassis.remote.rc_ctrl_key_w = data->rc_ctrl_key_w;
	chassis.remote.rc_ctrl_key_s = data->rc_ctrl_key_s;
	chassis.remote.rc_ctrl_key_a = data->rc_ctrl_key_a;
	chassis.remote.rc_ctrl_key_d = data->rc_ctrl_key_d;
	chassis.remote.rc_ctrl_key_q = data->rc_ctrl_key_q;
	chassis.remote.rc_ctrl_key_e = data->rc_ctrl_key_e;
	chassis.remote.rc_ctrl_key_r = data->rc_ctrl_key_r;
	chassis.remote.rc_ctrl_key_shift = data->rc_ctrl_key_shift;
	chassis.remote.rc_ctrl_key_ctrl = data->rc_ctrl_key_ctrl;
	chassis.remote.rc_ctrl_key_f = data->rc_ctrl_key_f;
	chassis.remote.rc_ctrl_key_g = data->rc_ctrl_key_g;
	chassis.remote.rc_ctrl_key_z = data->rc_ctrl_key_z;
	chassis.remote.rc_ctrl_key_x = data->rc_ctrl_key_x;
	chassis.remote.rc_ctrl_key_c = data->rc_ctrl_key_c;
	chassis.remote.rc_ctrl_key_v = data->rc_ctrl_key_v;
	chassis.remote.rc_ctrl_key_b = data->rc_ctrl_key_b;
}

