#include "can_receive.h"
#include "struct_typedef.h"
#include "bsp_transmit.h"
#include "shoot.h"

moto_measure_t motor[8];
DM_motor_measure_t yaw_dm;
DM_motor_measure_t pitch_dm;
PM_t pm;

 int a=0;
 int aad=0;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{

  CAN_RxHeaderTypeDef rx_header;
  uint8_t             rx_data[8];
  
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);   //receive can data
		switch(rx_header.StdId) //(CAN1)
		{
			
			case 0x212: //电流计
				{
					pm.pm_voltage=(float)((int32_t)(rx_data[1]<<8)|(int32_t)(rx_data[0]))/100.0f;
					pm.pm_current=(float)((int32_t)(rx_data[3]<<8)|(int32_t)(rx_data[2]))/100.0f;
					pm.pm_power = pm.pm_voltage*pm.pm_current;
					break;
				}
					
			case 0x00:  //PITCH
				{ 
					get_dm4310_motor_measure( &pitch_dm,rx_data);
				  break;
				}
			
			case 0x201:  //SHOOT_LEFT
				motor[SHOOT_LEFT].msg_cnt++ <= 50 ? get_moto_offset(&motor[SHOOT_LEFT], rx_data) : \
				encoder_data_handle(&motor[SHOOT_LEFT], rx_data);
				break;
			
			case 0x202:  //SHOOT_RIGHT
				motor[SHOOT_RIGHT].msg_cnt++ <= 50 ? get_moto_offset(&motor[SHOOT_RIGHT], rx_data) : \
				encoder_data_handle(&motor[SHOOT_RIGHT], rx_data);
				break;
			
default: 
				{
					break;
				}
	}
}

	void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
	{
		aad++;
		CAN_RxHeaderTypeDef rx_header;
    uint8_t            rx_data[8];
		
		
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data);   //receive can data
		switch(rx_header.StdId)  //(CAN2)
		{

				
				case 0x01:   //YAW
				{
					get_dm4310_motor_measure( &yaw_dm,rx_data);
				  break;
				}
				
				case 0x321://板间通信
				{	a++;
					USART_Rx_data.transmit_break_cnt = 0;
				  H7_to_C_receive(&USART_Rx_data,rx_data);
				}
				
		}		
}

static void get_moto_offset(moto_measure_t *ptr, uint8_t data[])
{
  ptr->ecd        = (uint16_t)(data[0] << 8 | data[1]);
  ptr->offset_ecd = ptr->ecd;
}

void encoder_data_handle(moto_measure_t *ptr, uint8_t data[])
{
  ptr->last_ecd      = ptr->ecd;
  ptr->ecd           = (uint16_t)(data[0] << 8 | data[1]);
  ptr->speed_rpm     = (uint16_t)(data[2] << 8 | data[3]);
	ptr->given_current = (uint16_t)(data[4] << 8 | data[5]);
	ptr->temperate     = data[6];

  if (ptr->ecd - ptr->last_ecd > 4096)
  {
    ptr->round_cnt--;
  }
  else if (ptr->ecd - ptr->last_ecd < -4096)
  {
    ptr->round_cnt++;
  }
  ptr->total_ecd = ptr->round_cnt * 8192 + ptr->ecd - ptr->offset_ecd;
  ptr->total_angle = ptr->total_ecd * 360 / 8192;
}

