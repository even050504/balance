#include "sent_task.h"
#include "cmsis_os.h"
#include "can_receive.h"
#include "gimbal_task.h"
#include "shoot.h"
#include "tirgger.h"
#include "config.h"
#include "bsp_dwt.h"
#include "mode_task.h"
#include "remote_control.h"
#include "bsp_transmit.h"

uint32_t send_time = 0;
MOS_t MOS;

void StartSENTTask(void const * argument)
{ vTaskDelay(30);
	

  for(;;)
  {		
//		HAL_GPIO_WritePin(CH6_GPIO_Port ,CH6_Pin,GPIO_PIN_SET);
//		HAL_GPIO_WritePin(CH7_GPIO_Port ,CH7_Pin ,GPIO_PIN_SET);
		Signal_relay();
		
		#ifdef GIMBAL_SENT
    gimbal_sent_task();
		#else
		gimbal_sent_error_task();
    #endif
    
		if(rc_ctrl.keyboard.key_Z == 1)	
	{
	 dm_motor_ClearState(dm_yaw);
				vTaskDelay(1);
	 dm_motor_ClearState(dm_pitch);
				vTaskDelay(1);
	}	
	
		#ifdef SHOOT_SENT
    shoot_sent_task();
		#else
		shoot_sent_error_task();
    #endif
		task_time_delta.sent_delta = DWT_GetDeltaT(&send_time);
		 vTaskDelay(1);
  }
}


/******************************************电流发送正常************************************************/
int dm_a=0,dm_b=0;
//云台电流正常
void gimbal_sent_task(void)
{	
	gimbal_enable();
	
	if(mode.gimbal_state != GIMBAL_WEAK && USART_Rx_data.if_transmit_break == 0)    //云台启动
  {  
		dm_motor_Ctrl( dm_yaw, 0, 0, 0, 0, GIMBAL.pid_yaw_speed_out);
		dm_motor_Ctrl( dm_pitch, 0, 0, 0, 0, -GIMBAL.pid_pitch_speed_out);
//				dm_motor_Ctrl( dm_pitch, 0, 0, 0, 0, -0.5f);
		vTaskDelay(1);
//		dm_motor_Ctrl( dm_yaw, 0, 0, 0, 0, 0);
//		dm_motor_Ctrl( dm_pitch, 0, 0, 0, 0, 0);		
  }
  else if(mode.gimbal_state == GIMBAL_WEAK)  //云台无力
  {		      
		dm_motor_Ctrl( dm_yaw, 0, 0, 0, 0,0);		
		dm_motor_Ctrl( dm_pitch, 0, 0, 0, 0,0);
		vTaskDelay(1);
  }				
}  




//摩擦轮电流正常
void shoot_sent_task(void)
{
 	set_motor_current(can1_200, SHOOT.shoot_left_sent_out, SHOOT.shoot_right_sent_out, 0, 0);
}



/*MOS*/
void Signal_relay(void)
{
//  //云台
//	if(USART_Rx_data.if_gimbal_work == 0)    //断电
//	{   
//		HAL_GPIO_WritePin(CH5_GPIO_Port ,CH5_Pin ,GPIO_PIN_RESET);
//	}
//	else                                     //不断电
//	{
//		HAL_GPIO_WritePin(CH5_GPIO_Port ,CH5_Pin,GPIO_PIN_SET);
//	}
	if(rc_ctrl.keyboard.key_B == 1)
	{
	  HAL_GPIO_WritePin(CH7_GPIO_Port ,CH7_Pin,GPIO_PIN_SET);   //nuc断电
	}
	else
	{
		HAL_GPIO_WritePin(CH7_GPIO_Port ,CH7_Pin,GPIO_PIN_RESET);   //nuc上电
	}
	
//	//发射机构
//	if(USART_Rx_data.if_shoot_work == 0)    //断电
//	{            
//		HAL_GPIO_WritePin(CH6_GPIO_Port ,CH6_Pin,GPIO_PIN_RESET);
//		HAL_GPIO_WritePin(CH7_GPIO_Port ,CH7_Pin ,GPIO_PIN_RESET);
//	}
//	else                                    //不断电   
//	{
//		HAL_GPIO_WritePin(CH6_GPIO_Port ,CH6_Pin,GPIO_PIN_SET);
//		HAL_GPIO_WritePin(CH7_GPIO_Port ,CH7_Pin ,GPIO_PIN_SET);
//	}
	
//  MOS.mos_pitch=HAL_GPIO_ReadPin(CH5_GPIO_Port,CH5_Pin);
	MOS.mos_shoot_2=HAL_GPIO_ReadPin(CH6_GPIO_Port,CH6_Pin);
	MOS.mos_shoot_1=HAL_GPIO_ReadPin(CH7_GPIO_Port,CH7_Pin);
}

void gimbal_enable()
{
	if(GIMBAL.if_enable == 1)    //云台启动
  {
		//pitch使能		
		if(dm_a >= 20 && pitch_dm.ERR==0)
		{
			dm_motor_START(dm_pitch );
			vTaskDelay(1);	
		}
		else
		{
			 for(;pitch_dm.ERR==0&&dm_a<20;dm_a++) 
			{
				dm_motor_START(dm_pitch );					
				if(dm_a>=20)
				{
					break;
				}	
				 vTaskDelay(1);			
			}
		}
		
   //yaw使能
		if(dm_b >= 20 && yaw_dm.ERR==0)
		{
			dm_motor_START(dm_yaw );
			vTaskDelay(1);	
		}
		else
		{
			for(;yaw_dm.ERR==0&&dm_b<20;dm_b++) 
			{
				dm_motor_START(dm_yaw );					
				if(dm_b>=20)
				{
					break;
				}	
				 vTaskDelay(1);			
			}
		}
  }
  else
	 {		   
      //pitch失能		 
			if(pitch_dm.ERR==1)
			{
				dm_motor_STOP( dm_pitch);
			}
			//yaw失能
			if(yaw_dm.ERR==1)
			{
				dm_motor_STOP( dm_yaw);
			}
	 }

	 if(pitch_dm.ERR == 1)
		 dm_a=0;
	 if(yaw_dm.ERR == 1)
		 dm_b=0;
}


/******************************************电流发送错误************************************************/
//云台电流错误
void gimbal_sent_error_task(void)
{
	if(pitch_dm.ERR==1)
  {
	 dm_motor_Ctrl( dm_pitch, 0, 0, 0, 0,0);
	}
	
	if(yaw_dm.ERR==1)
  {
	 dm_motor_Ctrl( dm_yaw, 0, 0, 0, 0,0);
	}
}



//摩擦轮电流错误
void shoot_sent_error_task(void)
{
	set_motor_current(can2_200, 0, 0, 0, 0);
}







