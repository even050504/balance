#include "sent_task.h"
#include "cmsis_os.h"
#include "can_receive.h"
#include "chassis_task.h"
#include "config.h"
#include "bsp_dwt.h"
#include "mode_task.h"
#include "SuperCAP.h"
#include "CAN_transmit.h"
#include "bsp_transmit.h"
#include "chassis_power_control.h"
#include "CAN_receive.h"
#include "tirgger_task.h"
#include "referee.h"
pid_struct_t motor_111;

int mos1,mos2,mos3;
uint32_t sent_time = 0;
float sent_delta;
 
int qwwe=0;
void StartSENTTask(void const * argument)
{	 pid_init(&motor_111,5,0,0,0,0,16384);
  for(;;)
  {	
  	Signal_relay();	
		if_leg_motor_can_break();
		chassis_enable_task();
		chassis_sent_task();
//		if(qwwe==0)
//		{
//  dm_motor_SetZERO( dm_left_joint4);	
//			qwwe=1;
//		}			
//				vTaskDelay(1);
		shoot_sent_task();
		Send_SupPower(&hfdcan3);
//  if(USART_Rx_data.rc_ctrl_key_z == 1)	
//	{
//	 dm_motor_ClearState();
//		dm_motor_ClearState();
//		
//	}		
		vTaskDelay(1);	
		sent_delta = DWT_GetDeltaT(&sent_time);
		
					//set_motor_current(can1_1FF, 0 ,0,qwwe,0);		
//			set_motor_current(can2_1FF, 0,0,qwwe ,0);
//		set_motor_current(can1_1FF, 0 ,0,qwwe,0);
  }
}


int dm_l4_enable=0,dm_r4_enable=0,dm_l1_enable=0,dm_r1_enable=0;
//电机使能
void chassis_enable_task(void)
{  
//	chassis.chassis_flag.if_enable = 1;
	if(chassis.chassis_flag.if_enable == 1)
	{		
		//joint_4_left
		if(dm_l4_enable >= 20 && leg[left][joint_4].ERR==0)
		{
			dm_motor_START(dm_left_joint4 );
			vTaskDelay(1);	
		}
		else
		{
			 for(;leg[left][joint_4].ERR==0&&dm_l4_enable<20;dm_l4_enable++) 
			{
				dm_motor_START(dm_left_joint4 );					
				if(dm_l4_enable>=20)
				{
					break;
				}	
				 vTaskDelay(1);			
			}
		}

		//joint_4_right
		if(dm_r4_enable >= 20 && leg[right][joint_4].ERR==0)
		{
			dm_motor_START(dm_right_joint4 );
			vTaskDelay(1);
		}
		else
		{
			for(;leg[right][joint_4].ERR==0&&dm_r4_enable<20;dm_r4_enable++) 
			{
				dm_motor_START(dm_right_joint4 );	
				if(dm_r4_enable>=20)
				{
					break;
				}				
				 vTaskDelay(1);			
			}
		}
			
		//joint_1_left
		if(dm_l1_enable >= 20 && leg[left][joint_1].ERR==0)
		{
		  dm_motor_START(dm_left_joint1 );
			vTaskDelay(1);	
		}
		else
		{
			for(;leg[left][joint_1].ERR==0&&dm_l1_enable<20;dm_l1_enable++) 
			{
				dm_motor_START(dm_left_joint1 );
				if(dm_l1_enable>=20)
				{
					break;
				}	
				 vTaskDelay(1);			
			}
		}

		//joint_1_right
		if(dm_r1_enable >= 20 && leg[right][joint_1].ERR==0)
		{
		  dm_motor_START(dm_right_joint1 );
			vTaskDelay(1);
		}
		else
		{
			for(;leg[right][joint_1].ERR==0&&dm_r1_enable<20;dm_r1_enable++) 
			{
				dm_motor_START(dm_right_joint1 );
				if(dm_r1_enable>=20)
				{
					break;
				}	
				 vTaskDelay(1);			
			}	
		}
	}
	else
	{		
		//left_joint1ʧ��
			dm_motor_Ctrl( dm_left_joint1, 0, 0, 0, 0,0);
			if(leg[left][joint_1].ERR==1)
			{
				dm_motor_STOP( dm_left_joint1);
				vTaskDelay(1);				
			}	
					
	 //right_joint1ʧ��
			dm_motor_Ctrl( dm_right_joint1, 0, 0, 0, 0,0);
			if(leg[right][joint_1].ERR==1)
			{
				dm_motor_STOP( dm_right_joint1);
				vTaskDelay(1);
			}
				
		//left_joint4ʧ��
			dm_motor_Ctrl( dm_left_joint4, 0, 0, 0, 0,0);
			if(leg[left][joint_4].ERR==1)
			{
				dm_motor_STOP( dm_left_joint4);
				vTaskDelay(1);
			}
						
		//right_joint4ʧ��
			dm_motor_Ctrl( dm_right_joint4, 0, 0, 0, 0,0);
			if(leg[right][joint_4].ERR==1)
			{
				dm_motor_STOP( dm_right_joint4);
				vTaskDelay(1);
			}
	}//
	
		if(leg[left][joint_4].ERR==1)
			dm_l4_enable = 0; 
		if(leg[right][joint_4].ERR== 1)
			dm_r4_enable = 0;
		if(leg[left][joint_1].ERR==1)
		  dm_l1_enable = 0;  
		if(leg[right][joint_1].ERR==1)
		  dm_r1_enable = 0;
		
}    
  int right_whell=0;
//电机发电流  
void chassis_sent_task()
{			 
    if( leg_motor[0][0].if_break == 0 && leg_motor[1][0].if_break == 0 && leg_motor[0][1].if_break == 0 && leg_motor[1][1].if_break == 0 
		 && wheel_motor[0].if_break == 0 && wheel_motor[1].if_break == 0
		 && if_motor_enable()==1 && USART_Rx_data.if_transmit_break==0 && mode.chassis_state != CHASSIS_WEAK)
		{
			//使能
 			dm_motor_Ctrl( dm_left_joint4, 0, 0, 0, 0, chassis_tor.left_joint4_tor);
			dm_motor_Ctrl( dm_right_joint4, 0, 0, 0, 0, chassis_tor.right_joint4_tor);	
			set_motor_current(can1_1FF, 0 ,0,chassis_tor.left_wheel_tor,0);		
			vTaskDelay(1);	
			dm_motor_Ctrl( dm_right_joint1, 0, 0, 0, 0, chassis_tor.right_joint1_tor);	
			dm_motor_Ctrl( dm_left_joint1, 0, 0, 0, 0, chassis_tor.left_joint1_tor);	
			set_motor_current(can2_1FF, 0,0,chassis_tor.right_wheel_tor ,0);
			

		}
    else
    {
			//失能
			dm_motor_Ctrl( dm_left_joint4, 0, 0, 0, 0, 0);
			dm_motor_Ctrl( dm_right_joint4, 0, 0, 0, 0, 0);	
			set_motor_current(can1_1FF, 0 ,0,0,0);		
			vTaskDelay(1);	
			dm_motor_Ctrl( dm_right_joint1, 0, 0, 0, 0, 0);	
			dm_motor_Ctrl( dm_left_joint1, 0, 0, 0, 0, 0);	 
			set_motor_current(can2_1FF, 0,0,0 ,0);
	  
		}					
}


//摩擦轮电流正常
void shoot_sent_task(void)
{
 	set_motor_current(can3_200, 0, TIRGGER.pid_tirgger_out, 0, 0);
}

int leg_mos=0,mos1=0;
//继电器开关判断
void Signal_relay()
{
	leg_mos = Report_IF_Chassis_work();
	//底盘是否断电
	if(Report_IF_Chassis_work() == 0 || USART_Rx_data.key_chassis_weak == 1)  //断电
  {      
		HAL_GPIO_WritePin(Realy2_GPIO_Port ,Realy2_Pin,GPIO_PIN_RESET);
	  HAL_GPIO_WritePin(Relay1_GPIO_Port ,Relay1_Pin,GPIO_PIN_RESET);
	}
	else                               //不断电
	{
		HAL_GPIO_WritePin(Realy2_GPIO_Port ,Realy2_Pin,GPIO_PIN_SET);
	  HAL_GPIO_WritePin(Relay1_GPIO_Port ,Relay1_Pin,GPIO_PIN_SET);
	}
	mos1 = HAL_GPIO_ReadPin(Realy2_GPIO_Port,Realy2_Pin);
}

//是否电机使能
bool if_motor_enable()
{
	if(leg[0][0].ERR ==1 && leg[0][1].ERR ==1 && leg[1][0].ERR ==1 && leg[1][1].ERR ==1)
	  return 1;
	else
	  return 0;
}

//是否电机can失联
void if_leg_motor_can_break()
{
  leg_motor[0][0].break_cnt++;
  leg_motor[0][1].break_cnt++;
  leg_motor[1][0].break_cnt++;
  leg_motor[1][1].break_cnt++;
	
	wheel_motor[0].break_cnt++;
	wheel_motor[1].break_cnt++;
	
	if(wheel_motor[0].break_cnt>50)
   wheel_motor[0].if_break = 1;
	else wheel_motor[0].if_break = 0;
		
	if(wheel_motor[1].break_cnt>50)
   wheel_motor[1].if_break = 1;
	else wheel_motor[1].if_break = 0;
			
	
	if(leg_motor[0][0].break_cnt>50)
   leg_motor[0][0].if_break = 1;
	else leg_motor[0][0].if_break = 0;
	
		if(leg_motor[0][1].break_cnt>50)
   leg_motor[0][1].if_break = 1;
	else leg_motor[0][1].if_break = 0;
		
			if(leg_motor[1][0].break_cnt>50)
   leg_motor[1][0].if_break = 1;
	else leg_motor[1][0].if_break = 0;
			
				if(leg_motor[1][1].break_cnt>50)
   leg_motor[1][1].if_break = 1;
	else leg_motor[1][1].if_break = 0;
}




