#include "detect.h"
#include "mode_task.h"
#include "gimbal_task.h"
#include "tirgger.h"
#include "remote_control.h"
#include "cmsis_os.h"
#include "vision_task.h"
#include "ins_task.h"
#include "stm32f4xx_hal.h"
#include "bsp_transmit.h"

uint32_t mode_time = 0;
task_time_delta_t task_time_delta;
mode_t mode;

 void StartMODETask(void const * argument)
{

	mode_init();
	 vTaskDelay(10);
		while(true)
		{
			  Mode_controls();         //遥控器——键鼠切换
				vision_switch_task();    //用鼠标右键来控制（按住为开） X为大符,Z为小符
				gimbal_mode_task();      
			  shoot_mode_task();       //摩擦轮用E控制	
					task_time_delta.mode_delta = DWT_GetDeltaT(&mode_time);
			vTaskDelay(1);
    }
}


//模式初始化
void mode_init()
{
	mode.chassis_state = CHASSIS_WEAK;
  mode.gimbal_state = GIMBAL_WEAK;
  mode.tirgger_state = TIRGGER_WEAK;
	mode.shoot_state = SHOOT_CLOSE;
  mode.vision_switch_state = VISION_CLOSE;
  mode.controls_state = controller;
}	



//键鼠遥控器切换
void Mode_controls()
{
	if(mode.controls_state == controller&&rc_ctrl.rc.wheel<-500) 
 {
	mode.controls_state = keyboart;
 }
 else if(mode.controls_state == keyboart&&rc_ctrl.rc.wheel>500) 
	 {		
	  mode.controls_state = controller;
	 }
}




int aawi=0,aawi1=0,aawi2=0;
int middle_cnt=0,turn_cnt=0,ready_cnt=0;
//云台状态机
void gimbal_mode_task()
{
	if( toe_offline[DBUS_TOE].communication_state == COMMUNICATION_NONE || USART_Rx_data.if_gimbal_work == 0)
	{
	  mode.gimbal_state = GIMBAL_WEAK;
		GIMBAL.if_enable = 0;
	}
	else
	{
		GIMBAL.if_enable = 1;
		switch(mode.gimbal_state)
		{
			case GIMBAL_WEAK:
					 if(rc_ctrl.rc.s_l == 2 || GIMBAL.IF_NEED_WEAK == 1)
						 mode.gimbal_state = GIMBAL_WEAK;
					 else 
					 {
						 GIMBAL.IF_READY = 1;
						 mode.gimbal_state = GIMBAL_READY;
					 }
					 break;
						
			case GIMBAL_MIDDLE:
					 if(rc_ctrl.rc.s_l == 2 || GIMBAL.IF_NEED_WEAK == 1)
						 mode.gimbal_state = GIMBAL_WEAK;
					 else if( GIMBAL.IF_MIDDLE == 1)
					 {
						 mode.gimbal_state = GIMBAL_MIDDLE;
						 middle_cnt++;
					 }
					 else 
					 {
						 GIMBAL.IF_READY = 1;
						 mode.gimbal_state = GIMBAL_READY;
					 }
					 break;
					 
			case GIMBAL_READY:
					 if(rc_ctrl.rc.s_l == 2 || GIMBAL.IF_NEED_WEAK == 1)
						 mode.gimbal_state = GIMBAL_WEAK;
					 else if( GIMBAL.IF_READY == 1)
					 {
						 mode.gimbal_state = GIMBAL_READY;
						 ready_cnt++;
					 }
					 else
					 {
						 GIMBAL.yaw_tar = INS.YawTotalAngle;
						 mode.gimbal_state = GIMBAL_NORMAL;
						 GIMBAL.IF_READY_OVER = 0;
					 }
					 break;
					 
			case GIMBAL_NORMAL:
					 if(rc_ctrl.rc.s_l == 2 || GIMBAL.IF_NEED_WEAK == 1)
						 mode.gimbal_state = GIMBAL_WEAK;
					 else if(GIMBAL.IF_NEED_READY == 1)
					 {
						 GIMBAL.IF_READY = 1;
						 mode.gimbal_state = GIMBAL_READY;
					 }
					 else if(mode.vision_switch_state != VISION_CLOSE && IF_DISCERN() == 1)
					   mode.gimbal_state = GIMBAL_VISION;
					 else mode.gimbal_state = GIMBAL_NORMAL;
					 break;				 
					 
			case GIMBAL_TURN:
					 break;
					 
			case GIMBAL_VISION:  
           if(rc_ctrl.rc.s_l == 2 || GIMBAL.IF_NEED_WEAK == 1)
					 {aawi++;
						 mode.gimbal_state = GIMBAL_WEAK;
					 }
					 else if(mode.vision_switch_state != VISION_CLOSE && IF_DISCERN() == 1)
					   mode.gimbal_state = GIMBAL_VISION;
					 else mode.gimbal_state = GIMBAL_NORMAL;
					 break;				
					 
			default:
					 break;
		} 	
  }	
}

//视觉模式判断
void vision_switch_task(void)
{
	if(mode.controls_state == controller)
	{//|| IF_DISCERN() == 0
		if(rc_ctrl.rc.s_r != 1 || toe_offline[DBUS_TOE].communication_state == COMMUNICATION_NONE || rc_ctrl.rc.s_l == 2)
			mode.vision_switch_state = VISION_CLOSE;
		else if(rc_ctrl.rc.s_r == 1)
			mode.vision_switch_state = VISION_ARMOR;
//		else if(rc_ctrl.rc.s_r == 1 && rc_ctrl.rc.s_l == 3)
//			mode.vision_switch_state = VISION_ARMOR;
//		else if(rc_ctrl.rc.s_r == 1 && rc_ctrl.rc.s_l == 3)
//			mode.vision_switch_state = VISION_BIG_MECHANISM;
//		else if(rc_ctrl.rc.s_r == 1 && rc_ctrl.rc.s_l == 1)
//			mode.vision_switch_state = VISION_BIG_MECHANISM;
	}
	else if(mode.controls_state == keyboart)
	{
		if(rc_ctrl.mouse.press_r != 1 || toe_offline[DBUS_TOE].communication_state == COMMUNICATION_NONE || rc_ctrl.rc.s_l == 2)
			mode.vision_switch_state = VISION_CLOSE;
		else if(rc_ctrl.keyboard.key_B == 1 && rc_ctrl.mouse.press_r == 1)
		{
			  mode.vision_switch_state = VISION_CAL_MECHANISM;
		}
		else
		{
			if(rc_ctrl.mouse.press_r == 1 && rc_ctrl.keyboard.key_X == 0 && rc_ctrl.keyboard.key_C == 0)
				mode.vision_switch_state = VISION_ARMOR;
			else if(rc_ctrl.mouse.press_r == 1 && rc_ctrl.keyboard.key_X == 1 && rc_ctrl.keyboard.key_C == 0)
				mode.vision_switch_state = VISION_BIG_MECHANISM;
			else if(rc_ctrl.mouse.press_r == 1 && rc_ctrl.keyboard.key_X == 0 && rc_ctrl.keyboard.key_C == 1) 
				mode.vision_switch_state = VISION_SMALL_MECHANISM;
	  }
	}
}

//摩擦轮模式判断
void shoot_mode_task(void)
{  if(toe_offline[DBUS_TOE].communication_state == COMMUNICATION_NONE || USART_Rx_data.if_shoot_work == 0 || rc_ctrl.rc.s_l == 2)
	   mode.shoot_state = SHOOT_CLOSE;
	 else if((mode.controls_state == controller && rc_ctrl.rc.s_r != 2) || (mode.controls_state == keyboart && rc_ctrl.keyboard.flag_E == 1) )
		 mode.shoot_state = SHOOT_OPEN;
//	 		 mode.shoot_state = SHOOT_CLOSE;	 
	 else  
		 mode.shoot_state = SHOOT_CLOSE;	 
}

//拨弹盘状态机
void tirgger_mode_task(void)               																	
{
	switch(mode.tirgger_state)
	{
		case TIRGGER_WEAK:
			   if(mode.shoot_state == SHOOT_CLOSE)
					 mode.tirgger_state = TIRGGER_WEAK;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		case TIRGGER_STATIC:
			   if(mode.shoot_state == SHOOT_CLOSE)
					 mode.tirgger_state = TIRGGER_WEAK;
				 else if((((mode.controls_state == controller && rc_ctrl.rc.WHEEL_State == DOWN_LONG_rc) || (mode.controls_state == keyboart && rc_ctrl.mouse.KEY_L_State == PUSH_LONG_rc)) && (mode.vision_switch_state != VISION_BIG_MECHANISM || mode.vision_switch_state != VISION_SMALL_MECHANISM)))
					 mode.tirgger_state = TIRGGER_LONG;
				 else if(((mode.controls_state == controller && rc_ctrl.rc.WHEEL_State == DOWN_SHORT_rc) || (mode.controls_state == keyboart && rc_ctrl.mouse.KEY_L_State == PUSH_SHORT_rc)) && TIRGGER.flag_if_single_over == 1 )
				 {
				   mode.tirgger_state = TIRGGER_SINGLE;
					 TIRGGER.flag_if_single = 1;
					 TIRGGER.flag_if_single_over = 0;
				 }
				 else 
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		case TIRGGER_SINGLE:
			   if(mode.shoot_state == SHOOT_CLOSE) 
					 mode.tirgger_state = TIRGGER_WEAK;
			   else if(TIRGGER.flag_if_flug[0] == 1)
				 {
				   mode.tirgger_state = TIRGGER_BACK;
					 TIRGGER.flag_if_back = 1;
					 TIRGGER.flag_if_back_over = 0;
				 }
			   else if( TIRGGER.flag_if_single_over == 0 )
					 mode.tirgger_state = TIRGGER_SINGLE;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		case TIRGGER_LONG:
			   if(mode.shoot_state == SHOOT_CLOSE) 
					 mode.tirgger_state = TIRGGER_WEAK;
			   else if(TIRGGER.flag_if_flug[0] == 1)
				 {
				   mode.tirgger_state = TIRGGER_BACK;
					 TIRGGER.flag_if_back = 1;
					 TIRGGER.flag_if_back_over = 0;
				 }
				 else if(((mode.controls_state == controller && rc_ctrl.rc.WHEEL_State == DOWN_LONG_rc) || (mode.controls_state == keyboart && rc_ctrl.mouse.KEY_L_State == PUSH_LONG_rc)) && (mode.vision_switch_state != VISION_BIG_MECHANISM || mode.vision_switch_state != VISION_SMALL_MECHANISM))
					 mode.tirgger_state = TIRGGER_LONG;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;

		case TIRGGER_BACK:
				 if(mode.shoot_state == SHOOT_CLOSE) 
					 mode.tirgger_state = TIRGGER_WEAK;
			   else if(TIRGGER.flag_if_back_over == 0 && TIRGGER.flag_if_flug[1] == 0)
				   mode.tirgger_state = TIRGGER_BACK;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		default:
			   break;
	}
}
