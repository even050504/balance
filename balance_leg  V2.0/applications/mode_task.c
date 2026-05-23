#include "detect_task.h"
#include "mode_task.h"
#include "chassis_task.h"
#include "cmsis_os.h"
#include "ins_task.h"
#include "CAN_receive.h"
#include "bsp_transmit.h"
#include "tirgger_task.h"
#include "tof_f.h"
#include "referee.h"

// 底盘不动时会有bug chassis.chassis_flag.if_need_gimbal_weak = 1;
						 
mode_t mode;
float jump_start_time,jump_now_time;
float iwiw=0;
 void StartMODETask(void const * argument)
{
   mode_init();
	 vTaskDelay(10);
		while(true)
		{	
			iwiw =	HAL_GetTick();
//			Mode_controls();
			chassis_mode_task(); //ctrl为小陀螺，shift为下台阶腿长，Q为上台阶腿长
// 			mode.chassis_state = CHASSIS_WEAK;
			tirgger_mode_task();
//chassis_mode_task_1();			
			vTaskDelay(1);
    }
}

void mode_init()
{
	mode.controls_state = controller;
 mode.chassis_state = CHASSIS_WEAK;
 mode.last_chassis_state = CHASSIS_WEAK;
 mode.chassis_jump_state = JUMP_READY;
 mode.last_chassis_jump_state = JUMP_READY;
 chassis.chassis_flag.if_jump = 0;
}


//键鼠遥控器切换
void Mode_controls()
{
//	if(mode.controls_state == controller&&rc_ctrl.rc.wheel<-500) 
// {
//	mode.controls_state = keyboart;
// }
// else if(mode.controls_state == keyboart&&rc_ctrl.rc.wheel>500) 
//	 {		
//	  mode.controls_state = controller;
//	 }
}

//拨弹盘状态机
void tirgger_mode_task(void)               
{
	switch(mode.tirgger_state)
	{
		case TIRGGER_WEAK:
			   if((USART_Rx_data.rc_ctrl_sl == 2 && USART_Rx_data.rc_ctrl_sr == 2 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_sl == 2 && mode.controls_state == keyboart) || (USART_Rx_data.left_shoot == 0 && USART_Rx_data.right_shoot == 0) || Report_IF_ArmorBooster_work() == 0)
					 mode.tirgger_state = TIRGGER_WEAK;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		case TIRGGER_STATIC://&& mode.vision_switch_state ==VISION_SMALL_MECHANISM && mode.vision_switch_state == VISION_BIG_MECHANISM
			   if((USART_Rx_data.rc_ctrl_sl == 2 && USART_Rx_data.rc_ctrl_sr == 2 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_sl == 2 && mode.controls_state == keyboart) || (USART_Rx_data.left_shoot == 0 && USART_Rx_data.right_shoot == 0) || Report_IF_ArmorBooster_work() == 0)
					 mode.tirgger_state = TIRGGER_WEAK;
				 else if(((mode.controls_state == controller && mode.shoot_state == LONG) || (mode.controls_state == keyboart && mode.shoot_state == LONG)) || (mode.vision_switch_state == VISION_ARMOR && TIRGGER.vision_fire == 1))
					 mode.tirgger_state = TIRGGER_LONG;
				 else if((((mode.controls_state == controller && mode.shoot_state == SINGLE) || (mode.controls_state == keyboart && mode.shoot_state == SINGLE)) ||
					         ((mode.controls_state == controller && mode.shoot_state == SINGLE) || (mode.controls_state == keyboart && mode.shoot_state == SINGLE)))  && TIRGGER.flag_if_single_over == 1 )
				 {
				   mode.tirgger_state = TIRGGER_SINGLE;
				   TIRGGER.flag_if_single = 1;
					 TIRGGER.flag_if_single_over = 0;
				 }
				 else 
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		case TIRGGER_SINGLE:
         if((USART_Rx_data.rc_ctrl_sl == 2 && USART_Rx_data.rc_ctrl_sr == 2 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_sl == 2 && mode.controls_state == keyboart) || (USART_Rx_data.left_shoot == 0 && USART_Rx_data.right_shoot == 0) || Report_IF_ArmorBooster_work() == 0)
					 mode.tirgger_state = TIRGGER_WEAK;
			   else if(TIRGGER.flag_if_flug[0] == 1)
				 {
				   mode.tirgger_state = TIRGGER_BACK;
					 TIRGGER.flag_if_back = 1;
					 TIRGGER.flag_if_back_over = 0;
					 TIRGGER.flag_if_single_over = 1;
				 	 TIRGGER.tire_retreat_current = 0;
				 }
			   else if( TIRGGER.flag_if_single_over == 0 )
					 mode.tirgger_state = TIRGGER_SINGLE;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;
				 
		case TIRGGER_LONG:
			   if((USART_Rx_data.rc_ctrl_sl == 2 && USART_Rx_data.rc_ctrl_sr == 2 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_sl == 2 && mode.controls_state == keyboart) || (USART_Rx_data.left_shoot == 0 && USART_Rx_data.right_shoot == 0) || Report_IF_ArmorBooster_work() == 0)
					 mode.tirgger_state = TIRGGER_WEAK;
			   else if(TIRGGER.flag_if_flug[0] == 1)
				 {
				   mode.tirgger_state = TIRGGER_BACK;
					 TIRGGER.flag_if_back = 1;
					 TIRGGER.flag_if_back_over = 0;
				 }
				 else if(((mode.controls_state == controller && mode.shoot_state == LONG) || (mode.controls_state == keyboart && mode.shoot_state == LONG)) || (mode.vision_switch_state == VISION_ARMOR && TIRGGER.vision_fire == 1))
					 mode.tirgger_state = TIRGGER_LONG;
				 else
					 mode.tirgger_state = TIRGGER_STATIC;
				 break;

		case TIRGGER_BACK:
				 if((USART_Rx_data.rc_ctrl_sl == 2 && USART_Rx_data.rc_ctrl_sr == 2 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_sl == 2 && mode.controls_state == keyboart) || (USART_Rx_data.left_shoot == 0 && USART_Rx_data.right_shoot == 0) || Report_IF_ArmorBooster_work() == 0)
					 mode.tirgger_state = TIRGGER_WEAK;
			   else if(TIRGGER.flag_if_back_over == 0 && TIRGGER.flag_if_flug[1] == 0)
				   mode.tirgger_state = TIRGGER_BACK;
				 else
				 {
					 mode.tirgger_state = TIRGGER_STATIC;
					 TIRGGER.flag_if_back_over = 1;
				 	 TIRGGER.tire_retreat_current = 0;
					 TIRGGER.tire_retreat_current_back = 0;
				 }
				 break;
				 
		default:
			   break;
	}
}

void chassis_mode_task()
{
	if(USART_Rx_data.key_chassis_weak == 1 || Report_IF_Chassis_work() == 0 || 
		leg_motor[0][0].if_break == 1 || leg_motor[1][0].if_break == 1 || leg_motor[0][1].if_break == 1 || leg_motor[1][1].if_break == 1 
		 || wheel_motor[0].if_break == 1 || wheel_motor[1].if_break == 1 || USART_Rx_data.if_transmit_break==1)  
	{
		mode.chassis_state = CHASSIS_WEAK;
		mode.chassis_stand_state = STAND_IF_SAFE;
		mode.chassis_jump_state = JUMP_READY;
		chassis.chassis_flag.if_jump = 0;
		chassis.chassis_flag.if_stand = 0;
		chassis.chassis_flag.if_enable = 0;
		chassis.chassis_flag.if_step_up = 0;
	  chassis.chassis_flag.if_need_gimbal_weak = 1;
	  chassis.chassis_flag.if_need_gimbal_ready = 0;	
		chassis.wait_second_jump_flag = 0; // 【建议添加】紧急失能时打断二次跳跃计时
	}
	else
	{
		chassis.chassis_flag.if_enable = 1;
		switch(mode.chassis_state)
		{
		  case CHASSIS_WEAK:
				   if((USART_Rx_data.rc_ctrl_sl ==3 || USART_Rx_data.rc_ctrl_sl ==1) && if_out_of_control() == 0)
					 {
						 left_leg.target_theta_w = 0;
					   right_leg.target_theta_w = 0;
					   left_leg.target_theta = 0;
					   right_leg.target_theta = 0;
						 chassis.chassis_flag.if_stand = 1;
						 mode.chassis_state = CHASSIS_STAND;
					 }
					 else
					 {
						 left_leg.target_theta_w = 0;
					   right_leg.target_theta_w = 0;
					   left_leg.target_theta = 0;
					   right_leg.target_theta = 0;
						 mode.chassis_state = CHASSIS_WEAK;
						 mode.chassis_stand_state = STAND_IF_SAFE;
						 mode.chassis_jump_state = JUMP_READY;
						 chassis.chassis_flag.if_jump = 0;
						 chassis.chassis_flag.if_stand = 0;
						 chassis.chassis_flag.if_step_up = 0;
						 chassis.chassis_flag.if_need_gimbal_weak = 1;
             chassis.chassis_flag.if_need_gimbal_ready = 0;	
						 chassis.chassis_flag.chassis_if_reversing = 0;	
					 }
					 break;
					 
			case CHASSIS_STAND:
					 if(USART_Rx_data.rc_ctrl_sl == 2)
						 mode.chassis_state = CHASSIS_WEAK;
				   else if(chassis.chassis_flag.if_stand == 1)
					 {					   
						 mode.chassis_state = CHASSIS_STAND;
						 chassis_stand_up();
					 }
					 else
						 mode.chassis_state = CHASSIS_FOLLOW;
					 break;
					 
			case CHASSIS_FOLLOW:
					 if(USART_Rx_data.rc_ctrl_sl == 2 || if_out_of_control() == 1)
						 mode.chassis_state = CHASSIS_WEAK; 
					 else if(left_leg.leg_length > 0.28f && right_leg.leg_length > 0.20f && chassis.pitch < -8.0f*0.01745f )//(left_leg.theta > 35.0f*0.01745f || right_leg.theta > 35.0f*0.01745f)
					 {//&& (USART_Rx_data.rc_ctrl_sr == 3 || USART_Rx_data.rc_ctrl_key_e == 1)
					   chassis.chassis_flag.if_stand = 1;
						 chassis.chassis_flag.if_step_up = 1;
					   mode.chassis_state = CHASSIS_STAND;
					 }
//					 else if( (USART_Rx_data.rc_ctrl_sr == 1 && mode.last_rc_sr != 1 && mode.controls_state == controller) || ( if_jump_() == 1 && mode.controls_state == keyboart))
					 else if(  if_jump_() == 1 && (mode.controls_state == controller || mode.controls_state == keyboart))
					 {
					 	 chassis.chassis_flag.if_jump = 1;
					   mode.chassis_state = CHASSIS_JUMP;
					 }
					 else if( ((USART_Rx_data.rc_ctrl_sl == 1 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_key_ctrl == 1 && mode.controls_state == keyboart)) && fabs(chassis.chassis_v) < 1.0f)
					 {
						 mode.chassis_state = CHASSIS_TOP;
//						 chassis.top_direction *= -1;
						 chassis.chassis_flag.if_chassis_top_stop = 0;
					 }
					 else
						 mode.chassis_state = CHASSIS_FOLLOW;	
					 break;
					   
			case CHASSIS_JUMP:
				   if(USART_Rx_data.rc_ctrl_sl == 2 || if_out_of_control() == 1)
						 mode.chassis_state = CHASSIS_WEAK;
				   else if(chassis.chassis_flag.if_jump == 1)
					 {					   
						 mode.chassis_state = CHASSIS_JUMP;
						 jump_up();
					 }
					 else
						 mode.chassis_state = CHASSIS_FOLLOW;
					 break;
			
			case CHASSIS_TOP:
				   if(USART_Rx_data.rc_ctrl_sl == 2 || if_out_of_control() == 1)
						 mode.chassis_state = CHASSIS_WEAK;
					 else if((USART_Rx_data.rc_ctrl_sl == 1 && mode.controls_state == controller) || (USART_Rx_data.rc_ctrl_key_ctrl == 1 && mode.controls_state == keyboart))
					 {
						 mode.chassis_state = CHASSIS_TOP; 
					 }
					 else 
					 {
						if((chassis.target_angle > 0 && chassis.target_angle <= 60.0f && chassis.top_direction == 1) || (chassis.target_angle < 0 && chassis.target_angle >= -60.0f && chassis.top_direction == -1))
						 chassis.chassis_flag.if_chassis_top_stop = 1;
						 if( fabs(chassis.yaw_w) < 1.0f)
			  			 mode.chassis_state = CHASSIS_FOLLOW;		   
					 }
				   break;
					 		 
		}
	
	}
	   mode.last_chassis_state = mode.chassis_state;
	   mode.last_rc_sr = USART_Rx_data.rc_ctrl_sr;
}



void chassis_mode_task_1()
{
	if(USART_Rx_data.key_chassis_weak == 1 )  
	{
		mode.chassis_state = CHASSIS_WEAK;
		chassis.chassis_flag.if_enable = 0;
	}
	else
	{		
		chassis.chassis_flag.if_enable = 1;		
		if(USART_Rx_data.rc_ctrl_sl == 3)
			mode.chassis_state = CHASSIS_FOLLOW;
		else if(USART_Rx_data.rc_ctrl_sl == 2)
			mode.chassis_state = CHASSIS_WEAK;

	}
}


//陀螺顺方向停止
 void chassis_top_along_stop()
{
//	mode.last_chassis_state == CHASSIS_TOP && mode.chassis_state == CHASSIS_FOLLOW
	if(chassis.chassis_flag.if_chassis_top_stop == 1)
	{
		if(chassis.top_direction == 1)
		{
		  if(chassis.target_angle < 0 && chassis.target_angle >= -30.0f)
				mode.chassis_state = CHASSIS_FOLLOW;
			else 
				mode.chassis_state = CHASSIS_TOP;
		}
		else
		{
		  if(chassis.target_angle > 0 && chassis.target_angle <= 30.0f)
				mode.chassis_state = CHASSIS_FOLLOW;
			else 
				mode.chassis_state = CHASSIS_TOP;
		}
	}
}

//跳跃状态机
void jump_up()        
{
	static int i=0;
	jump_now_time = HAL_GetTick()/1000.0f; //获取时间
	switch(mode.chassis_jump_state)
	{
	  case JUMP_READY://蹲下
	       
		     if( left_leg.height < MIN_HEIGHT + 0.06f && right_leg.height < MIN_HEIGHT + 0.06f)
				 {
				  mode.chassis_jump_state = JUMP_START;
				 }
				 else mode.chassis_jump_state = JUMP_READY;
		     jump_start_time = HAL_GetTick()/1000.0f; //记录起跳时间
	       break;
		case JUMP_START://伸腿起跳
			
			   if(((jump_now_time - jump_start_time) >= JUMP_STRETCH_TIME_SECOND && chassis.chassis_flag.if_second_jump == 1) || ((jump_now_time - jump_start_time) >= JUMP_STRETCH_TIME_FIRST  && chassis.chassis_flag.if_second_jump == 0))     //判断起跳完成
				 {
					 mode.chassis_jump_state = JUMP_FLY;
				 }
				 else mode.chassis_jump_state = JUMP_START;
	       break;
		case JUMP_FLY://空中缩腿
			
//	       if((jump_now_time - jump_start_time) >= (JUMP_STRETCH_TIME + JUMP_SHRINK_TIME))    //判断缩腿完成
		     if( left_leg.height < MIN_HEIGHT + 0.025f && right_leg.height < MIN_HEIGHT + 0.025f)  //判断缩腿完成
				 {
					 mode.chassis_jump_state = JUMP_STAY;
				 }
				 else mode.chassis_jump_state = JUMP_FLY;
				 break;
		case JUMP_STAY://空中保持
			   if(((jump_now_time - jump_start_time) >= (JUMP_STRETCH_TIME_SECOND + JUMP_SHRINK_TIME_SECOND + JUMP_RETENT_TIME_SECOND)  && chassis.chassis_flag.if_second_jump == 1) || ((jump_now_time - jump_start_time) >= (JUMP_STRETCH_TIME_FIRST + JUMP_SHRINK_TIME_FIRST + JUMP_RETENT_TIME_FIRST) && chassis.chassis_flag.if_second_jump == 0))
				 {
				  mode.chassis_jump_state = JUMP_OUT;					 
				 }
				 else mode.chassis_jump_state = JUMP_STAY;
				 break;
	  case JUMP_OUT://结束
           chassis.chassis_flag.if_second_jump = 0;
		       for(i=0;i<1;i++)
		       {
						 mode.chassis_jump_state = JUMP_OUT;
						 break;
					 }
//					 i = 0;
					 chassis.chassis_flag.if_jump = 0;
					 mode.chassis_jump_state = JUMP_READY;
 
//					 // 【新增逻辑】判断如果是第一次自动跳跃完成，开启 0.8s 倒计时
//					 if(chassis.chassis_flag.if_second_jump == 1)
//					 {
//							 chassis.first_jump_end_time = HAL_GetTick() / 1000.0f; // 记录完成时刻
//							 chassis.wait_second_jump_flag = 1;                     // 开启二次跳跃等待
//							 chassis.chassis_flag.if_second_jump = 0;       // 清除第一次跳跃标志
//					 }
				 break;
	} 						 	 
}


int awed=0,awed1=0;
//起身状态机(待测试)
void chassis_stand_up()
{
	static float stand_now_time=0,stand_shrink_time=0;
	stand_now_time = HAL_GetTick()/1000.0f;
	switch(mode.chassis_stand_state)
	{
	  case STAND_IF_SAFE:  //车体是否安全
				 if(chassis.chassis_flag.if_step_up == 1)//上台阶
				 {
					 left_leg.target_theta_w = 0 - chassis.pitch_w;;
					 right_leg.target_theta_w = 0 - chassis.pitch_w;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 mode.chassis_stand_state = STAND_LEG_SHRINK;
				 }
				 else if( fabs(chassis.pitch) >= (15*0.01745f) || ((left_leg.theta/0.01745f+chassis.pitch/0.01745f) < -40.0f || (left_leg.theta/0.01745f+chassis.pitch/0.01745f) > 85.0f) || ((right_leg.theta/0.01745f+chassis.pitch/0.01745f) < -40.0f || (right_leg.theta/0.01745f+chassis.pitch/0.01745f) > 85.0f))				 
				 {
		 			 mode.chassis_stand_state = STAND_IF_SAFE;					 		
				 	 chassis.chassis_flag.if_need_gimbal_weak = 0;
					 chassis.chassis_flag.if_need_gimbal_ready = 1;
					 	 left_leg.target_theta = 0;
					   right_leg.target_theta = 0;
					 
					 		if(chassis.pitch<-30.0f*0.01745f)  //逆转恢复正常
	              chassis.chassis_flag.chassis_if_reversing = 1;
							 
						 if(chassis.chassis_flag.chassis_if_reversing == 1)  //逆转恢复正常
						 {
							 if(fabs(chassis.pitch)<10.0f*0.01745f)
							 {
							   chassis.chassis_flag.chassis_if_reversing = 0;
								 mode.chassis_stand_state = STAND_GABLE_SYN;	
                 break;								 
							 }
														
							 if(fabs((left_leg.theta/0.01745f) - (right_leg.theta/0.01745f)) > 10.0f) //双腿旋转判断
							 {
								 if((if_leg_same_side() == 1 && ((left_leg.theta/0.01745f+chassis.pitch/0.01745f) < (right_leg.theta/0.01745f+chassis.pitch/0.01745f))) || (if_leg_same_side() == 0 && ((left_leg.theta/0.01745f+chassis.pitch/0.01745f) > (right_leg.theta/0.01745f+chassis.pitch/0.01745f))))	 //同侧角度小的先转，不同侧角度大的先转	 
								 {							 
									 right_leg.target_theta_w = 0 - chassis.pitch_w;
									 left_leg.target_theta_w = 5.0f- chassis.pitch_w;
								 }
								 else
								 {
									 right_leg.target_theta_w = 5.0f- chassis.pitch_w;
									 left_leg.target_theta_w = 0- chassis.pitch_w;
								 }
						   }
							 else
							 {
						  	 right_leg.target_theta_w = 5.0f- chassis.pitch_w;
						     left_leg.target_theta_w = 5.0f- chassis.pitch_w;
					     }
						 }
						 else   //正转起身
						 {
							 if(fabs((left_leg.theta/0.01745f) - (right_leg.theta/0.01745f)) > 10.0f) //双腿旋转判断
							 {
								 if((if_leg_same_side() == 1 && ((left_leg.theta/0.01745f+chassis.pitch/0.01745f) < (right_leg.theta/0.01745f+chassis.pitch/0.01745f))) || (if_leg_same_side() == 0 && ((left_leg.theta/0.01745f+chassis.pitch/0.01745f) > (right_leg.theta/0.01745f+chassis.pitch/0.01745f))))	 //同侧角度大的先转，不同侧角度小的先转	 
								 {							 
									 right_leg.target_theta_w = -5.0f- chassis.pitch_w;
									 left_leg.target_theta_w = 0- chassis.pitch_w;
								 }
								 else
								 {
									 right_leg.target_theta_w = 0- chassis.pitch_w;
									 left_leg.target_theta_w = -5.0f- chassis.pitch_w;
								 }
						   }
							 else
					     {
						 	   right_leg.target_theta_w = -5.0f- chassis.pitch_w;
						     left_leg.target_theta_w = -5.0f- chassis.pitch_w;
					     }
					   }
				  }
	       else 
				 {
				   mode.chassis_stand_state = STAND_GABLE_SYN;
					 left_leg.target_theta_w = 0;
					 right_leg.target_theta_w = 0;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
           chassis.chassis_flag.chassis_if_reversing = 0;					 
				 }
         break;
				 
		case STAND_GABLE_SYN://云台是否同步
			   if( fabs(chassis.pitch) >= (35*0.01745f)) 
				 {
					 chassis.chassis_flag.if_first_gimbal_syn = 0;
					 left_leg.target_theta_w = 0- chassis.pitch_w;
					 right_leg.target_theta_w = 0- chassis.pitch_w;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_step_up = 0;
           mode.chassis_stand_state = STAND_IF_SAFE;
				 }
				 else if(chassis.chassis_flag.if_gamble_syn == 1)
				 {
					 chassis.chassis_flag.if_first_gimbal_syn = 0;
					 left_leg.target_theta_w = 0;
					 right_leg.target_theta_w = 0;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;					 
				   mode.chassis_stand_state = STAND_LEG_SHRINK;
					 stand_shrink_time = HAL_GetTick()/1000.0f;
					 chassis.chassis_flag.if_need_gimbal_weak = 0;
           chassis.chassis_flag.if_need_gimbal_ready = 0;		
				 }
				 else 
				 {
					 chassis.chassis_flag.if_first_gimbal_syn++;
					 left_leg.target_theta_w = 0;
					 right_leg.target_theta_w = 0;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_need_gimbal_weak = 0;
           chassis.chassis_flag.if_need_gimbal_ready = 1;		
					 mode.chassis_stand_state = STAND_GABLE_SYN;
				 }
				 break;
				 
		case STAND_LEG_WEAK:
			   if( fabs(chassis.pitch) >= (35*0.01745f)) 
				 {
					 left_leg.target_theta_w = 0- chassis.pitch_w;
					 right_leg.target_theta_w = 0- chassis.pitch_w;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_step_up = 0;
           mode.chassis_stand_state = STAND_IF_SAFE;
				 }
				 else if(left_leg.theta < 25.0f*0.01745f  || left_leg.theta < 25.0f*0.01745f)
				 {
					 left_leg.target_theta_w = 0;
					 right_leg.target_theta_w = 0;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
				   mode.chassis_stand_state = STAND_LEG_WEAK;
				 }
				 else mode.chassis_stand_state = STAND_LEG_SHRINK;					 
			   break;
				 
		case STAND_LEG_SHRINK://缩腿
			   if( fabs(chassis.pitch) >= (35*0.01745f)) 
				 {
					 left_leg.target_theta_w = 0- chassis.pitch_w;
					 right_leg.target_theta_w = 0- chassis.pitch_w;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_step_up = 0;
           mode.chassis_stand_state = STAND_IF_SAFE;
				 }
				 else if(chassis.chassis_flag.if_step_up == 0)//倒地自起
				 {
					if(left_leg.leg_length  < 0.165f && right_leg.leg_length < 0.165f)
					 {
						 if(((left_leg.theta/0.01745f+chassis.pitch/0.01745f) < -100.0f || (left_leg.theta/0.01745f+chassis.pitch/0.01745f) > 100.0f) || ((right_leg.theta/0.01745f+chassis.pitch/0.01745f) < -100.0f || (right_leg.theta/0.01745f+chassis.pitch/0.01745f) > 100.0f))
							 mode.chassis_stand_state = STAND_IF_SAFE;
						 else
						 {
						  left_leg.target_theta = 0;
					    right_leg.target_theta = 0;
					    left_leg.target_theta_w = 0- chassis.pitch_w;
					    right_leg.target_theta_w = 0- chassis.pitch_w;						 
						  mode.chassis_stand_state = STAND_LEG_RESET;
						 }
					 }
					else 
					{ 
						if(stand_now_time - stand_shrink_time < 1.5f)
						{
						 left_leg.target_theta = left_leg.theta;
					   right_leg.target_theta = right_leg.theta; 		
						 left_leg.target_theta_w = -3.0f - chassis.pitch_w;
					   right_leg.target_theta_w = -3.0f - chassis.pitch_w; 
							
						}
						else
						{
              chassis.chassis_flag.if_step_up = 1;			
              break;							
						}
						mode.chassis_stand_state = STAND_LEG_SHRINK;
					}
			   }
				 else //上台阶
				 {			  
          if((left_leg.leg_length  < 0.17f && right_leg.leg_length < 0.17f))
					 {
						 left_leg.target_theta = 0;
					   right_leg.target_theta = 0;
					   left_leg.target_theta_w = 0- chassis.pitch_w;
					   right_leg.target_theta_w = 0- chassis.pitch_w;			
					   chassis.chassis_flag.if_step_up = 0;						 
						 mode.chassis_stand_state = STAND_LEG_RESET;
					 }
					else 
					{ 
						left_leg.target_theta = 88.0f*0.01745f;
					  right_leg.target_theta = 88.0f*0.01745f;  
						left_leg.target_theta_w = 0 - chassis.pitch_w;
					  right_leg.target_theta_w = 0 - chassis.pitch_w;
						mode.chassis_stand_state = STAND_LEG_SHRINK;
					}
				 }
			   break;
		
		case STAND_LEG_RESET:
			   if( fabs(chassis.pitch) >= (35*0.01745f)) 
				 {awed++;
					 left_leg.target_theta_w = 0- chassis.pitch_w;
					 right_leg.target_theta_w = 0- chassis.pitch_w;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_step_up = 0;
           mode.chassis_stand_state = STAND_IF_SAFE;
				 }
				 else if( (fabs(left_leg.theta - 1.0f*0.01745f) < 9.0f*0.01745f && fabs(right_leg.theta - 1.0f*0.01745f) < 9.0f*0.01745f) && left_leg.leg_length < 0.155f && right_leg.leg_length <0.155f)
				 {
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 left_leg.target_theta_w = 0- chassis.pitch_w;
					 right_leg.target_theta_w = 0- chassis.pitch_w;
					 mode.chassis_stand_state = STAND_OUT;
				 }
				 else
				 {
					 left_leg.target_theta = 0.0f*0.01745f;
					 right_leg.target_theta = 0.0f*0.01745f;
					 left_leg.target_theta_w = 0- chassis.pitch_w;
					 right_leg.target_theta_w = 0- chassis.pitch_w;					 
					 mode.chassis_stand_state = STAND_LEG_RESET;
				 }
				 break;  
				 
		case STAND_OUT:       //结束,正常起身
				if(  fabs(chassis.pitch) >= (35*0.01745f)) 
				 { 
					 left_leg.target_theta_w = 0 - chassis.pitch_w;
					 right_leg.target_theta_w = 0 - chassis.pitch_w;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_step_up = 0;
           mode.chassis_stand_state = STAND_IF_SAFE;
				 }
				 else 
				 {
					 left_leg.target_theta_w = 0;
					 right_leg.target_theta_w = 0;
					 left_leg.target_theta = 0;
					 right_leg.target_theta = 0;	
					 chassis.chassis_flag.if_stand = 0;
					 chassis.chassis_flag.if_step_up = 0;
					 mode.chassis_stand_state = STAND_IF_SAFE;
				 }
			   break;
	} 						 	 
}
   


bool if_jump_()
{	
//	static int jump_a=0,jump_b=0;
//	if((USART_Rx_data.rc_ctrl_key_f == 1  && USART_Rx_data.rc_ctrl_key_shift == 1) && jump_b == 0)
//	{
//		 jump_a = 1;
//		 jump_b = 1;
//	}
//	else if((USART_Rx_data.rc_ctrl_key_f == 1  && USART_Rx_data.rc_ctrl_key_shift == 1) && jump_b == 1)
//	{ 
//	   jump_a = 0;
//	}
//	
//	if(USART_Rx_data.rc_ctrl_key_f != 1  || USART_Rx_data.rc_ctrl_key_shift != 1)
//	{
//	   jump_a = 0;
//		 jump_b = 0;
//	}
//	
//	return jump_a;

//	static int jump_a=0,jump_b=0;
//	if(USART_Rx_data.rc_ctrl_sr == 1 && jump_b == 0)
//	{
//		 jump_a = 1;
//		 jump_b = 1;
//	}
//	else if(USART_Rx_data.rc_ctrl_sr == 1 && jump_b == 1)
//	{   
//	   jump_a = 0;
//	}
//	
//	if(USART_Rx_data.rc_ctrl_sr != 1) 
//	{
//	   jump_a = 0;
//		 jump_b = 0;
//	}
//	
//	return jump_a;
	
	
		if((TOF[0].dis/100.0f) > (chassis.chassis_v * 0.23f + 0.086f) && (TOF[0].dis/100.0f) < (chassis.chassis_v * 0.26f+ 0.086f) && chassis.chassis_v > 0.8f && ((USART_Rx_data.rc_ctrl_key_v == 1 && USART_Rx_data.rc_ctrl_key_a == 1 && USART_Rx_data.rc_ctrl_key_shift == 1)))
		{
			chassis.chassis_flag.if_second_jump = 1;
		  return 1;
		}
		else
		{
    	chassis.chassis_flag.if_second_jump = 0;
		  return 0;
		}
		 
		
}


