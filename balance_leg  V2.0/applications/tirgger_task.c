#include "tirgger_task.h"
#include "mode_task.h"
#include "cmsis_os.h"
#include "pid.h"
#include "bsp_dwt.h"
#include "config.h"
#include "can_receive.h"
#include "stdlib.h"
#include "math.h" 
#include "bsp_transmit.h"
#include "referee.h"

TIRGGER_t TIRGGER;
uint32_t tirgger_time = 0;

pid_struct_t pid_speed_tirgger_single,pid_angle_tirgger_single;   //单发pid
pid_struct_t pid_speed_tirgger_long;                              //连发pid

void StartTIRGGERTask(void const * argument)
{ vTaskDelay(10);
	tirgger_init();
 
  for(;;)
  {   
		tirgger_heat();
		tirgger_retreat();
		tirgger_mode();
		tirgger_pid_calc();
     vTaskDelay(1);
  }
}


//拨弹盘初始化
void tirgger_init(void)
{
	TIRGGER.flag_shoot_heat_warning = 0;
	TIRGGER.flag_if_back = 0;
	TIRGGER.flag_if_back_over = 1;
	TIRGGER.flag_if_single = 0;
	TIRGGER.flag_if_single_over = 1;

	pid_init(&pid_angle_tirgger_single, PID_TIRGGER_ANGLE_SINGLE_KP, PID_TIRGGER_ANGLE_SINGLE_KI, PID_TIRGGER_ANGLE_SINGLE_KD, 0, PID_TIRGGER_ANGLE_SINGLE_IMAX, PID_TIRGGER_ANGLE_SINGLE_MAX);
  pid_init(&pid_speed_tirgger_single, PID_TIRGGER_SPEED_SINGLE_KP, PID_TIRGGER_SPEED_SINGLE_KI, PID_TIRGGER_SPEED_SINGLE_KD, 0, PID_TIRGGER_SPEED_SINGLE_IMAX, PID_TIRGGER_SPEED_SINGLE_MAX);

	pid_init(&pid_speed_tirgger_long, PID_TIRGGER_SPEED_LONG_KP, PID_TIRGGER_SPEED_LONG_KI, PID_TIRGGER_SPEED_LONG_KD, 0, PID_TIRGGER_SPEED_LONG_IMAX, PID_TIRGGER_SPEED_LONG_MAX);
}




//拨弹盘pid计算
void tirgger_pid_calc(void)
{
	                                  pid_calc(&pid_angle_tirgger_single , motor[TIRGGER_motor].total_ecd, TIRGGER.ecd_total);
	 TIRGGER.pid_tirgger_single_out = pid_calc(&pid_speed_tirgger_single , motor[TIRGGER_motor].speed_rpm , pid_angle_tirgger_single.output );
	 TIRGGER.pid_tirgger_long_out =   pid_calc(&pid_speed_tirgger_long  ,  motor[TIRGGER_motor].speed_rpm , TIRGGER.v_tirgger );
	
	#ifdef TIRGGER_SENT  
	if(mode.tirgger_state == TIRGGER_BACK || mode.tirgger_state == TIRGGER_SINGLE || mode.tirgger_state == TIRGGER_STATIC)
	{                            
		TIRGGER.pid_tirgger_out = TIRGGER.pid_tirgger_single_out;
	}
	else if(mode.tirgger_state == TIRGGER_LONG)
	{
	   TIRGGER.pid_tirgger_out = TIRGGER.pid_tirgger_long_out;
	}
	else if(mode.tirgger_state == TIRGGER_WEAK)
	{
	   TIRGGER.pid_tirgger_out = 0;
	}	
	#else 
	TIRGGER.pid_tirgger_out = 0;
	#endif

}


//模式选择
void tirgger_mode(void)    
{
	
	switch(mode.tirgger_state)
	{
		case TIRGGER_SINGLE:    // 单发
			   if(TIRGGER.flag_if_single == 1)
				 {
//					 if(TIRGGER.flag_shoot_heat_warning == 0)
//					 {
					   TIRGGER.ecd_total = motor[TIRGGER_motor].total_ecd+TIRGGER_ECD;
//					 }
					 TIRGGER.flag_if_single = 0;
				 }
					
				 if(fabs(motor[TIRGGER_motor].total_ecd - TIRGGER.ecd_total) < TIRGGER_SINGLE_OVER_THRESHOLD && TIRGGER.flag_if_single == 0)
				 {
					 TIRGGER.flag_if_single_over = 1;
				 }
			   break;
		
		case TIRGGER_LONG:      // 连发
			   TIRGGER.v_tirgger =  TIRGGER.limit_v;	
         TIRGGER.ecd_total = motor[TIRGGER_motor].total_ecd;
		     break;		
		
		case TIRGGER_BACK:    // 回退
		     if(TIRGGER.flag_if_back == 1)
				 {
					 TIRGGER.ecd_total = motor[TIRGGER_motor].total_ecd - TIRGGER_ECD;
					 TIRGGER.flag_if_back = 0;
				 }
					
				 if(fabs(motor[TIRGGER_motor].total_ecd - TIRGGER.ecd_total) < IIRGGER_BACK_OVER_THRESHOLD && TIRGGER.flag_if_back == 0)
				 {
					 TIRGGER.flag_if_back_over = 1;
					 TIRGGER.tire_retreat_current = 0;
					 TIRGGER.tire_retreat_current_back = 0;
				 }
		     break;
				 
		case TIRGGER_STATIC:   //不动
			   TIRGGER.v_tirgger = 0;
//         TIRGGER.ecd_total=motor[TIRGGER_motor].total_ecd;
				 TIRGGER.tire_retreat_current = 0;
		     TIRGGER.tire_retreat_current_back = 0;
		     break;
		
		case TIRGGER_WEAK:      // 无力
			   TIRGGER.v_tirgger = 0;
         TIRGGER.ecd_total=motor[TIRGGER_motor].total_ecd;
	       TIRGGER.flag_if_back = 0;
	       TIRGGER.flag_if_back_over = 1;
	       TIRGGER.flag_if_single = 0;
	       TIRGGER.flag_if_single_over = 1;
		     break;

		default:
			break;
	}
}

/*******************************************************************摩擦轮其他控制*******************************************************************/
//卡弹计时
void tirgger_retreat(void)
{
		if( abs(motor[TIRGGER_motor].speed_rpm) <= 50 && TIRGGER.pid_tirgger_out >TIRGGER_FORWARD_TORQUE_THRESHOLD )//如果转速低而输出电流大的情况则判断为卡弹(正拨)
		{
				TIRGGER.tire_retreat_current++;
		}
		else if(TIRGGER.tire_retreat_current>0)
		{
			  TIRGGER.tire_retreat_current--;
		}
		
		 if( abs(motor[TIRGGER_motor].speed_rpm) <= 50 && TIRGGER.pid_tirgger_out < (-TIRGGER_BACK_TORQUE_THRESHOLD ))//如果转速低而输出电流大的情况则判断为卡弹(反拨)
		{
				TIRGGER.tire_retreat_current_back++;
		}
		else if(TIRGGER.tire_retreat_current_back>0)
		{
			  TIRGGER.tire_retreat_current_back--;
		}
		
		
//		if(TIRGGER.tire_retreat_current<0) 
//		{
//			TIRGGER.tire_retreat_current=0;
//		}
//		if(TIRGGER.tire_retreat_current_back<0) 
//		{
//			TIRGGER.tire_retreat_current_back=0;
//		}
		
		if(TIRGGER.tire_retreat_current > TIRGGER_FORWARD_TIME_THRESHOLD)
			 TIRGGER.flag_if_flug[0] = 1;
		else
			 TIRGGER.flag_if_flug[0] = 0;
		if(TIRGGER.tire_retreat_current_back > TIRGGER_BACK_TIME_THRESHOLD)
			 TIRGGER.flag_if_flug[1] = 1;
    else
			 TIRGGER.flag_if_flug[1] = 0;
}


////枪管热量限制
//void tirgger_heat(void)
//{	
//	float normal_tirgger_v = V_TIRGGER_15;//常态射频
//	
//	int shoot_heat_overplus = (SHOOT.shoot_barrel_heat_limit - SHOOT.real_shoot_heat)/10;   //剩余可发弹数
//	float k_tirgger_decline = (normal_tirgger_v - V_TIRGGER_01*(SHOOT.shoot_barrel_heat_cool/10.0f))/5.0f;  //射频斜坡下降比例
//	

//  if(shoot_heat_overplus >= 10)                                                     //大于10不限制
//	  TIRGGER.limit_v = normal_tirgger_v;
//	else if(shoot_heat_overplus < 10 && shoot_heat_overplus >= 5)                     //大于5小于10射频斜坡下降
//		TIRGGER.limit_v = normal_tirgger_v - k_tirgger_decline*(10 - shoot_heat_overplus);
//	else if(shoot_heat_overplus < 5 && shoot_heat_overplus > 2)                       //大于2小于5射频与冷却同步
//		TIRGGER.limit_v = V_TIRGGER_01*(SHOOT.shoot_barrel_heat_cool/10.0f);
//	else if(shoot_heat_overplus <=2 )                                                 //小于2不发弹
//	{
//		TIRGGER.flag_shoot_heat_warning = 1;
//		TIRGGER.limit_v = 0;
//	}
//}


//热量反馈检测器（反馈裁判系统下次反馈剩余热量变化-仅连发时使用)
int next_heat_change(void)
{
    int next_Shoot_quantity=0;//下次消耗弹数
    int heat_recover=0;
    int heat_consume=0;
    int heat_change=0;//剩余热量变化
    next_Shoot_quantity=(int)(TIRGGER.limit_v/(-V_TIRGGER_01)*0.25f+1);//TIRGGER.limit_v为连发转速，0.25f为反馈时差
    heat_recover=robot_status.shooter_barrel_cooling_value/10;
    heat_consume=next_Shoot_quantity*10;
    heat_change=heat_recover-heat_consume;
    return heat_change;
}


//枪管热量限制
void tirgger_heat(void)
{
 int heat_limit=robot_status.shooter_barrel_heat_limit;
 int heat=power_heat_data.shooter_17mm_barrel_heat;
	
	if(heat_limit - heat + next_heat_change() < 20)
		mode.tirgger_state = TIRGGER_STATIC;
//      TIRGGER.limit_v = 0;
	 
		 if(robot_status.shooter_barrel_cooling_value == 40 && heat_limit==50)
		 { 
			TIRGGER.limit_v = -V_TIRGGER_10;
		 }
		 else
		 {
			 if(mode.vision_switch_state == VISION_ARMOR)
			 {
				 TIRGGER.limit_v = -V_TIRGGER_15;
			 }
				 
			 if(mode.vision_switch_state == VISION_CLOSE)
			 {	
				 TIRGGER.limit_v = -V_TIRGGER_15; 
			 }
		 }
   
}


