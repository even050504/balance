#include "shoot.h"
#include "mode_task.h"
#include "cmsis_os.h"
#include "config.h"
#include "can_receive.h"
#include "bsp_pid.h"
#include "bsp_dwt.h"
#include "stdlib.h"
#include "bsp_transmit.h"
#include "SMC.h" 

SHOOT_t SHOOT;
pid_struct_t pid_speed_shoot_left,pid_speed_shoot_right;
Vel_SMC_struct_t Vel_SMC_left_shoot;
Vel_SMC_struct_t Vel_SMC_right_shoot;
uint32_t shoot_time = 0;
	
void StartSHOOTTask(void const * argument)
{ 
	vTaskDelay(10);
	shoot_init();
  
  for(;;)
  {
		  shoot_heat_detect(); //ÈÈÁ¿ÀëÏß¼ì²â
      shoot_speed_fix();   //ÉäËÙ×ÔÊÊÓ¦			
			shoot_mode();		     //Ä¦²ÁÂÖÄ£Ê½Ñ¡Ôñ	
			shoot_pid_calc();
			task_time_delta.shoot_delta = DWT_GetDeltaT(&shoot_time);
			vTaskDelay(1);
  }
}



void shoot_init(void)
{
	SHOOT.real_shoot_heat = 0;
	SHOOT.real_shoot_num = 0;
	SHOOT.last_initial_speed = 0;
	SHOOT.last_shoot_num = 0;
	for(int i=0;i<3;i++)
	{
	SHOOT.lost_speed[i] = 0;
	}
	
 SHOOT.shoot_average_speed = SHOOT_AVERAGE_SPEED;
 SHOOT.flag_mc=1;
 SHOOT.temp_num =0;
 SHOOT.fix_num =0;
 SHOOT.v_shoot =0;

  pid_init(&pid_speed_shoot_left,  PID_SHOOT_KP_LEFT, PID_SHOOT_KI_LEFT, PID_SHOOT_KD_LEFT, 0, PID_SHOOT_IMAX_LEFT, PID_SHOOT_MAX_LEFT);
	pid_init(&pid_speed_shoot_right,  PID_SHOOT_KP_RIGHT, PID_SHOOT_KI_RIGHT, PID_SHOOT_KD_RIGHT, 0, PID_SHOOT_IMAX_RIGHT, PID_SHOOT_MAX_RIGHT);

	 Vel_SMC_init(&Vel_SMC_left_shoot, 
								150,//float A,     
								0.7f,//float Y1, 
								3500,//float K1, 
								10,//float K2, 
								80,//float phi, 
								0.3f,//float u_max,
								50.0f,//float error_eps, 
								0.0000222f,//float J, 
								0.001f,//float dt, 
								0.0000001,//float i, 
								0.05);//float i_max						

   Vel_SMC_init(&Vel_SMC_right_shoot, 
								150,//float A,     
								0.7f,//float Y1, 
								3500,//float K1, 
								10,//float K2, 
								120,//float phi, 
								0.3f,//float u_max,
								50.0f,//float error_eps, 
								0.0000222f,//float J, 
								0.001f,//float dt, 
								0.0000001,//float i, 
								0.00);//float i_max	
									
}



void shoot_pid_calc(void)
{
//	SHOOT.shoot_left_out = pid_calc(&pid_speed_shoot_left , motor[SHOOT_LEFT].speed_rpm ,SHOOT.v_shoot );
//	SHOOT.shoot_right_out = pid_calc(&pid_speed_shoot_right , motor[SHOOT_RIGHT].speed_rpm ,-SHOOT.v_shoot );
	SHOOT.shoot_left_out = Vel_SMC_calc(&Vel_SMC_left_shoot, motor[SHOOT_LEFT].speed_rpm*0.10472f, (SHOOT.v_shoot+10)*0.10472f)*52445.58f;
	SHOOT.shoot_right_out = Vel_SMC_calc(&Vel_SMC_right_shoot, motor[SHOOT_RIGHT].speed_rpm*0.10472f, -SHOOT.v_shoot*0.10472f)*52445.58f;
	
	if(mode.shoot_state == SHOOT_OPEN)                              //¿ªÆôÄ¦²ÁÂÖ
	{
	  SHOOT.shoot_left_sent_out = SHOOT.shoot_left_out;
	  SHOOT.shoot_right_sent_out = SHOOT.shoot_right_out;
    SHOOT.flag_mc = 1;
	}
	else if(mode.shoot_state == SHOOT_CLOSE)                             //¹Ø±ÕÄ¦²ÁÂÖ
	{
	  if(( abs(motor[SHOOT_RIGHT].speed_rpm) >50 || abs(motor[SHOOT_LEFT].speed_rpm) > 50)&&SHOOT.flag_mc ==1)
	  {  
	    SHOOT.shoot_left_sent_out = SHOOT.shoot_left_out;
	    SHOOT.shoot_right_sent_out = SHOOT.shoot_right_out;
	  }
	  else //if(( abs(motor[SHOOT_RIGHT].speed_rpm) <50 && abs(motor[SHOOT_LEFT].speed_rpm) < 50))
	  {
		  SHOOT.shoot_left_sent_out = 0;
	    SHOOT.shoot_right_sent_out = 0;
		  SHOOT.flag_mc = 0;
	  }
	}
}


void shoot_mode(void)   
{
	if(mode.shoot_state == SHOOT_OPEN)
	{
    SHOOT.v_shoot = SHOOT_SPEED_t + SHOOT.temp_num + SHOOT.fix_num;
	}
	else if(mode.shoot_state == SHOOT_CLOSE)
	{
    SHOOT.v_shoot = 0;
	}
}



/**********************************************************Ä¦²ÁÂÖ²¹³¥******************************************/
//ÉäËÙ×ÔÊÊÓ¦
void shoot_speed_fix(void)
{
	if(SHOOT.last_shoot_num != SHOOT.real_shoot_num)
	{
    speed_adjust( BULLET_SPEED_MAX ,BULLET_SPEED_MIN , SHOOT.initial_speed, BULLET_SPEED_ADD, BULLET_SPEED_MINUS, &SHOOT.fix_num); //ËÙ¿Ø
	}
 
	temp_shoot();	//ÎÂ¿Ø
	
	if(SHOOT.lost_speed[0]!= 0 && SHOOT.lost_speed[1]!= 0 && SHOOT.lost_speed[2]!= 0)
	{
	  SHOOT.shoot_average_speed = (SHOOT.lost_speed[0] + SHOOT.lost_speed[1] + SHOOT.lost_speed[2])/3;
	}
	else 
	{
	   SHOOT.shoot_average_speed = SHOOT_AVERAGE_SPEED;
	}
	
	 SHOOT.last_shoot_num = SHOOT.real_shoot_num;
}


//ÉäËÙ²¹³¥
void speed_adjust(float speed_max,float speed_min,float real_speed,float up_num,float down_num,float *fix)
{
	  SHOOT.lost_speed[2] = SHOOT.lost_speed[1];
		SHOOT.lost_speed[1] = SHOOT.lost_speed[0];
		SHOOT.lost_speed[0] = real_speed;
	
	if(SHOOT.lost_speed[0]<speed_min&&SHOOT.lost_speed[0]>10)
	{
		*fix = *fix + up_num;
	}
	if(SHOOT.lost_speed[0]>speed_max)
	{
		*fix = *fix - down_num;
	}

}


//ÎÂ¶È²¹³¥
void temp_shoot(void)
{
	float temp_scope = 35;
	float temp_low = 35;
	float temp_real = 0;
	
	temp_real = (motor[5].temperate + motor[6].temperate)/2;
	
	if(temp_real < temp_low)
	{
		SHOOT.temp_num = 0;
	}
	
	if(temp_real > temp_low)
	{
		SHOOT.temp_num = (temp_real - temp_low)/temp_scope*( -168);
	}
	
	if(temp_real > temp_low + temp_scope)
	{
		SHOOT.temp_num = -168;
	}	
}

/*************************************************************Ä¦²ÁÂÖ¼ì²âËã·¨****************************************************************/

//Ä¦²ÁÂÖÆô¶¯
bool Report_IF_Fric3508_SetSpeed(void)
{
	bool res;
	if(abs(motor[SHOOT_LEFT].speed_rpm - SHOOT.v_shoot) < SHOOT_OPEN_THRESHOLD && abs(motor[SHOOT_RIGHT].speed_rpm - SHOOT.v_shoot) < SHOOT_OPEN_THRESHOLD)
  {
		res = 1;
	}
  else 
	{
		res = 0;
	}
  return res;
}


int asas1=0;
int heat_cnt=0;
//ÀëÏßÈÈÁ¿¼ì²â
void shoot_heat_detect(void)
{
//	static int heat_cnt=0;
	switch(SHOOT.shoot_heat_state)
	{
	  case SHOOT_DETECT_OFF:
			   if(mode.shoot_state == SHOOT_CLOSE)
					 SHOOT.shoot_heat_state = SHOOT_DETECT_OFF;
				 else if(Report_IF_Fric3508_SetSpeed() == 1 && mode.shoot_state == SHOOT_OPEN)
					 SHOOT.shoot_heat_state = SHOOT_DETECT_READY;
				 break;
				 
		case SHOOT_DETECT_READY:
			   if(mode.shoot_state == SHOOT_CLOSE)
					 SHOOT.shoot_heat_state = SHOOT_DETECT_OFF;
			   else if(motor[SHOOT_LEFT].given_current > SHOOT_TORQUE_THRESHOLD && motor[SHOOT_RIGHT].given_current < -SHOOT_TORQUE_THRESHOLD && heat_cnt < SHOOT_TIME_THRESHOLD)
				 {asas1++;
					 SHOOT.shoot_heat_state = SHOOT_DETECT_READY;
					 heat_cnt++;
				 }
//				 else if(motor[SHOOT_LEFT].given_current < SHOOT_TORQUE_THRESHOLD && motor[SHOOT_RIGHT].given_current > -SHOOT_TORQUE_THRESHOLD && heat_cnt > 0)
//				 {
//				   heat_cnt--;
//				 }
				 else if(heat_cnt >= SHOOT_TIME_THRESHOLD)
				 {
					 heat_cnt = 0;
					 SHOOT.shoot_heat_state = SHOOT_DETECT_DEFINITE;
				 }
				 break;
				 
		case SHOOT_DETECT_DEFINITE:
				 if(mode.shoot_state == SHOOT_CLOSE)
					 SHOOT.shoot_heat_state = SHOOT_DETECT_OFF;
				 else
				 {
//			   SHOOT.real_shoot_num += 1;
			     SHOOT.real_shoot_heat += 10;
		       SHOOT.shoot_heat_state = SHOOT_DETECT_READY;
				 }
	       break;	
	}
	
//	SHOOT.real_shoot_heat -= SHOOT.shoot_barrel_heat_cool*task_time_delta.shoot_delta;
	if(SHOOT.real_shoot_heat <= 0)
		SHOOT.real_shoot_heat = 0;
}

