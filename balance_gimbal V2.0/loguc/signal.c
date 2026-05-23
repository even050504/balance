#include "main.h"
#include "stdio.h"
#include "signal.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "mode.h"
#include "SuperCAP.h"
#include "tim.h"//htim1
#include "CAN_transmit.h"
#include "head.h"
#include "chassis.h"
#include "shoot.h"
#include "pill.h"
#include "config.h"



void Signal_Yaw(void);
void Signal_chassis(void);
void Signal_turn(void);
void Signal_Pitch(void);
void Signal_Capacitance(void);
int fputc(int ch,FILE *f);

int aaa=0;
int acd=0;

void Signal(void const * argument)
{
  /* USER CODE BEGIN XingHao */
  /* Infinite loop */
  for(;;)
  {
	aaa=1;
	#ifdef CHASSIS
		Signal_chassis();
	#endif
	#ifdef GIMBAL
		Signal_Yaw();
		Signal_Pitch();
	#endif
	#ifdef SHOOT
		Signal_turn();
	#endif
	Signal_Capacitance();

    osDelay(2);
  }
  /* USER CODE END XingHao */
}


/*yawÖá*/
void Signal_Yaw(void)
{
	
	if(mode.chassis==invariant){
		set_motor_current(can1_1FF,0 ,0 ,0 ,0 );
		HAL_Delay(1);

	}
	if(mode.chassis!=invariant){
		set_motor_current(can1_1FF,yaw_motor.motor_tar.set_current,0,0,0);
		HAL_Delay(1);
	}
}

/*µ×ÅÌ*/
void Signal_chassis(void)
{
	if(mode.chassis==invariant){
		set_motor_current(can1_200,0,0,0,0);//µ×ÅÌ
		HAL_Delay(1);
	}
	if(mode.chassis!=invariant){
		set_motor_current(can1_200,
		chassis_motor[0].motor_tar.sp_tar, 
	                                 chassis_motor[1].motor_tar.sp_tar,
	                                chassis_motor[2].motor_tar.sp_tar,
	                               chassis_motor[3].motor_tar.sp_tar );
		
		HAL_Delay(1);
	}
}

/*Ä¦²ÁÂÖ¼°²¦µ¯ÅÌ*/
void Signal_turn(void)
{
	if(shoot_ff==0){//mode.chassis==invariant&&
		set_motor_current(can2_200 ,0,0,0,0);
	}
	if(shoot_ff==1){//mode.chassis!=invariant&&mode.shoot==s
			set_motor_current(can2_200,shoot_motor[0].motor_tar.set_current, 
	                                   shoot_motor[1].motor_tar.set_current,
	                                  trig_motor.motor_tar.set_current ,0 );
//		set_motor_current(can2_200,0, 
//						   0,
//						  trig_motor.motor_tar.set_current ,0 );
	}
	
	
	HAL_Delay(1);
}


/*pitchÖá*/
void Signal_Pitch(void)
{
	if(mode.chassis==invariant){
		dm_motor_Ctrl(dm_pitch,0,0,0,0,0);//pitchÖá
		HAL_Delay(1);
	}
	if(mode.chassis!=invariant){
		dm_motor_Ctrl(dm_pitch, 0, 0, 0, 0, pitch_motor.Torque_SET);
		HAL_Delay(1);
	}
}

/*³¬¼¶µçÈÝ*/
void Signal_Capacitance(void)
{
	Send_SupPower(&hcan1,0xC6);  // ÆÕÍ¨µçÈÝÄ£Ê½
	HAL_Delay(1);
}



//void Printf_Task(void const * argument)
//{

//	for(;;)
//	{
//		acd=1;
////		//yaw
////		printf("%f,%f\n",(float)INS.YawTotalAngle,(float)Gimbal.Yaw_tar);
////		//pitch
////		printf("%f,%f\n",(float)INS.Roll,(float)Gimbal.Pitch_tar);
////		printf("%f\n",(float)turn1);
////		//²¦µ¯ÅÌ
////		printf("%f,%f,%f,%f\n",(float)turn1/1000,(float)trig_motor.motor_measure.total_ecd/1000,(float)trig_motor.motor_tar.set_current,(float)trig_motor.motor_measure.speed_rpm);
////		//¸úËæ
////		printf("%f,%f\n",(float)car_actFLAG.yaw_diff,(float)0.0f);
////		//Á¬·¢
////		printf("%f,%f,%f\n",(float)-MOTOR_1GPS_SPEED*CONTIN_FREQ_10/1000,(float)trig_motor.motor_measure.speed_rpm/1000,(float)trig_motor.motor_tar.set_current);
////		//Ä¦²ÁÂÖ
////		printf("%d,%d\n",-shoot_motor[0].motor_measure.speed_rpm,shoot_motor[1].motor_measure.speed_rpm);
////		//µ¯ËÙ
////		printf("%f\n",(float)shoot_data.initial_speed);
//		//yaw
//		printf("%f,%f\n",(float)power_heat_data.chassis_power,(float)SuperCAP.C_Vol);
//		osDelay(5);
//	}
//}

