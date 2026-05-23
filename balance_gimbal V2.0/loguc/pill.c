#include "main.h"
#include <stdlib.h> 
#include "pill.h"
#include "shoot.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "mode.h"
#include "signal.h"
#include "referee.h"
#include "config.h"
#include "Nautilus_Vision.h"


	int flag=0;
	int flag_turn1=0;
	int flag_turn2=0;
	int sign1=0;
	float flag_retreat1=0;
	
	
	float flag_retreat=0;//0为不卡弹，1为回转，2为禁止转动
	float tire_retreat=0;//卡弹时间累积
	float tire_retreat_current=0;
	
	double  turn=0;
	double  turn1=0;
	double  turn2=0;
	double  turn3=0;
	double  turn_lost=0;
	double  turn1_lost=0;
	
	pid_struct_t pid_TRIG_Sin_Speed;  //拨弹轮PID速度结构体
	pid_struct_t pid_TRIG_Sin_Angle;  //拨弹轮PID角度结构体
	pid_struct_t pid_TRIG_Con_Speed;  //拨弹轮PID位置闭环速度结构体
	pid_filter_def turn_record;
	
void Pill(void const * argument);
void Pill_Init(void);
void Pellet_stir(void);
void Shoot_heat(void);
void Pill_ASSIGN(void);
void Pill_retreat(void);
void  PID_filter_init(pid_filter_def *record);
float  PID_filter(pid_filter_def *record, float ref);
void AUTO_FREQnum(void);




void Pill(void const * argument)
{
  /* USER CODE BEGIN Pill */
	Pill_Init();
  /* Infinite loop */
  for(;;)
  {
	  Pellet_stir();
	  Pill_ASSIGN();
	  
	  
    osDelay(1);
  }
  /* USER CODE END Pill */
}

//拨弹盘初始化
void Pill_Init(void)
{
	pid_init( &pid_TRIG_Sin_Angle ,PID_PILL_ODD_ANGLE_KP, PID_PILL_ODD_ANGLE_KI, PID_PILL_ODD_ANGLE_KD, PID_PILL_ODD_ANGLE_IMAX, PID_PILL_ODD_ANGLE_MAX );//0.1
	pid_init( &pid_TRIG_Sin_Speed ,PID_PILL_ODD_SPEED_KP, PID_PILL_ODD_SPEED_KI, PID_PILL_ODD_SPEED_KD, PID_PILL_ODD_SPEED_IMAX , PID_PILL_ODD_SPEED_MAX ); //4
	pid_init( &pid_TRIG_Con_Speed ,PID_PILL_CON_SPEED_KP, PID_PILL_CON_SPEED_KI, PID_PILL_CON_SPEED_KD, PID_PILL_CON_SPEED_IMAX, PID_PILL_CON_SPEED_MAX );//13000
	PID_filter_init(&turn_record);
	tire_retreat_current=0;
}


//拨弹盘控制
void Pellet_stir(void)
{
	turn=trig_motor.motor_measure.total_ecd;
	Pill_retreat();
		//单发控制
		if((mode.pill==odd&&flag_turn1==0)||(mode.shoot==start_s&&mode.vision_switch==start&&(Rx_Vision_Message.Vision_Flag_Fire==YES||rc_ctrl.mouse.press_l==1)))
		{
			turn1_lost=turn; 
			turn1=turn-SINGLE_ANGLE;
			flag_turn1=1;
		}else if(mode.pill==stop&&flag_turn1==1){
			if(turn1-turn>=-50||turn1-turn<=50) flag_turn1=0;
		}
			
		//连发控制
		if(mode.pill ==continuous) 
		{
			if(rc_ctrl.keyboard.flag_B==1){
				turn2= -MOTOR_1GPS_SPEED*CONTIN_FREQ_20;// CONTIN_FREQ_30 *
			}else {
				turn2= -MOTOR_1GPS_SPEED*CONTIN_FREQ_10;// CONTIN_FREQ_30 *
			}
			flag_turn1=0;
			turn1=turn;
		}
		AUTO_FREQnum();
		Shoot_heat();
		//结构清零
		if(flag_turn1==0) PID_filter_init(&turn_record);
			
}	

//热量射速限制
void Shoot_heat(void)
{
	int heat_limit=robot_status.shooter_barrel_heat_limit;
	int heat=power_heat_data.shooter_17mm_1_barrel_heat;
	
	if(robot_status.shooter_barrel_cooling_value<65){
		if(heat_limit-heat<28) {
//			turn2=-MOTOR_1GPS_SPEED*CONTIN_FREQ_01;
//		}else if(heat_limit-heat<=15){
			turn2=-MOTOR_1GPS_SPEED*CONTIN_FREQ_00;
		}
	}else if(robot_status.shooter_barrel_cooling_value>=65){
		if(heat_limit-heat<20&&heat_limit-heat>10) {
			turn2=-MOTOR_1GPS_SPEED*CONTIN_FREQ_01;
		}else if(heat_limit-heat<=10){
			turn2=-MOTOR_1GPS_SPEED*CONTIN_FREQ_00;
		}
	}
	
	if(heat_limit-heat<=15) turn1=turn;
}



//拨弹盘计算
void Pill_ASSIGN(void)
{
	
	if ( mode.pill !=continuous)
	{
//		trig_motor.motor_tar.set_current =pid_calc(&pid_TRIG_Sin_Angle ,trig_motor.motor_measure.total_ecd ,-37000 );
		pid_calc(&pid_TRIG_Sin_Angle ,trig_motor.motor_measure.total_ecd ,turn1 );
		trig_motor.motor_tar.set_current =pid_calc(&pid_TRIG_Sin_Speed ,trig_motor.motor_measure.speed_rpm ,pid_TRIG_Sin_Angle.output );
//		trig_motor.motor_tar.set_current =PID_filter(&turn_record, trig_motor.motor_tar.set_current);
	}else if ( mode.pill ==continuous )
	{
		trig_motor.motor_tar.set_current = pid_calc(&pid_TRIG_Con_Speed,trig_motor.motor_measure.speed_rpm*10 ,turn2*10 );
	}
	if(tire_retreat_current>200) 
		trig_motor.motor_tar.set_current=0;

}


//视觉自动射击
void AUTO_FREQnum(void)
{
//	float shootFreq;//射频
	
	//视觉模式，自动开火的时候把射频提高到最高的20
	if(mode.shoot==start_s&&mode.vision_switch==start&&(Rx_Vision_Message.Vision_Flag_Fire==YES||rc_ctrl.mouse.press_l==1))
	{
		if( mode.vision == 2)//小能量机关
		{
			turn2=-MOTOR_1GPS_SPEED*CONTIN_FREQ_02;
		}
		else if(mode.vision == 1)//装甲板
		{
			turn2=-MOTOR_1GPS_SPEED*CONTIN_FREQ_15;
		}
	}
	
//	return shootFreq;
}



//卡弹控制
void Pill_retreat(void)
{
	//&&(trig_motor.motor_measure.feedback_current>9000||trig_motor.motor_measure.feedback_current<-9000)
	//单发卡弹
//	if(flag_turn1==1&&mode.pill==stop){
//		if(turn1_lost-turn1>SINGLE_ANGLE||turn1_lost-turn1<-SINGLE_ANGLE) tire_retreat++;
//			if(tire_retreat>200&&flag_retreat==0) {
//				flag_retreat=1;
//				tire_retreat=0;	
//				flag=1;
//			}else if(tire_retreat>200&&flag_retreat==1) {
//				flag_retreat=2;
//				tire_retreat=0;
//			}
//		
//	}else if(mode.pill ==continuous){
//		if(trig_motor.motor_measure.speed_rpm==0) tire_retreat++;
//			if(tire_retreat>200&&flag_retreat==0) {
//				flag_retreat=1;
//				tire_retreat=0;
//			}else if(tire_retreat>200&&flag_retreat==1) {
//				flag_retreat=2;
//				tire_retreat=0;
//			}
//	}
//	if(mode.shoot==stop){	flag_retreat=0;	tire_retreat=0;	}




//		if(abs(trig_motor.motor_measure.speed_rpm) <= 50 && abs(trig_motor.motor_tar.set_current) > 10000)//如果转速低而输出电流大的情况则判断为卡弹
		if((trig_motor.motor_measure.speed_rpm <= 50&&trig_motor.motor_measure.speed_rpm >= -50) && (trig_motor.motor_tar.set_current > 10000||trig_motor.motor_tar.set_current < -10000))//如果转速低而输出电流大的情况则判断为卡弹
				tire_retreat_current++;
		else {
			tire_retreat_current--;
			if(tire_retreat_current<=0) tire_retreat_current=0;
		}
		
		if(tire_retreat_current>200) {
			turn1=turn;
			turn2=0;
		}
		if(mode.shoot==close_s) {
			tire_retreat_current=0;
			turn1=turn;
			turn2=0;
		}
		
		
//			else {tire_retreat_current--;}
//				if(tire_retreat_current>200) {
//					mode.pill =continuous;
//					turn2= MOTOR_1GPS_SPEED*CONTIN_FREQ_20;
//					if(tire_retreat_current>=500) {
//						tire_retreat_current=500;
//						turn2=0;
//					}
//			}
}



