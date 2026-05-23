#include "main.h"
#include "head.h"
#include "cmsis_os.h"
#include "kalman.h"
#include "CAN_receive.h"
#include "INS_task.h"
#include "signal.h"
#include "Nautilus_Vision.h"
#include "controller.h"
#include "chassis.h"
#include "config.h"
#include "ADRC_core.h"
#include "ADRC_user.h"


Gimbal_t Gimbal;
//DM_motor_measure_t pitch_motor;
int flag_change = 1;
bool tunnel;
float Vx,Vy,Vx1,Vy1=0;
float  g,s=0;



void Head(void const * argument);
void Head_Initialize(void);
void Head_ASSIGN(void);
void tunnel_tar_set(void);
void Gimbal_turn_control(void);
void Judge_IF_GIMBAL_TURN(void);
void Gimbal_current_calc(void);
void Gimbal_tar_set(void);



pid_struct_t pid_gimbal_Pitch_angle; 	//Pitch轴云台角度PID结构体
pid_struct_t pid_gimbal_Pitch_speed; 	//Pitch轴云台速度PID结构体
pid_struct_t pid_gimbal_Yaw_angle; 		//Yaw轴云台角度PID结构体
pid_struct_t pid_gimbal_Yaw_speed; 		//Yaw轴云台速度PID结构体

extKalman_t vision_yaw;

feedforward_control_t vision_yaw_angle_ff;
feedforward_control_t vision_pit_angle_f;
feedforward_control_t vision_yaw_speed_ff;
feedforward_control_t vision_pit_speed_f;



ADRC_t my_adrc;
static float a[11] = {ADRC_r,
											ADRC_h,
											ADRC_b,
											ADRC_delta,
											ADRC_belta01,
											ADRC_belta02,
											ADRC_belta03,
											ADRC_alpha1,
											ADRC_alpha2,
											ADRC_belta1,
											ADRC_belta2};
int16_t my_set;	
int16_t delta;

void Head(void const * argument)
{
  
	
		Head_Initialize();
	for(;;)
	{
		Head_ASSIGN();
		Gimbal_tar_set();
		Gimbal_current_calc();

		osDelay(1);
	}
 }

/*云台初始化*/
void Head_Initialize(void)
{
	pid_init( &pid_gimbal_Pitch_angle ,PID_GIMBAL_PITCH_ANGLE_KP, PID_GIMBAL_PITCH_ANGLE_KI, PID_GIMBAL_PITCH_ANGLE_KD, PID_GIMBAL_PITCH_ANGLE_IMAX, PID_GIMBAL_PITCH_ANGLE_MAX );   //
	pid_init( &pid_gimbal_Pitch_speed ,PID_GIMBAL_PITCH_SPEED_KP, PID_GIMBAL_PITCH_SPEED_KI, PID_GIMBAL_PITCH_SPEED_KD, PID_GIMBAL_PITCH_SPEED_IMAX, PID_GIMBAL_PITCH_SPEED_MAX );  //
	
	pid_init( &pid_gimbal_Yaw_angle ,PID_GIMBAL_YAW_ANGLE_KP, PID_GIMBAL_YAW_ANGLE_KI, PID_GIMBAL_YAW_ANGLE_KD, PID_GIMBAL_YAW_ANGLE_IMAX, PID_GIMBAL_YAW_ANGLE_MAX );  //2 ,0 , 0  ,10 ,10000
	pid_init( &pid_gimbal_Yaw_speed ,PID_GIMBAL_YAW_SPEED_KP, PID_GIMBAL_YAW_SPEED_KI, PID_GIMBAL_YAW_SPEED_KD, PID_GIMBAL_YAW_SPEED_IMAX, PID_GIMBAL_YAW_SPEED_MAX );    //1480	,0 ,0 ,3000 ,30000
	
	Vision_PID_Init();//视觉控制时的PID初始化
	feedforward_control_init(&vision_pit_angle_f,PITCH_FOLLOW_ALPHA,PITCH_FOLLOW_BELTA,PITCH_FOLLOW_OUTMAX);    //2
    feedforward_control_init(&vision_yaw_angle_ff,YAW_FOLLOW_ALPHA,YAW_FOLLOW_BELTA,YAW_FOLLOW_OUTMAX);   //5
	
	feedforward_control_init(&vision_pit_speed_f,PITCH_FOLLOW_ALPHA,PITCH_FOLLOW_BELTA,PITCH_FOLLOW_OUTMAX);
    feedforward_control_init(&vision_yaw_speed_ff,YAW_FOLLOW_ALPHA,YAW_FOLLOW_BELTA,YAW_FOLLOW_OUTMAX); 
	
	ADRC_init(&my_adrc,a);//adrc初始化
}



extKalman_t mouse;
/*数据赋值*/
void Head_ASSIGN(void){
	
	if(mode.controls==controller){
		Vx =  rc_ctrl.rc.ch2 * 0.2f;
		Vy =  rc_ctrl.rc.ch3 * 0.2f;
	}else if(mode.controls==keyboart){
		KalmanCreate(&mouse,1.0f,0.1f);
	//鼠标
	Vx1 = rc_ctrl.mouse.vx * 0.8;
	Vy1 = rc_ctrl.mouse.vy * 1.0;
		
	if( Vx1 >= mouse_limit ) //限速
	{
		Vx1 = mouse_limit;
	}
	else if( Vx1 <= (-mouse_limit) )
	{
		Vx1 = -mouse_limit;
	}
	if( Vy1 >= mouse_limit ) //限速
	{
		Vy1 = mouse_limit;
	}
	else if( Vy1 <= (-mouse_limit) )
	{ 
		Vy1 = -mouse_limit;
	}
			
  Vx1 = KalmanFilter(&mouse,Vx1);
  Vy1 = KalmanFilter(&mouse,Vy1);
	Vx =  Vx1;
	Vy =  -Vy1;
	}
	
}


int zzz=0;

/*无视觉赋值*/
void Gimbal_no_vision_obj_set(short CH_Yaw, short CH_Pitch)
{

	  Gimbal.Yaw_tar += CH_Yaw * 0.0025f;

	  if(Report_IF_Gimbal_work() == false)//Report_IF_Gimbal_work() == false
	  {
		  flag_change = 1;
			Gimbal.Pitch_tar = INS.Roll;
	  }
    if(flag_change == 1 && mode.chassis!=invariant)
	  { //让pitch轴电机缓慢转至中间零点，防止初始化时电流过大卡死电机
			if(Gimbal.Pitch_tar - INS.Roll < 0.1f || Gimbal.Pitch_tar - INS.Roll > -0.1f)
			{
				if(INS.Roll < -3.0f){
					Gimbal.Pitch_tar = INS.Roll + 4.0f;
				}else if(INS.Roll > 3.0f){
					Gimbal.Pitch_tar = INS.Roll - 4.0f;
				}else if(INS.Roll <= 3.0f||INS.Roll >= -3.0f)
				{
					Gimbal.Pitch_tar = 0.0f;
				}
			zzz++;
			}
			if(INS.Roll < 3.0f && INS.Roll > -3.0f)  flag_change = 0; 
	  }else{	
		  if(mode.tunnel_flag == up)
		  {  
				Gimbal.Pitch_tar -= CH_Pitch*0.0025f;
				Gimbal.Pitch_tar = (Gimbal.Pitch_tar > (30.0f) ? 30.0f : Gimbal.Pitch_tar);
				Gimbal.Pitch_tar = (Gimbal.Pitch_tar < (-22.0f) ? -22.0f : Gimbal.Pitch_tar);	
			tunnel = 1;
		  }
		  else if(mode.tunnel_flag == down)
		  {
			tunnel_tar_set();
		  }
    }
	
	  if(pitch_motor.T_Rotor > 60)
	  {
		  Gimbal.Pitch_tar = INS.Roll;
	  }
  

}

/**
 * @brief 过洞目标值设置
 * @param 
 */
void tunnel_tar_set(void)
{
  if(tunnel == 1)
  {
    if(Gimbal.Pitch_tar - INS.Roll < 0.1f || Gimbal.Pitch_tar - INS.Roll > -0.1f)
    {
      if(INS.Roll < 0)
      {
        Gimbal.Pitch_tar = INS.Roll + 4.0f;
      }
      else
      {
        Gimbal.Pitch_tar = INS.Roll - 4.0f;
      }
      if(INS.Roll < 0.5f && INS.Roll > -0.5f)
      {
        tunnel = 0; 
      }
    }
  }
  else
  {
    Gimbal.Pitch_tar = 0;
  }
} 




/**
 * @brief 云台目标值设置
 * @param 
 */
uint8_t LAST_VisionMode;
void Gimbal_tar_set(void)  
{
  if(mode.chassis != invariant)
	{
		if(LAST_VisionMode != mode.vision)
		{
			Rx_Vision_Message.Vision_Flag_Fire = 0;
			Rx_Vision_Message.Vision_Flag_Found = 0;
			Rx_Vision_Message.Vision_Pitch_Angle = 0;
			Rx_Vision_Message.Vision_Yaw_Angle = 0;
			Rx_Vision_Message.Pitch_add = 0;
			Rx_Vision_Message.Yaw_add = 0;
		}
		if(mode.vision_switch==1&& Rx_Vision_Message.Vision_Flag_Found==1){
			  if( mode.vision ==1 )//进入视觉模式
			  { 
					Vision_Shoot();

			  }
			  else if(mode.vision==2 )//进入视觉模式
			  { 
				  Vision_Shoot();
			  }
			  else if(mode.vision==3  && Rx_Vision_Message.Vision_Flag_BIGok==1)//拟合完毕进入大符模式
			  { 
				  Vision_Shoot();
			  }
		 }
			else
		  {
			  Gimbal_turn_control();//掉头控制，自瞄的时候不能用
			  Gimbal_no_vision_obj_set(-Vx, Vy);
		  }
	}
	else
	{
		 flag_change = 1;
		Gimbal.Pitch_tar = INS.Roll;
		Gimbal.Yaw_tar = INS.YawTotalAngle;
	}
}

/**
 * @brief 掉头控制
 * @param 
 */
void Gimbal_turn_control(void)
{
	//根据特殊状态反推云台状态指令
	
//System.car_actFLAG.Last_IF_TURN_ROUND = System.car_actFLAG.IF_TURN_ROUND;//记录上一次的
	
	//判断是否需要执行掉头
	if(car_actFLAG.IF_TURN_ROUND!=car_actFLAG.Last_IF_TURN_ROUND)
	{
		if( INS.Yaw<=180 && INS.Yaw>=0 )
		{
			Gimbal.Yaw_tar = Gimbal.Yaw_tar-180;
		}
		else 
		{
			Gimbal.Yaw_tar = Gimbal.Yaw_tar+180;
		}
		Prev_GIMBAL_TURN_OVER = 0;//取消上一次调转完成的标志位，在下面判断函数中会进行是否到位的判断
	}
	car_actFLAG.Last_IF_TURN_ROUND = car_actFLAG.IF_TURN_ROUND;//记录上一次的
	//判断是否调转到位，到位则发送指令让底盘开启底盘跟随
	Judge_IF_GIMBAL_TURN();
}

/**
 * @brief 切换掉头模式的GIMBAL是否到达目标值附近
 * @param 到达目标值附近再开启跟随速度
 */
bool Prev_GIMBAL_TURN_OVER;//上一次是否完成,在进行切换时要将这个进行置0，等于1时表示云台完成掉头
void Judge_IF_GIMBAL_TURN(void)
{
	if(Prev_GIMBAL_TURN_OVER==0)//上一次未完成则进入判断,在掉头控制函数中将Prev_GIMBAL_TURN_OVER这个标志位置零
	{
		if( fabs(Gimbal.Yaw_tar-INS.YawTotalAngle)<=TURN_Safe_Angle)//目标值与yaw实际值之差小于这个值则判断为完成
		{
			Gimbal.IF_GIMBAL_TURN_OVER = true;
		}
		else
		{
			Gimbal.IF_GIMBAL_TURN_OVER = false;
		}
		Prev_GIMBAL_TURN_OVER = Gimbal.IF_GIMBAL_TURN_OVER;//切换之后，GIMBAL完成掉头，此值进行赋值
	}	
	if(Prev_GIMBAL_TURN_OVER&&Gimbal.IF_GIMBAL_TURN_OVER)//云台旋转到位则开启跟随
	{
		car_actFLAG.Resolve_FOLLOW_Alowd = true;
	}
	else 
	{
		car_actFLAG.Resolve_FOLLOW_Alowd = false;
	}
}


/**
 * @brief 云台pid计算
 * @param 
 */
int n=0;
void Gimbal_current_calc(void)  
{
	if( mode.vision==armour && mode.vision_switch==start&&Rx_Vision_Message.Vision_Flag_Found==1)//进入视觉模式
	{ 		
		//装甲板自瞄yawPID计算
		Gimbal.YAW_motor_speed_ref = pid_calc(&Vision_Yaw_Angle_PID, INS.YawTotalAngle, Gimbal.Yaw_tar );
		yaw_motor.motor_tar.set_current = pid_calc(&Vision_Yaw_Speed_PID, INS.Gyro[2]*10, Gimbal.YAW_motor_speed_ref );  
		//装甲板自瞄pitchPID计算
		Gimbal.PITCH_motor_speed_ref = pid_calc(&Vision_Pitch_Angle_PID, INS.Roll , Gimbal.Pitch_tar );
		pitch_motor.Torque_SET = pid_calc(&Vision_Pitch_Speed_PID, -INS.Gyro[0], Gimbal.PITCH_motor_speed_ref );


	}
	else if(mode.vision==fan_min && mode.vision_switch==start&&Rx_Vision_Message.Vision_Flag_Found==1)//进入视觉模式
	{ 
		Gimbal.YAW_motor_speed_ref = pid_calc(&Vision_MECHANISM_Yaw_Angle_PID, INS.YawTotalAngle, Gimbal.Yaw_tar )+
											feedforward_control_calc(&vision_yaw_angle_ff,Gimbal.Yaw_tar);
		yaw_motor.motor_tar.set_current = pid_calc(&Vision_MECHANISM_Yaw_Speed_PID, INS.Gyro[2]*10, Gimbal.YAW_motor_speed_ref );  
		
		Gimbal.PITCH_motor_speed_ref = pid_calc(&Vision_MECHANISM_Pitch_Angle_PID, INS.Roll , Gimbal.Pitch_tar )+
											feedforward_control_calc(&vision_pit_angle_f,Gimbal.Pitch_tar);
		pitch_motor.Torque_SET = pid_calc(&Vision_MECHANISM_Pitch_Speed_PID,  -INS.Gyro[0], Gimbal.PITCH_motor_speed_ref );
	}
	else if(mode.vision==fan_max  && Rx_Vision_Message.Vision_Flag_BIGok==1 && Rx_Vision_Message.Vision_Flag_Found==1)//拟合完毕进入大符模式
	{ 
		Gimbal.YAW_motor_speed_ref = pid_calc(&Vision_MECHANISM_Yaw_Angle_PID, INS.YawTotalAngle, Gimbal.Yaw_tar );
											//feedforward_control_calc(&vision_yaw_angle_ff,Gimbal.Yaw_tar);
		yaw_motor.motor_tar.set_current = pid_calc(&Vision_MECHANISM_Yaw_Speed_PID, INS.Gyro[2]*10, Gimbal.YAW_motor_speed_ref );  
		
		Gimbal.PITCH_motor_speed_ref = pid_calc(&Vision_MECHANISM_Pitch_Angle_PID, INS.Roll , Gimbal.Pitch_tar );
											//feedforward_control_calc(&vision_pit_angle_f,Gimbal.Pitch_tar);
		pitch_motor.Torque_SET = pid_calc(&Vision_MECHANISM_Pitch_Speed_PID,  -INS.Gyro[0], Gimbal.PITCH_motor_speed_ref );
	}
	else
	{
		Gimbal.YAW_motor_speed_ref = pid_calc(&pid_gimbal_Yaw_angle, INS.YawTotalAngle, Gimbal.Yaw_tar );
		yaw_motor.motor_tar.set_current = pid_calc(&pid_gimbal_Yaw_speed, INS.Gyro[2]*10, Gimbal.YAW_motor_speed_ref );
//		+feedforward_control_calc(&vision_yaw_speed_ff,Gimbal.YAW_motor_speed_ref);

		Gimbal.PITCH_motor_speed_ref = pid_calc(&pid_gimbal_Pitch_angle, INS.Roll, Gimbal.Pitch_tar );
		pitch_motor.Torque_SET = pid_calc(&pid_gimbal_Pitch_speed, -INS.Gyro[0], Gimbal.PITCH_motor_speed_ref );
//		+feedforward_control_calc(&vision_yaw_speed_ff,Gimbal.YAW_motor_speed_ref);
		
//		pitch_motor.Torque_SET = pid_calc(&pid_gimbal_Pitch_speed, -INS.Gyro[0], 0.5 );
	}
}



//void Printf_Task(void const * argument)
//{

//	for(;;)
//	{
//		//云台
//		  printf("%f,%f\n",(float)INS.Roll,(float)Gimbal.Pitch_tar);
//		osDelay(5);
//	}
//}




/*视觉模式—装甲板模式-adrc计算过程*/
void Gimbal_ADRC(void)
{
	delta = Gimbal.YAW_motor_speed_ref-INS.Gyro[2]*10;
		
		my_adrc.rel = delta;
		yaw_motor.motor_tar.set_current = ADRC(&my_adrc, 0, my_adrc.rel);
		yaw_motor.motor_tar.set_current = (int16_t)yaw_motor.motor_tar.set_current;
		if(yaw_motor.motor_tar.set_current > 30000)
			yaw_motor.motor_tar.set_current = 30000;
		if(yaw_motor.motor_tar.set_current < -30000)
			yaw_motor.motor_tar.set_current = -30000;
}
