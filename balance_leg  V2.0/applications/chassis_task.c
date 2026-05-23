#include "chassis_task.h"
#include "cmsis_os.h"
#include "config.h"
#include "ins_task.h"
#include "can_receive.h"
#include "bsp_dwt.h"
#include "can_receive.h"
#include "mode_task.h"
#include "can_receive.h"
#include "arm_math.h"
#include "chassis_power_control.h"
#include "bsp_transmit.h"
#include "chassis_power_control.h"
#include "referee.h"

//上次的模式
float target_left_leg_length ,target_right_leg_length;
float predict_dt;
LEGParam left_leg,right_leg;
ChassisParam chassis;
chassis_tor_t chassis_tor;
chassis_Filter_Data_t chassis_Filter_Data;
pid_struct_t chassis_wz;
pid_struct_t diverge;
pid_struct_t pid_left_length,pid_right_length,pid_left_length_speed,pid_right_length_speed;
pid_struct_t pid_angle_roll,pid_speed_roll;
pid_struct_t pid_length_angle_roll,pid_length_speed_roll;
pid_struct_t restart_joint_angle_back_l,restart_joint_angle_front_l,//关节电机复位pid角度环
             restart_joint_angle_back_r,restart_joint_angle_front_r,
						 restart_joint_speed_back_l,restart_joint_speed_front_l,//关节电机复位pid速度环
             restart_joint_speed_back_r,restart_joint_speed_front_r;
feedforward_control_t chassis_forward;
extKalman_t kalman_left_leg_length_ddot,kalman_right_leg_length_ddot;
extKalman_t kalman_left_theta_w_dot, kalman_right_theta_w_dot;
extKalman_t kalman_left_height_v,kalman_right_height_v;
extKalman_t kalman_left_theta_w,kalman_right_theta_w;
extKalman_t kalman_left_leg_F,kalman_right_leg_F;
extKalman_t kalman_limit_v,kalman_limit_w;
extKalman_t kalman_motion_accel_x,kalman_motion_accel_z;
extKalman_t kalman_left_v,kalman_right_v;
extKalman_t kalman_left_F_yaw,kalman_right_F_yaw;
extKalman_t kalman_length_roll,kalman_length_roll_speed;

CHASSIS_PID_OUT_t CHASSIS_PID_OUT;								

Jacobi_t j_;//雅可比矩阵
uint32_t chassis_time = 0;
float chassis_delta;
float pid_front_diverge =0;
float front_m_l=0,front_m_r=0;
float front_roll=0;
void StartCHASSISTask(void const * argument)
{
  vTaskDelay(10);	
  chassis_init();
		
  for(;;)
  {
		chassis_delta = DWT_GetDeltaT(&chassis_time);
		predict_dt =  chassis_delta;
		
			chassis_power_control_xj();  //功率限制	
		chassis_Filter();
	  param_set();   //参数变量赋值		
		target_set();  //目标设置

		
		VMC_leg(&left_leg , &chassis);  // 将五连杆映射成单杆
		VMC_leg(&right_leg , &chassis);
		FN_spring(&left_leg);
		FN_spring(&right_leg);
		speed_slip_detect();    //打滑检测，估计机体速度

		LQRcalc();          //正常LQR
		
		//转向，roll，腿长pid
		chassis_pid();
		
		//VMC印射为关节力矩T1，T2
	  VMC_joint_torque(&left_leg);
		VMC_joint_torque(&right_leg);
		
		//力矩和电机电流的转换
		motor_curr_tans();


    vTaskDelay(1);
  }
}



void chassis_init()
{
	chassis.chassis_flag.yaw_chassis_dirtection = 1;
	chassis.chassis_flag.if_gimbal_turn_over = 1;
	chassis.chassis_flag.if_gamble_syn = 0;////////////////////////////////////////////////////要改
	chassis.chassis_flag.if_stand = 0;
	chassis.chassis_flag.if_step_up = 0;
	chassis.chassis_flag.if_need_gimbal_weak = 0;
	chassis.top_direction = -1;
	chassis.chassis_flag.if_chassis_top_stop = 0;
	
	left_leg.target_theta_w =0;
	right_leg.target_theta_w =0;
	chassis.limit_chassis_v =0;
	chassis.chassis_flag.if_slipping = 0;
  chassis.chassis_v_cov = 50;
	chassis.chassis_v = 0;
	chassis.distance =0;
	chassis.target_chassis_v = 0;
	CHASSIS_PID_OUT.chassis_angle_out = 0;
	
	left_leg.leg_length_dot =0;
	left_leg.height_v =0;
	
  left_leg.target_leg_length = MIN_HEIGHT;
	right_leg.target_leg_length = MIN_HEIGHT;
	
	target_left_leg_length = MIN_HEIGHT;
	target_right_leg_length= MIN_HEIGHT;
	
	pid_init(&pid_left_length,PID_LEFT_LENGTH_ANGLE_KP,PID_LEFT_LENGTH_ANGLE_KI,PID_LEFT_LENGTH_ANGLE_KD,0,PID_LEFT_LENGTH_ANGLE_IMAX,PID_LEFT_LENGTH_ANGLE_MAX);//遥控器腿长pid
	pid_init(&pid_right_length,PID_RIGHT_LENGTH_ANGLE_KP,PID_RIGHT_LENGTH_ANGLE_KI,PID_RIGHT_LENGTH_ANGLE_KD,0,PID_RIGHT_LENGTH_ANGLE_IMAX,PID_RIGHT_LENGTH_ANGLE_MAX);//遥控器腿长pid
	
	pid_init(&pid_left_length_speed,PID_LEFT_LENGTH_SPEED_KP,PID_LEFT_LENGTH_SPEED_KI,PID_LEFT_LENGTH_SPEED_KD,0,PID_LEFT_LENGTH_SPEED_IMAX,PID_LEFT_LENGTH_SPEED_MAX);//遥控器腿长pid速度环
	pid_init(&pid_right_length_speed,PID_RIGHT_LENGTH_SPEED_KP,PID_RIGHT_LENGTH_SPEED_KI,PID_RIGHT_LENGTH_SPEED_KD,0,PID_RIGHT_LENGTH_SPEED_IMAX,PID_RIGHT_LENGTH_SPEED_MAX);//遥控器腿长pid速度环
	
	pid_init(&chassis_wz,10 ,0,0,0,0,10);//底盘跟随速度pid
	
	feedforward_control_init(&chassis_forward , CHASSIS_FOLLOW_ALPHA,CHASSIS_FOLLOW_BELTA,CHASSIS_FOLLOW_OUTMAX);
	
	pid_init(&diverge, PID_diverge_KP,PID_diverge_KI,PID_diverge_KD,0,PID_diverge_IMAX,PID_diverge_MAX);//底盘抗劈叉pid
	
	pid_init(&pid_angle_roll, PID_ROLL_ANGLE_KP,PID_ROLL_ANGLE_KI,PID_ROLL_ANGLE_KD,0,PID_ROLL_ANGLE_IMAX,PID_ROLL_ANGLE_MAX);//roll角度pid
  pid_init(&pid_speed_roll, PID_ROLL_SPEED_KP,PID_ROLL_SPEED_KI,PID_ROLL_SPEED_KD,0,PID_ROLL_SPEED_IMAX,PID_ROLL_SPEED_MAX);//roll速度pid
	
	pid_init(&pid_length_angle_roll, PID_LENGTH_ROLL_ANGLE_KP,PID_LENGTH_ROLL_ANGLE_KI,PID_LENGTH_ROLL_ANGLE_KD,0,PID_LENGTH_ROLL_ANGLE_IMAX,PID_LENGTH_ROLL_ANGLE_MAX);//roll腿长角度pid
  pid_init(&pid_length_speed_roll, PID_LENGTH_ROLL_SPEED_KP,PID_LENGTH_ROLL_SPEED_KI,PID_LENGTH_ROLL_SPEED_KD,0,PID_LENGTH_ROLL_SPEED_IMAX,PID_LENGTH_ROLL_SPEED_MAX);//roll腿长速度pid
	
	pid_init(&restart_joint_angle_back_l,  PID_LEG_RESET_ANGLE_KP,PID_LEG_RESET_ANGLE_KI,PID_LEG_RESET_ANGLE_KD,PID_LEG_RESET_ANGLE_IMAX,0,PID_LEG_RESET_ANGLE_MAX);//关节电机复位pid角度环
	pid_init(&restart_joint_angle_front_l, PID_LEG_RESET_ANGLE_KP,PID_LEG_RESET_ANGLE_KI,PID_LEG_RESET_ANGLE_KD,PID_LEG_RESET_ANGLE_IMAX,0,PID_LEG_RESET_ANGLE_MAX);
	pid_init(&restart_joint_angle_back_r,  PID_LEG_RESET_ANGLE_KP,PID_LEG_RESET_ANGLE_KI,PID_LEG_RESET_ANGLE_KD,PID_LEG_RESET_ANGLE_IMAX,0,PID_LEG_RESET_ANGLE_MAX);
	pid_init(&restart_joint_angle_front_r, PID_LEG_RESET_ANGLE_KP,PID_LEG_RESET_ANGLE_KI,PID_LEG_RESET_ANGLE_KD,PID_LEG_RESET_ANGLE_IMAX,0,PID_LEG_RESET_ANGLE_MAX);
	
	pid_init(&restart_joint_speed_back_l,  PID_LEG_RESET_SPEED_KP,PID_LEG_RESET_SPEED_KI,PID_LEG_RESET_SPEED_KD,PID_LEG_RESET_SPEED_IMAX,0,PID_LEG_RESET_SPEED_MAX);//关节电机复位pid速度环
	pid_init(&restart_joint_speed_front_l, PID_LEG_RESET_SPEED_KP,PID_LEG_RESET_SPEED_KI,PID_LEG_RESET_SPEED_KD,PID_LEG_RESET_SPEED_IMAX,0,PID_LEG_RESET_SPEED_MAX);
	pid_init(&restart_joint_speed_back_r,  PID_LEG_RESET_SPEED_KP,PID_LEG_RESET_SPEED_KI,PID_LEG_RESET_SPEED_KD,PID_LEG_RESET_SPEED_IMAX,0,PID_LEG_RESET_SPEED_MAX);
	pid_init(&restart_joint_speed_front_r, PID_LEG_RESET_SPEED_KP,PID_LEG_RESET_SPEED_KI,PID_LEG_RESET_SPEED_KD,PID_LEG_RESET_SPEED_IMAX,0,PID_LEG_RESET_SPEED_MAX);
	
	KalmanCreate(&kalman_left_leg_length_ddot , 0.1f, 150.0f);
	KalmanCreate(&kalman_right_leg_length_ddot , 0.1f, 150.0f);
	
	KalmanCreate(&kalman_left_height_v , 0.1f, 200.0f);
	KalmanCreate(&kalman_right_height_v , 0.1f, 200.0f);

	KalmanCreate(&kalman_left_height_v , 0.1f, 200.0f);
	KalmanCreate(&kalman_right_height_v , 0.1f, 200.0f);

	KalmanCreate(&kalman_left_theta_w , 0.1f, 100.0f);
	KalmanCreate(&kalman_right_theta_w , 0.1f, 100.0f);
	
	KalmanCreate(&kalman_left_theta_w_dot , 0.1f, 150.0f);
	KalmanCreate(&kalman_right_theta_w_dot , 0.1f, 150.0f);
	
	KalmanCreate(&kalman_left_leg_F , 0.1f, 150.0f);
	KalmanCreate(&kalman_right_leg_F , 0.1f, 150.0f);
	
	KalmanCreate(&kalman_limit_v , 0.01f, 300.0f);
	KalmanCreate(&kalman_limit_w , 0.005f, 500.0f);

	KalmanCreate(&kalman_motion_accel_x , 0.1f, 150.0f);
	KalmanCreate(&kalman_motion_accel_z , 0.1f, 150.0f);
	
	KalmanCreate(&kalman_left_v , 0.1f, 300.0f);
	KalmanCreate(&kalman_right_v , 0.1f, 300.0f);	
	
	KalmanCreate(&kalman_left_F_yaw , 0.02f, 200.0f);
	KalmanCreate(&kalman_right_F_yaw , 0.02f, 200.0f);	
	
	KalmanCreate(&kalman_length_roll , 0.02f, 200.0f);
	KalmanCreate(&kalman_length_roll_speed , 0.001f, 500.0f);
	
}
float a1=0,b1=0;
float chassis_left_F_yaw=0,chassis_right_F_yaw=0;
//pid计算
void chassis_pid()
{
static float L_F_air=0,L_F_ground=0,R_F_air=0,R_F_ground=0;
	
	//复位pid
	//角度环
	pid_calc(&restart_joint_angle_back_l,leg[left][joint_4].Angle,LEFT_JOINT_BACK_ANGLE);
	pid_calc(&restart_joint_angle_front_l,leg[left][joint_1].Angle,LEFT_JOINT_FRONT_ANGLE);
	pid_calc(&restart_joint_angle_back_r,leg[right][joint_4].Angle,RIGHT_JOINT_BACK_ANGLE);
	pid_calc(&restart_joint_angle_front_r,leg[right][joint_1].Angle,RIGHT_JOINT_FRONT_ANGLE);
	//速度环
	pid_calc(&restart_joint_speed_back_l,leg[left][joint_4].Velocity/0.01745f,0);
	pid_calc(&restart_joint_speed_front_l,leg[left][joint_1].Velocity/0.01745f,0);
	pid_calc(&restart_joint_speed_back_r,leg[right][joint_4].Velocity/0.01745f,0);
	pid_calc(&restart_joint_speed_front_r,leg[right][joint_1].Velocity/0.01745f,0);
	 
	//重力前馈
	front_m_l = ( M_BODY/2.0f )*9.8f/arm_cos_f32(left_leg.theta);
	front_m_r = ( M_BODY/2.0f )*9.8f/arm_cos_f32(right_leg.theta);
	front_m_l = limit_function(front_m_l,-M_BODY*9.8f,M_BODY*9.8f); 
	front_m_r = limit_function(front_m_r,-M_BODY*9.8f,M_BODY*9.8f); 
	
	//roll轴补偿pid
	                  pid_calc(&pid_angle_roll, chassis.roll, 0.0f);
	chassis.FN_Roll = pid_calc(&pid_speed_roll,chassis.roll_w, pid_angle_roll.output);
	
	//KalmanFilter(&kalman_length_roll_speed,chassis.roll_w), 0))
	//抗劈叉前馈
	pid_calc(&diverge,(right_leg.theta - left_leg.theta)/0.01745f,0);
	if(mode.chassis_state == CHASSIS_TOP || mode.chassis_state == CHASSIS_FOLLOW)
	{
//		left_leg.T_hip += -diverge.output ;    
//		right_leg.T_hip -= -diverge.output ;
	}

  //急转弯前馈
	left_leg.wheel_v = left_leg.body_v;// KalmanFilter(&kalman_left_v,left_leg.body_v);
	right_leg.wheel_v = right_leg.body_v;//KalmanFilter(&kalman_right_v,right_leg.body_v);
//	left_leg.wheel_v = -INS.Gyro[2]*(0.5f*WHEEL_DISTANCE) + chassis.chassis_v;
//	right_leg.wheel_v = INS.Gyro[2]*(0.5f*WHEEL_DISTANCE) + chassis.chassis_v;
	chassis.FN_yaw = (M_BODY + M_LEG*2 )*(left_leg.height + right_leg.height + WHEEL_DISTANCE)*(right_leg.wheel_v*right_leg.wheel_v - left_leg.wheel_v*left_leg.wheel_v)/(8*WHEEL_DISTANCE*WHEEL_DISTANCE);
//	chassis.FN_yaw = (M_BODY + M_LEG*2)*chassis.chassis_v*chassis.chassis_v*(left_leg.height+right_leg.height)*(right_leg.wheel_v - left_leg.wheel_v)/WHEEL_DISTANCE/WHEEL_DISTANCE/(left_leg.wheel_v + right_leg.wheel_v);
  
	chassis_left_F_yaw = KalmanFilter(&kalman_left_F_yaw,chassis.FN_yaw/arm_cos_f32(left_leg.theta));
	chassis_right_F_yaw = KalmanFilter(&kalman_right_F_yaw,chassis.FN_yaw/arm_cos_f32(right_leg.theta));
	

	//支持力设置	
	if( mode.chassis_state == CHASSIS_JUMP )
	{ 
		if(mode.chassis_jump_state == JUMP_READY)
		{
		  left_leg.F_leg =  pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0) - left_leg.spring_leg_F + front_m_l - chassis.FN_yaw/arm_cos_f32(left_leg.theta);
	    right_leg.F_leg = pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0) - right_leg.spring_leg_F + front_m_r + chassis.FN_yaw/arm_cos_f32(right_leg.theta);
		}
	  else if(mode.chassis_jump_state ==JUMP_START) //起跳
	  {
			if(chassis.chassis_flag.if_second_jump == 1)
			{
		    left_leg.F_leg =  JUMP_STRETCH_POWER - left_leg.spring_leg_F;///arm_cos_f32(left_leg.theta); 
		    right_leg.F_leg =  JUMP_STRETCH_POWER - right_leg.spring_leg_F;///arm_cos_f32(right_leg.theta);
			}
			else
			{
			  left_leg.F_leg =  JUMP_STRETCH_POWER_FIRST - left_leg.spring_leg_F;;///arm_cos_f32(left_leg.theta); 
		    right_leg.F_leg =  JUMP_STRETCH_POWER_FIRST - left_leg.spring_leg_F;;///arm_cos_f32(right_leg.theta);
			}
		 left_leg.F_leg = slope_limit( left_leg.measure_F,  left_leg.F_leg , 90); 
		 right_leg.F_leg = slope_limit( right_leg.measure_F, right_leg.F_leg  , 90); 		 
	  }
	  else if(mode.chassis_jump_state ==JUMP_FLY || mode.chassis_jump_state ==JUMP_STAY) //空中缩腿
	  {
 
	    left_leg.F_leg =  pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length) + limit_function(pid_calc(&pid_left_length_speed, left_leg.height_v, 0),-40,40) - left_leg.spring_leg_F;
	    right_leg.F_leg =  pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length) + limit_function(pid_calc(&pid_right_length_speed, right_leg.height_v, 0),-40,40) - right_leg.spring_leg_F;
			left_leg.F_leg = slope_limit( left_leg.measure_F,  left_leg.F_leg , 100);
		  right_leg.F_leg = slope_limit( right_leg.measure_F, right_leg.F_leg  , 100); 	
	  }
	  else if(mode.chassis_jump_state == JUMP_OUT)
	  {
	  	left_leg.F_leg =  0;//pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0) - LEG_SPRING + front_m_l - chassis.FN_yaw/arm_cos_f32(left_leg.theta);
	    right_leg.F_leg = 0;//pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0) - LEG_SPRING + front_m_r + chassis.FN_yaw/arm_cos_f32(right_leg.theta);
	  }
	} 
	else if( mode.chassis_state   == CHASSIS_STAND )
	{	
		if(mode.chassis_stand_state == STAND_LEG_SHRINK)
		{
	    left_leg.F_leg =  pid_calc(&pid_left_length, left_leg.leg_length, left_leg.target_leg_length) + limit_function(pid_calc(&pid_left_length_speed, left_leg.leg_length_dot, 0),-40,40) - left_leg.spring_leg_F;
	    right_leg.F_leg =  pid_calc(&pid_right_length, right_leg.leg_length, right_leg.target_leg_length) + limit_function(pid_calc(&pid_right_length_speed, right_leg.leg_length_dot, 0),-40,40) - right_leg.spring_leg_F;
		}
		else if(mode.chassis_stand_state == STAND_IF_SAFE)
		{
	    left_leg.F_leg =  limit_function(pid_calc(&pid_left_length, left_leg.leg_length, left_leg.target_leg_length) , -30 , 30);//+ pid_calc(&pid_left_length_speed, left_leg.leg_length_dot, 0) ;//- left_leg.spring_leg_F;
	    right_leg.F_leg = limit_function(pid_calc(&pid_right_length, right_leg.leg_length, right_leg.target_leg_length) ,-30 , 30);//+ pid_calc(&pid_right_length_speed, right_leg.leg_length_dot, 0);// - right_leg.spring_leg_F;
		}
		else
		{
		 	 left_leg.F_leg =  pid_calc(&pid_left_length, left_leg.leg_length, left_leg.target_leg_length) + pid_calc(&pid_left_length_speed, left_leg.leg_length_dot, 0) - left_leg.spring_leg_F;//FN_spring(&left_leg);
	     right_leg.F_leg =  pid_calc(&pid_right_length, right_leg.leg_length, right_leg.target_leg_length) + pid_calc(&pid_right_length_speed, right_leg.leg_length_dot, 0) - right_leg.spring_leg_F;//FN_spring(&right_leg);
		}
	}   
	else 
	{
//     if(if_off_groud(&left_leg) == 0 || if_off_groud(&right_leg) == 0)
//		 {
//		   left_leg.F_leg =  pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0) - left_leg.spring_leg_F + front_m_l - chassis_left_F_yaw + chassis.FN_Roll;	
//		   right_leg.F_leg = pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0) - right_leg.spring_leg_F + front_m_r + chassis_right_F_yaw - chassis.FN_Roll;
////		 	                  pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length);
////			 left_leg.F_leg = pid_calc(&pid_left_length_speed, left_leg.height_v, pid_left_length.output) - left_leg.spring_leg_F + front_m_l - chassis_left_F_yaw + chassis.FN_Roll;	
////		                    pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length);
////			 right_leg.F_leg =pid_calc(&pid_right_length_speed, right_leg.height_v, pid_right_length.output) - right_leg.spring_leg_F + front_m_r + chassis_right_F_yaw - chassis.FN_Roll;

//		 }
//		 else
//		 {
//		   left_leg.F_leg =  limit_function(pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0),-80,80) - left_leg.spring_leg_F + front_m_l*0.7f;	
//		   right_leg.F_leg = limit_function(pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0),-80,80) - right_leg.spring_leg_F +front_m_r*0.7f;
////		   left_leg.F_leg =  limit_function(pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length),-40,40) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0) - left_leg.spring_leg_F + front_m_l;	
////		   right_leg.F_leg = limit_function(pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length),-40,40) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0) - right_leg.spring_leg_F +front_m_r;

//		 }
		 
		 L_F_air = limit_function(pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length),-40,40) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0) - left_leg.spring_leg_F + front_m_l;	
	   L_F_ground = pid_calc(&pid_left_length, left_leg.height, left_leg.target_leg_length) + pid_calc(&pid_left_length_speed, left_leg.height_v, 0) - left_leg.spring_leg_F + front_m_l - chassis_left_F_yaw + chassis.FN_Roll;	
	   R_F_air = limit_function(pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length),-40,40) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0) - right_leg.spring_leg_F +front_m_r;
	   R_F_ground = pid_calc(&pid_right_length, right_leg.height, right_leg.target_leg_length) + pid_calc(&pid_right_length_speed, right_leg.height_v, 0) - right_leg.spring_leg_F + front_m_r + chassis_right_F_yaw - chassis.FN_Roll;
	   left_leg.F_leg = L_F_air * (1.0f - get_contact_weight(&left_leg)) + L_F_ground * get_contact_weight(&left_leg);
	   right_leg.F_leg = R_F_air * (1.0f - get_contact_weight(&right_leg)) + R_F_ground * get_contact_weight(&right_leg);	
	}
	   left_leg.F_leg = limit_function(left_leg.F_leg,-250,250); 
	   right_leg.F_leg = limit_function(right_leg.F_leg,-250,250); 
}

	 float limit_w = 0,limit_angle = 0;
void target_set() //目标值设置
{
 //转向限幅率
   float limit_W_rate = 0.15f/(left_leg.height+right_leg.height)*2.0f;
	if(mode.chassis_state == CHASSIS_WEAK)
	{
	  chassis.target_yaw = chassis.yaw;
		chassis.distance =0;
		chassis.target_chassis_v = 0; 
		chassis.limit_chassis_v = 0;
	  left_leg.target_leg_length = MIN_HEIGHT;
	  right_leg.target_leg_length = MIN_HEIGHT;
	
	  target_left_leg_length = MIN_HEIGHT;
	  target_right_leg_length= MIN_HEIGHT;
	}
	else if(mode.chassis_state != CHASSIS_WEAK )
	{		
	 if((mode.chassis_state == CHASSIS_FOLLOW || mode.chassis_state == CHASSIS_TOP || (mode.chassis_state == CHASSIS_JUMP && mode.chassis_jump_state == JUMP_READY)))	//底盘目标YAW角度设置 未离地
	 {
		 if(mode.chassis_state == CHASSIS_FOLLOW || (mode.chassis_state == CHASSIS_JUMP && mode.chassis_jump_state == JUMP_READY))
		 {
			 if((chassis.chassis_flag.if_gimbal_turn_over == 1) && (mode.vision_switch_state == VISION_CLOSE || mode.vision_switch_state == VISION_ARMOR || chassis.remote.rc_ctrl_key_b == 0))//未掉头
			 {
				 if((if_off_groud(&left_leg)==0 || if_off_groud(&right_leg)==0))
				 {
					 //转向角度目标值给定
				   chassis.target_yaw = chassis.target_angle*0.01745f+chassis.yaw;//chassis.yaw;
					 chassis.target_yaw_w =0;
					 
					 //转向角度目标值限制					 
					 if(fabs(chassis.chassis_v) <= 1.0f)
						 limit_angle = LIMIT_TARGET_OFF_Angle;
					 else	limit_angle = fabs(LIMIT_TARGET_Angle*limit_W_rate/chassis.chassis_v);
					 chassis.target_yaw = limit_function(chassis.target_angle*0.01745f, -limit_angle, limit_angle) + chassis.yaw; 
				 }
				 else
				 {
				   chassis.target_yaw = chassis.yaw;
					 chassis.target_yaw_w =0;
				 }
				 
				 if(chassis.chassis_flag.yaw_chassis_dirtection == 1)//底盘朝向判断目标速度正负
				 {
					 if(mode.controls_state == controller)
					 chassis.target_chassis_v = chassis.remote.rc_ctrl_ch2*RC_CHASSIS_V_ASSIGN_RATIO;  //底盘目标速度设置
					 else chassis.target_chassis_v = (USART_Rx_data.rc_ctrl_key_w - USART_Rx_data.rc_ctrl_key_s)*chassis_power_v();  //底盘目标速度设置					 
				 }
				 else
				 {
					 if(mode.controls_state == controller)
					 chassis.target_chassis_v = -chassis.remote.rc_ctrl_ch2*RC_CHASSIS_V_ASSIGN_RATIO; 
					 else chassis.target_chassis_v = -(USART_Rx_data.rc_ctrl_key_w - USART_Rx_data.rc_ctrl_key_s)*chassis_power_v();  
				 }
				 
				 if(chassis.chassis_flag.if_super_warning == 0)
				 chassis.p_limit_v = sqrt(powerlimit.set_power)/4.8f;
				 else chassis.p_limit_v = sqrt(powerlimit.set_power)/5.5f;
				 chassis.p_limit_v = KalmanFilter(&kalman_limit_v,chassis.p_limit_v);
//				 if(powerlimit.initial_total_power > powerlimit.set_power)
//				 {
					 chassis.target_chassis_v = limit_function(chassis.target_chassis_v,-chassis.p_limit_v,chassis.p_limit_v);
//				 }
					 chassis.limit_chassis_v = limit_add_speed(chassis.chassis_v,chassis.target_chassis_v);
			 }
			 else//掉头中 
			 { 
			   chassis.target_yaw = chassis.yaw;
		     chassis.target_yaw_w = 0;				 
			 }
		 }
		 else if(mode.chassis_state == CHASSIS_TOP && (if_off_groud(&left_leg)==0 || if_off_groud(&right_leg)==0))
		 {  				 	
			   //小陀螺行进
			   if(chassis.chassis_flag.yaw_chassis_dirtection == 1)//底盘朝向判断目标速度正负
				 {
					 if(mode.controls_state == controller)
					 chassis.target_chassis_v = chassis.remote.rc_ctrl_ch2*RC_CHASSIS_V_ASSIGN_RATIO/1.0f;  //底盘目标速度设置
					 else chassis.target_chassis_v = (USART_Rx_data.rc_ctrl_key_w - USART_Rx_data.rc_ctrl_key_s)*KEY_CHASSIS_V_ASSIGN_RATIO/1.0f;  //底盘目标速度设置
				 }
				 else
				 {
					 if(mode.controls_state == controller)
					 chassis.target_chassis_v = -chassis.remote.rc_ctrl_ch2*RC_CHASSIS_V_ASSIGN_RATIO/1.0f; 
					 else chassis.target_chassis_v = -(USART_Rx_data.rc_ctrl_key_w - USART_Rx_data.rc_ctrl_key_s)*KEY_CHASSIS_V_ASSIGN_RATIO/1.0f;  
				 }
				 //解算
				 if(chassis.top_direction==1)
				 chassis.target_chassis_v = chassis.target_chassis_v*arm_sin_f32(chassis.target_angle*0.01745f+CHASSIS_V_TOP_OFFSET*chassis.yaw_w);
				 else chassis.target_chassis_v = -chassis.target_chassis_v*arm_sin_f32(chassis.target_angle*0.01745f+CHASSIS_V_TOP_OFFSET*chassis.yaw_w);
				 chassis.limit_chassis_v = limit_add_speed(chassis.chassis_v,chassis.target_chassis_v)-0.25f*0.3f/(left_leg.height+right_leg.height);
				 
		   chassis.target_yaw = chassis.yaw;
			 if(chassis.chassis_flag.if_chassis_top_stop == 0)	
			  chassis.target_yaw_w = chassis_top_w()*chassis.top_direction;
			 else
			  chassis.target_yaw_w = TARGER_TOP_SLOW_SPEED*chassis.top_direction;
			 
			 chassis.target_yaw_w = limit_add_speed(chassis.yaw_w,chassis.target_yaw_w);	
			 
			 if(chassis.chassis_flag.if_super_warning == 0)
			 	chassis.p_limit_w = sqrt(powerlimit.set_power)/0.9f;
			 else chassis.p_limit_w = sqrt(powerlimit.set_power)/1.2f;
			 
				chassis.p_limit_w = KalmanFilter(&kalman_limit_w,chassis.p_limit_w);
			 
//			 if(powerlimit.initial_total_power > powerlimit.set_power)
//				 {
					 chassis.target_yaw_w = limit_function(chassis.target_yaw_w,-chassis.p_limit_w,chassis.p_limit_w);
//				 }

		   
//			 chassis.limit_chassis_v = -0.18f*0.3f/(left_leg.height+right_leg.height);
		 }
	 }		 
	 else //离地
	 {
		 chassis.target_yaw = chassis.yaw;
		 chassis.target_yaw_w = 0;
	 }
	 
//转向速度目标值限制 
	 if(fabs(chassis.chassis_v) <= 1.0f) 
		 limit_w = LIMIT_TARGET_OFF_W;
	 else limit_w = fabs(LIMIT_TARGET_W*limit_W_rate/chassis.chassis_v);
	 chassis.target_yaw_w = limit_function(chassis.target_yaw_w, -limit_w, limit_w);
	 

//腿长目标值设置		
	 if(mode.chassis_state == CHASSIS_JUMP && chassis.chassis_flag.if_jump == 1)  
	 {
		if(mode.chassis_jump_state == JUMP_READY)
		{
	   target_left_leg_length  = MIN_HEIGHT;
	   target_right_leg_length  = MIN_HEIGHT;
		}
		else if(mode.chassis_jump_state == JUMP_FLY)
		{
	   target_left_leg_length  = MIN_HEIGHT;
	   target_right_leg_length  = MIN_HEIGHT;
		}
		else if(mode.chassis_jump_state == JUMP_STAY)
		{
	   target_left_leg_length  = MIN_HEIGHT;
	   target_right_leg_length  = MIN_HEIGHT;
		}
		else if(mode.chassis_jump_state == JUMP_OUT)
		{
	   target_left_leg_length  = MEDIUM_HEIGHT;
	   target_right_leg_length  = MEDIUM_HEIGHT;
			if(USART_Rx_data.rc_ctrl_key_a == 1)
			{
			 target_left_leg_length  = MAX_HEIGHT - 0.07f;
			 target_right_leg_length  = MAX_HEIGHT - 0.07f;
			}
			else if(USART_Rx_data.rc_ctrl_key_shift == 1)
			{
			 target_left_leg_length  = MEDIUM_HEIGHT;
			 target_right_leg_length  = MEDIUM_HEIGHT;
			}
		}
		
			left_leg.target_leg_length = target_left_leg_length; 
	    right_leg.target_leg_length = target_right_leg_length; 
	 }
	 else if(mode.chassis_state == CHASSIS_STAND && chassis.chassis_flag.if_stand == 1)
	 {
		 if(mode.chassis_stand_state == STAND_IF_SAFE || mode.chassis_stand_state == STAND_LEG_WEAK )
		{
	   target_left_leg_length  = MAX_HEIGHT;
	   target_right_leg_length  = MAX_HEIGHT;
		}
		else if(mode.chassis_stand_state == STAND_GABLE_SYN)
		{
			if(chassis.chassis_flag.if_first_gimbal_syn == 1)
			{
		   target_left_leg_length  = left_leg.leg_length;
	     target_right_leg_length  = right_leg.leg_length;
			}
		}
		else if(mode.chassis_stand_state == STAND_LEG_SHRINK || mode.chassis_stand_state == STAND_LEG_RESET )
		{

	     target_left_leg_length  = MIN_HEIGHT;
	     target_right_leg_length  = MIN_HEIGHT;

		}
		else if(mode.chassis_stand_state == STAND_OUT)
		{
			if(USART_Rx_data.rc_ctrl_sr == 3)
			{
			  target_left_leg_length  = MEDIUM_HEIGHT;
	      target_right_leg_length  = MEDIUM_HEIGHT;
			}
			else
			{
		    target_left_leg_length  = MIN_HEIGHT;
	      target_right_leg_length  = MIN_HEIGHT;
			}
		}
		 left_leg.target_leg_length = target_left_leg_length; 
	   right_leg.target_leg_length = target_right_leg_length; 
	 }
	 else
	 {
		 if(mode.controls_state == controller)
		 {
	     target_left_leg_length  -= chassis.remote.rc_ctrl_ch0 * RC_LEG_LENGTH_ASSIGN_RATIO;
	     target_right_leg_length  -= chassis.remote.rc_ctrl_ch0 * RC_LEG_LENGTH_ASSIGN_RATIO;
		 }
		 else
		 {
			 if(USART_Rx_data.rc_ctrl_key_shift == 1  && USART_Rx_data.rc_ctrl_key_r == 0 && USART_Rx_data.rc_ctrl_key_v == 0 && USART_Rx_data.rc_ctrl_key_a == 1)  //磕第二级台阶   shift+a
			 {
				 if(target_left_leg_length - (MEDIUM_HEIGHT + 0.05) > 0.001f)
			   	target_left_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if(target_left_leg_length - (MEDIUM_HEIGHT + 0.05f) < -0.001f)
				  target_left_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_left_leg_length - (MEDIUM_HEIGHT + 0.05f)) < 0.001f)
	        target_left_leg_length  = (MEDIUM_HEIGHT + 0.05f);
				 
				 if(target_right_leg_length - (MEDIUM_HEIGHT + 0.05f) > 0.001f)
			   	target_right_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if(target_right_leg_length - (MEDIUM_HEIGHT + 0.05f) < -0.001f)
				  target_right_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_right_leg_length - (MEDIUM_HEIGHT + 0.05f)) < 0.001f)
	        target_right_leg_length  = (MEDIUM_HEIGHT + 0.05f);
			 }
			 else if(USART_Rx_data.rc_ctrl_key_shift == 1  && USART_Rx_data.rc_ctrl_key_r == 1 && USART_Rx_data.rc_ctrl_key_v == 0 && USART_Rx_data.rc_ctrl_key_a == 0)    //下二级台阶 shift+r
			 {
				 if(target_left_leg_length - (MEDIUM_HEIGHT - 0.015f) > 0.001f)
			   	target_left_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if(target_left_leg_length - (MEDIUM_HEIGHT - 0.015f) < -0.001f)
				  target_left_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_left_leg_length - (MEDIUM_HEIGHT - 0.015f)) < 0.001f)
	        target_left_leg_length  = (MEDIUM_HEIGHT - 0.015f);
				 
				 if(target_right_leg_length - (MEDIUM_HEIGHT - 0.015f) > 0.001f)
			   	target_right_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if(target_right_leg_length - (MEDIUM_HEIGHT - 0.015f) < -0.001f)
				  target_right_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_right_leg_length - (MEDIUM_HEIGHT - 0.015f)) < 0.001f)
	        target_right_leg_length  = (MEDIUM_HEIGHT - 0.015f);
				 
			 }
			 else if(USART_Rx_data.rc_ctrl_key_shift == 1  && USART_Rx_data.rc_ctrl_key_r == 0 && USART_Rx_data.rc_ctrl_key_v == 0 && USART_Rx_data.rc_ctrl_key_a == 0)  //抬腿腿长  shift
			 {
				 if(target_left_leg_length - (MEDIUM_HEIGHT) > 0.001f)
			   	target_left_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if(target_left_leg_length - (MEDIUM_HEIGHT) < -0.001f)
				  target_left_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_left_leg_length - (MEDIUM_HEIGHT)) < 0.001f)
	        target_left_leg_length  = (MEDIUM_HEIGHT);
				 
				 if(target_right_leg_length - (MEDIUM_HEIGHT) > 0.001f)
			   	target_right_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if(target_right_leg_length - (MEDIUM_HEIGHT) < -0.001f)
				  target_right_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_right_leg_length - (MEDIUM_HEIGHT)) < 0.001f)
	        target_right_leg_length  = (MEDIUM_HEIGHT);			 
			 }
			 else if(USART_Rx_data.rc_ctrl_key_q == 1 && USART_Rx_data.rc_ctrl_key_v == 0)
			 {
         if(target_left_leg_length - MAX_HEIGHT < -0.001f)
				  target_left_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_left_leg_length - MAX_HEIGHT) < 0.001f)
	        target_left_leg_length  = MAX_HEIGHT;
				 
         if(target_right_leg_length - MAX_HEIGHT < -0.001f)
				  target_right_leg_length  += KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_right_leg_length - MAX_HEIGHT) < 0.001f)
	        target_right_leg_length  = MAX_HEIGHT;		 
			 }
			 else if(USART_Rx_data.rc_ctrl_key_v == 0)
			 {
				 if(target_left_leg_length - MIN_HEIGHT > 0.001f)
			   	target_left_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_left_leg_length - MIN_HEIGHT) < 0.001f)
	        target_left_leg_length  = MIN_HEIGHT;
				 
				 if(target_right_leg_length - MIN_HEIGHT > 0.001f)
			   	target_right_leg_length  -= KEY_LEG_LENGTH_ASSIGN_RATIO*1.5f;
				 else if( fabs(target_right_leg_length - MIN_HEIGHT) < 0.001f)
	        target_right_leg_length  = MIN_HEIGHT;
			 }
		 }
		 target_left_leg_length = limit_function(target_left_leg_length,MIN_HEIGHT,MAX_HEIGHT); 
	   target_right_leg_length = limit_function(target_right_leg_length,MIN_HEIGHT,MAX_HEIGHT);
		 
		 left_leg.target_leg_length = target_left_leg_length; 
	   right_leg.target_leg_length = target_right_leg_length; 
		 
		 	 //ROLL补偿 
	   chassis.slope_angle =( (right_leg.height - left_leg.height)*arm_cos_f32(chassis.roll) + 2*WHEEL_DISTANCE/2.0f*arm_sin_f32(chassis.roll) ) / ( (left_leg.height - right_leg.height)*arm_sin_f32(chassis.roll) + 2*WHEEL_DISTANCE/2.0f*arm_cos_f32(chassis.roll) ); 
	   float left_leg_length_comp=0,right_leg_length_comp=0; 
			if(if_off_groud(&left_leg) == 0 || if_off_groud(&right_leg) == 0)
		{
			//左腿计算
		    left_leg.target_leg_length  = target_left_leg_length - chassis.slope_angle*WHEEL_DISTANCE/2.0f ; 
			
				if(left_leg.target_leg_length - MIN_HEIGHT < 0)
					left_leg_length_comp = MIN_HEIGHT - left_leg.target_leg_length;
				else if(left_leg.target_leg_length - MAX_HEIGHT > 0)
					left_leg_length_comp = MAX_HEIGHT - left_leg.target_leg_length;
				else 
					left_leg_length_comp =0;
	
		  //右腿计算
		    right_leg.target_leg_length = target_right_leg_length + chassis.slope_angle*WHEEL_DISTANCE/2.0f ;
			
				if(right_leg.target_leg_length - MIN_HEIGHT < 0)
					right_leg_length_comp = MIN_HEIGHT - right_leg.target_leg_length;
				else if(right_leg.target_leg_length - MAX_HEIGHT > 0)
					right_leg_length_comp = MAX_HEIGHT - right_leg.target_leg_length;  
				else 
				right_leg_length_comp = 0;
		
			//ROLL轴补偿赋值
//			left_leg.target_leg_length = left_leg.target_leg_length + right_leg_length_comp + (pid_calc(&pid_length_angle_roll, KalmanFilter(&kalman_length_roll,chassis.roll), 0.0f) + pid_calc(&pid_length_speed_roll,  KalmanFilter(&kalman_length_roll_speed,chassis.roll_w), 0));
//			right_leg.target_leg_length = right_leg.target_leg_length + left_leg_length_comp - (pid_calc(&pid_length_angle_roll, KalmanFilter(&kalman_length_roll,chassis.roll), 0.0f) + pid_calc(&pid_length_speed_roll, KalmanFilter(&kalman_length_roll_speed,chassis.roll_w), 0));

		}
		
	 }	

		left_leg.target_leg_length = limit_function(left_leg.target_leg_length,MIN_HEIGHT,MAX_HEIGHT); 
		right_leg.target_leg_length = limit_function(right_leg.target_leg_length,MIN_HEIGHT,MAX_HEIGHT);	
	}	
}
 
		 float target_x_offset;
/**************************************************************************************************mpc--LQR计算*****************************************************************************************************/
void Wheel_Offect(float T_lw, float T_rw, float T_lb, float T_rb)
{
	float k[14][6]={            //a25,a27,a29,a45,a47,a49,b21,b22,b23,b24,b41,b42,b43,b44
2.0991,  -148.94,  -5.4024,  207.96,  -10.293,  10.705,
     2.0991,  -5.4024,  -148.94,  10.705,  -10.293,  207.96,
     -0,  0,  0,  -0,  -0,  0,
     0.073586,  -8.8771,  0.3179,  12.007,  0.54183,  -0.60788,
     -0.073586,  -0.3179,  8.8771,  0.60788,  -0.54183,  -12.007,
     -0,  0,  0,  -0,  -0,  0,
     1.7787,  24.642,  1.2448,  -38.022,  1.7122,  -2.2514,
     1.7787,  1.2448,  24.642,  -2.2514,  1.7122,  -38.022,
     -1.3074,  0.41537,  -0.37914,  3.0372,  0.016619,  0.51016,
     -1.3074,  -0.37914,  0.41537,  0.51016,  0.016619,  3.0372,
     -3.7901,  1.4866,  -0.073169,  -2.2204,  -0.087936,  0.12793,
     3.7901,  0.073169,  -1.4866,  -0.12793,  0.087936,  2.2204,
     -0.078261,  0.0067555,  0.022224,  0.20059,  -0.0033415,  -0.02907,
     0.078261,  -0.022224,  -0.0067555,  0.02907,  0.0033415,  -0.20059,  
	};
	 
	float a25=0,a27=0,a29=0,a45=0,a47=0,a49=0,b21=0,b22=0,b23=0,b24=0,b41=0,b42=0,b43=0,b44=0;
	float l_r,ll,rr;
	l_r = left_leg.leg_length * right_leg.leg_length;
	ll  = left_leg.leg_length * left_leg.leg_length;  
	rr  = right_leg.leg_length * right_leg.leg_length;
	a25 =  k[0][0] + k[0][1]*left_leg.leg_length + k[0][2]*right_leg.leg_length + k[0][3]*ll + k[0][4]*l_r + k[0][5]*rr;
	a27 =  k[1][0] + k[1][1]*left_leg.leg_length + k[1][2]*right_leg.leg_length + k[1][3]*ll + k[1][4]*l_r + k[1][5]*rr;
	a29	=  k[2][0] + k[2][1]*left_leg.leg_length + k[2][2]*right_leg.leg_length + k[2][3]*ll + k[2][4]*l_r + k[2][5]*rr;
	a45 =  k[3][0] + k[3][1]*left_leg.leg_length + k[3][2]*right_leg.leg_length + k[3][3]*ll + k[3][4]*l_r + k[3][5]*rr;
	a47 =  k[4][0] + k[4][1]*left_leg.leg_length + k[4][2]*right_leg.leg_length + k[4][3]*ll + k[4][4]*l_r + k[4][5]*rr;
	a49 =  k[5][0] + k[5][1]*left_leg.leg_length + k[5][2]*right_leg.leg_length + k[5][3]*ll + k[5][4]*l_r + k[5][5]*rr;
	b21 =  k[6][0] + k[6][1]*left_leg.leg_length + k[6][2]*right_leg.leg_length + k[6][3]*ll + k[6][4]*l_r + k[6][5]*rr;
	b22 =  k[7][0] + k[7][1]*left_leg.leg_length + k[7][2]*right_leg.leg_length + k[7][3]*ll + k[7][4]*l_r + k[7][5]*rr;
	b23 =  k[8][0] + k[8][1]*left_leg.leg_length + k[8][2]*right_leg.leg_length + k[8][3]*ll + k[8][4]*l_r + k[8][5]*rr;
	b24 =  k[9][0] + k[9][1]*left_leg.leg_length + k[9][2]*right_leg.leg_length + k[9][3]*ll + k[9][4]*l_r + k[9][5]*rr;
	b41 =  k[10][0] + k[10][1]*left_leg.leg_length + k[10][2]*right_leg.leg_length + k[10][3]*ll + k[10][4]*l_r + k[10][5]*rr;
	b42 =  k[11][0] + k[11][1]*left_leg.leg_length + k[11][2]*right_leg.leg_length + k[11][3]*ll + k[11][4]*l_r + k[11][5]*rr;
	b43 =  k[12][0] + k[12][1]*left_leg.leg_length + k[12][2]*right_leg.leg_length + k[12][3]*ll + k[12][4]*l_r + k[12][5]*rr;
	b44 =  k[13][0] + k[13][1]*left_leg.leg_length + k[13][2]*right_leg.leg_length + k[13][3]*ll + k[13][4]*l_r + k[13][5]*rr;
	
	chassis.pre_chassis_v = chassis.chassis_v + (a25*left_leg.theta + a27*right_leg.theta + a29*(-chassis.pitch) + b21*T_lw + b22*T_rw + b23*T_lb + b24*T_rb)*chassis_delta; 
	chassis.pre_chassis_yaw_speed = chassis.yaw_w + (a45*left_leg.theta + a47*right_leg.theta + a49*(-chassis.pitch) + b41*T_lw + b42*T_rw + b43*T_lb + b44*T_rb)*chassis_delta;
}

float T[4][10];//F_leg,T_hip
void LQRcalc() 
{
	float	k[40][6]={  

//-0.00068281,  -6.0734,  1.3515,  4.6901,  3.0715,  -2.9643,
//     -0.15359,  -13.783,  3.5449,  11.296,  5.4552,  -6.7805,
//     -25.258,  55.068,  -43.356,  -33.776,  -17.418,  50.973,
//     -4.6036,  11.562,  -9.981,  -5.2415,  -5.416,  11.785,
//     -2.6674,  -54.683,  8.6604,  23.824,  28.112,  -13.458,
//     -0.1136,  -2.65,  0.72816,  -4.012,  2.8957,  -1.6031,
//     -1.1722,  -5.5648,  -18.967,  22.048,  -2.3598,  3.6942,
//     -0.066697,  -0.96502,  -0.47547,  2.1224,  -3.1806,  -1.2855,
//     -56.89,  -42.445,  98.64,  183.72,  -98.05,  -50.152,
//     -6.799,  -1.6617,  14.288,  13.789,  -11.422,  -10.771,
//     -0.00068281,  1.3515,  -6.0734,  -2.9643,  3.0715,  4.6901,
//     -0.15359,  3.5449,  -13.783,  -6.7805,  5.4552,  11.296,
//     25.258,  43.356,  -55.068,  -50.973,  17.418,  33.776,
//     4.6036,  9.981,  -11.562,  -11.785,  5.416,  5.2415,
//     -1.1722,  -18.967,  -5.5648,  3.6942,  -2.3598,  22.048,
//     -0.066697,  -0.47547,  -0.96502,  -1.2855,  -3.1806,  2.1224,
//     -2.6674,  8.6604,  -54.683,  -13.458,  28.112,  23.824,
//     -0.1136,  0.72816,  -2.65,  -1.6031,  2.8957,  -4.012,
//     -56.89,  98.64,  -42.445,  -50.152,  -98.05,  183.72,
//     -6.799,  14.288,  -1.6617,  -10.771,  -11.422,  13.789,
//     12.911,  34.521,  -46.096,  -91.454,  42.313,  39.1,
//     32.092,  73.31,  -115.51,  -213.96,  127.03,  90.884,
//     -24.436,  -389.88,  -1.9379,  598.98,  -287.5,  38.648,
//     -4.6347,  -85.727,  13.062,  117,  -57.076,  -14.531,
//     123.5,  82.014,  -58.391,  -291.72,  136.48,  56.475,
//     3.561,  29.706,  -10.759,  -26.819,  -0.6631,  12.979,
//     5.8615,  -50.374,  18.592,  -44.756,  -163.37,  43.994,
//     0.16938,  8.7799,  9.136,  -30.129,  6.757,  -9.7064,
//     -3.7664,  -1424.7,  -185.02,  444.82,  1086.3,  86.158,
//     13.765,  -104.21,  -61.574,  -9.1385,  137.53,  54.482,
//     12.911,  -46.096,  34.521,  39.1,  42.313,  -91.454,
//     32.092,  -115.51,  73.31,  90.884,  127.03,  -213.96,
//     24.436,  1.9379,  389.88,  -38.648,  287.5,  -598.98,
//     4.6347,  -13.062,  85.727,  14.531,  57.076,  -117,
//     5.8615,  18.592,  -50.374,  43.994,  -163.37,  -44.756,
//     0.16938,  9.136,  8.7799,  -9.7064,  6.757,  -30.129,
//     123.5,  -58.391,  82.014,  56.475,  136.48,  -291.72,
//     3.561,  -10.759,  29.706,  12.979,  -0.6631,  -26.819,
//     -3.7664,  -185.02,  -1424.7,  86.158,  1086.3,  444.82,
//     13.765,  -61.574,  -104.21,  54.482,  137.53,  -9.1385,
		 
-0.0086484,  -6.1585,  1.3691,  4.9311,  3.1083,  -3.0476,
     -0.16175,  -13.653,  3.4694,  11.421,  5.5764,  -6.8664,
     -25.266,  55.384,  -43.536,  -34.636,  -17.809,  51.341,
     -4.6057,  11.635,  -10.023,  -5.4162,  -5.3289,  11.804,
     -2.5874,  -52.202,  9.2535,  22.085,  28.044,  -14.334,
     -0.11393,  -2.6476,  0.74585,  -3.8556,  2.8709,  -1.6435,
     -1.2568,  -5.158,  -19.142,  21.078,  -2.2218,  4.561,
     -0.066412,  -0.97375,  -0.48704,  2.1445,  -3.0755,  -1.3298,
     -57.137,  -38.704,  99.403,  179.29,  -100.86,  -50.346,
     -6.8256,  -1.5382,  14.384,  13.803,  -11.581,  -10.882,
     -0.0086484,  1.3691,  -6.1585,  -3.0476,  3.1083,  4.9311,
     -0.16175,  3.4694,  -13.653,  -6.8664,  5.5764,  11.421,
     25.266,  43.536,  -55.384,  -51.341,  17.809,  34.636,
     4.6057,  10.023,  -11.635,  -11.804,  5.3289,  5.4162,
     -1.2568,  -19.142,  -5.158,  4.561,  -2.2218,  21.078,
     -0.066412,  -0.48704,  -0.97375,  -1.3298,  -3.0755,  2.1445,
     -2.5874,  9.2535,  -52.202,  -14.334,  28.044,  22.085,
     -0.11393,  0.74585,  -2.6476,  -1.6435,  2.8709,  -3.8556,
     -57.137,  99.403,  -38.704,  -50.346,  -100.86,  179.29,
     -6.8256,  14.384,  -1.5382,  -10.882,  -11.581,  13.803,
     12.966,  33.374,  -45.951,  -90.184,  41.113,  40.642,
     31.153,  69.996,  -111.31,  -205.51,  117.5,  92.264,
     -24.409,  -394.38,  2.5449,  609.98,  -286.06,  34.096,
     -4.6044,  -86.667,  13.467,  120.22,  -59.47,  -14.098,
     109.68,  96.178,  -62.652,  -287.57,  133.91,  63.78,
     3.4918,  28.892,  -10.805,  -26.513,  -0.4721,  13.525,
     6.2197,  -47.348,  18.601,  -46.137,  -160.9,  43.342,
     0.17639,  8.5832,  8.9724,  -29.265,  4.8239,  -8.1142,
     -6.6226,  -1436.9,  -195.46,  475.8,  1114,  93.533,
     14.121,  -106.83,  -63.053,  -6.2231,  140.2,  56.574,
     12.966,  -45.951,  33.374,  40.642,  41.113,  -90.184,
     31.153,  -111.31,  69.996,  92.264,  117.5,  -205.51,
     24.409,  -2.5449,  394.38,  -34.096,  286.06,  -609.98,
     4.6044,  -13.467,  86.667,  14.098,  59.47,  -120.22,
     6.2197,  18.601,  -47.348,  43.342,  -160.9,  -46.137,
     0.17639,  8.9724,  8.5832,  -8.1142,  4.8239,  -29.265,
     109.68,  -62.652,  96.178,  63.78,  133.91,  -287.57,
     3.4918,  -10.805,  28.892,  13.525,  -0.4721,  -26.513,
     -6.6226,  -195.46,  -1436.9,  93.533,  1114,  475.8,
     14.121,  -63.053,  -106.83,  56.574,  140.2,  -6.2231,
	};
	 
//	float kk[4][10]={
//-0.13229,  -0.3185,  -1.4184,  -0.84701,  -3.9353,  -0.28913,  -2.0132,  -0.1444,  -8.5126,  -1.6933,
//     -0.13229,  -0.3185,  1.4184,  0.84701,  -2.0132,  -0.1444,  -3.9353,  -0.28913,  -8.5126,  -1.6933,
//     2.5923,  5.4066,  -5.7281,  -3.886,  18.418,  1.6681,  2.0221,  0.47617,  -8.7755,  0.7521,  
//     2.5923,  5.4066,  5.7281,  3.886,  2.0221,  0.47617,  18.418,  1.6681,  -8.7755,  0.7521,
//	};
	float l_r,ll,rr;
	l_r = left_leg.leg_length * right_leg.leg_length;
	ll  = left_leg.leg_length * left_leg.leg_length;  
	rr  = right_leg.leg_length * right_leg.leg_length;
//	
	if(fabs(chassis.limit_chassis_v)<0.1f  && fabs(chassis.chassis_v)<0.4f )
	{
		//leg->wheel_dist = chassis.distance;//&& mode.chassis_state == CHASSIS_FOLLOW
		chassis.distance += chassis.chassis_v*chassis_delta;   //实际位移
//    chassis.distance = 0;
	}
	else
		chassis.distance = 0;
			
//	for(int i=0;i<4;i++)
//	{
//		int j=i*10;
//		if(i==0||i==1)
//		{
//			T[i][0] = -fabs(kk[i][0])*( chassis.distance );
//			T[i][1] = -fabs(kk[i][1])*( chassis.chassis_v - chassis.limit_chassis_v );
//		}
//		else
//		{
//		  T[i][0] = fabs(kk[i][0])*( chassis.distance );
//			T[i][1] = fabs(kk[i][1])*( chassis.chassis_v - chassis.limit_chassis_v );
//		}
//		
//		if(i==0||i==2)
//		{
//			T[i][2] = -fabs(kk[i][2])*( chassis.yaw - chassis.target_yaw );
//			T[i][3] = -fabs(kk[i][3])*( chassis.yaw_w - chassis.target_yaw_w);
//		}
//		else
//		{
//		  T[i][2] = fabs(kk[i][2])*( chassis.yaw - chassis.target_yaw );
//			T[i][3] = fabs(kk[i][3])*( chassis.yaw_w - chassis.target_yaw_w );
//		}
//		
//		if(i==0||i==3)
//		{
//		  T[i][4] = -fabs(kk[i][4])*( left_leg.theta - left_leg.target_theta);
//			T[i][5] = -fabs(kk[i][5])*( left_leg.theta_w -left_leg.target_theta_w);
//		}
//		else
//		{
//		  T[i][4] = fabs(kk[i][4])*( left_leg.theta - left_leg.target_theta);
//			T[i][5] = fabs(kk[i][5])*( left_leg.theta_w -left_leg.target_theta_w);
//		}
//		
//		if(i==1||i==2)
//		{
//		  T[i][6] = -fabs(kk[i][6])*( right_leg.theta - right_leg.target_theta );
//			T[i][7] = -fabs(kk[i][7])*( right_leg.theta_w - right_leg.target_theta_w);
//		}
//		else
//		{
//		  T[i][6] = fabs(kk[i][6])*( right_leg.theta - right_leg.target_theta );
//			T[i][7] = fabs(kk[i][7])*( right_leg.theta_w -right_leg.target_theta_w);
//		}
//		
//		if(i==3 ||i==2)
//		{
//			T[i][8] = fabs(kk[i][8])*( chassis.pitch );
//			T[i][9] =	fabs(kk[i][9])*( chassis.pitch_w );
//		}
//		else
//		{
//		  T[i][8] = fabs(kk[i][8])*( chassis.pitch );
//			T[i][9] =	fabs(kk[i][9])*( chassis.pitch_w );
//		}
//	}  

		for(int i=0;i<4;i++)
	{
		int j=i*10;
		if(i==0||i==1)
		{
			T[i][0] = -fabs(k[j][0]    + k[j][1]  *left_leg.leg_length + k[j][2]  *right_leg.leg_length + k[j][3]  *ll + k[j][4]  *l_r + k[j][5]  *rr)*( chassis.distance );
			T[i][1] = -fabs(k[j+1][0]  + k[j+1][1]*left_leg.leg_length + k[j+1][2]*right_leg.leg_length + k[j+1][3]*ll + k[j+1][4]*l_r + k[j+1][5]*rr)*( chassis.chassis_v - chassis.limit_chassis_v - 0.25f*0.3f/(left_leg.height+right_leg.height));
		}
		else
		{
		  T[i][0] = fabs(k[j][0]    + k[j][1]  *left_leg.leg_length + k[j][2]  *right_leg.leg_length + k[j][3]  *ll + k[j][4]  *l_r + k[j][5]  *rr)*( chassis.distance );
			T[i][1] = fabs(k[j+1][0]  + k[j+1][1]*left_leg.leg_length + k[j+1][2]*right_leg.leg_length + k[j+1][3]*ll + k[j+1][4]*l_r + k[j+1][5]*rr)*( chassis.chassis_v - chassis.limit_chassis_v  - 0.25f*0.3f/(left_leg.height+right_leg.height));
		}
		
		if(i==0||i==2)
		{
			T[i][2] = -fabs(k[j+2][0]  + k[j+2][1]*left_leg.leg_length + k[j+2][2]*right_leg.leg_length + k[j+2][3]*ll + k[j+2][4]*l_r + k[j+2][5]*rr)*( chassis.yaw - chassis.target_yaw );
			T[i][3] = -fabs(k[j+3][0]  + k[j+3][1]*left_leg.leg_length + k[j+3][2]*right_leg.leg_length + k[j+3][3]*ll + k[j+3][4]*l_r + k[j+3][5]*rr)*( chassis.yaw_w - chassis.target_yaw_w);
		}
		else
		{
		  T[i][2] = fabs(k[j+2][0]  + k[j+2][1]*left_leg.leg_length + k[j+2][2]*right_leg.leg_length + k[j+2][3]*ll + k[j+2][4]*l_r + k[j+2][5]*rr)*( chassis.yaw - chassis.target_yaw );
			T[i][3] = fabs(k[j+3][0]  + k[j+3][1]*left_leg.leg_length + k[j+3][2]*right_leg.leg_length + k[j+3][3]*ll + k[j+3][4]*l_r + k[j+3][5]*rr)*( chassis.yaw_w - chassis.target_yaw_w );
		}
		
		if(i==0||i==3)
		{
		  T[i][4] = -fabs(k[j+4][0]  + k[j+4][1]*left_leg.leg_length + k[j+4][2]*right_leg.leg_length + k[j+4][3]*ll + k[j+4][4]*l_r + k[j+4][5]*rr)*( left_leg.theta - left_leg.target_theta - chassis.pitch*0);
			T[i][5] = -fabs(k[j+5][0]  + k[j+5][1]*left_leg.leg_length + k[j+5][2]*right_leg.leg_length + k[j+5][3]*ll + k[j+5][4]*l_r + k[j+5][5]*rr)*( left_leg.theta_w -left_leg.target_theta_w);
		}
		else
		{
		  T[i][4] = fabs(k[j+4][0]  + k[j+4][1]*left_leg.leg_length + k[j+4][2]*right_leg.leg_length + k[j+4][3]*ll + k[j+4][4]*l_r + k[j+4][5]*rr)*( left_leg.theta - left_leg.target_theta - chassis.pitch*0);
			T[i][5] = fabs(k[j+5][0]  + k[j+5][1]*left_leg.leg_length + k[j+5][2]*right_leg.leg_length + k[j+5][3]*ll + k[j+5][4]*l_r + k[j+5][5]*rr)*( left_leg.theta_w -left_leg.target_theta_w);
		}
		
		if(i==1||i==2)
		{
		  T[i][6] = -fabs(k[j+6][0]  + k[j+6][1]*left_leg.leg_length + k[j+6][2]*right_leg.leg_length + k[j+6][3]*ll + k[j+6][4]*l_r + k[j+6][5]*rr)*( right_leg.theta - right_leg.target_theta - chassis.pitch*0);
			T[i][7] = -fabs(k[j+7][0]  + k[j+7][1]*left_leg.leg_length + k[j+7][2]*right_leg.leg_length + k[j+7][3]*ll + k[j+7][4]*l_r + k[j+7][5]*rr)*( right_leg.theta_w - right_leg.target_theta_w);
		}
		else
		{
		  T[i][6] = fabs(k[j+6][0]  + k[j+6][1]*left_leg.leg_length + k[j+6][2]*right_leg.leg_length + k[j+6][3]*ll + k[j+6][4]*l_r + k[j+6][5]*rr)*( right_leg.theta - right_leg.target_theta - chassis.pitch*0);
			T[i][7] = fabs(k[j+7][0]  + k[j+7][1]*left_leg.leg_length + k[j+7][2]*right_leg.leg_length + k[j+7][3]*ll + k[j+7][4]*l_r + k[j+7][5]*rr)*( right_leg.theta_w -right_leg.target_theta_w);
		}
		
		if(i==3 ||i==2)
		{
			T[i][8] = fabs(k[j+8][0]  + k[j+8][1]*left_leg.leg_length + k[j+8][2]*right_leg.leg_length + k[j+8][3]*ll + k[j+8][4]*l_r + k[j+8][5]*rr)*( chassis.pitch);
			T[i][9] =	fabs(k[j+9][0]  + k[j+9][1]*left_leg.leg_length + k[j+9][2]*right_leg.leg_length + k[j+9][3]*ll + k[j+9][4]*l_r + k[j+9][5]*rr)*( chassis.pitch_w );
		}
		else
		{
		  T[i][8] = fabs(k[j+8][0]  + k[j+8][1]*left_leg.leg_length + k[j+8][2]*right_leg.leg_length + k[j+8][3]*ll + k[j+8][4]*l_r + k[j+8][5]*rr)*( chassis.pitch);
			T[i][9] =	fabs(k[j+9][0]  + k[j+9][1]*left_leg.leg_length + k[j+9][2]*right_leg.leg_length + k[j+9][3]*ll + k[j+9][4]*l_r + k[j+9][5]*rr)*( chassis.pitch_w );
		}
	}  
	
	//离地检测
	if( if_off_groud(&left_leg) == 1 || chassis.chassis_flag.if_stand == 1   )
	{ 
		if(chassis.chassis_flag.if_stand == 1 && (mode.chassis_stand_state == STAND_IF_SAFE || (mode.chassis_stand_state == STAND_LEG_SHRINK && chassis.chassis_flag.if_step_up == 0))) //倒地自起转腿
		{
		 T[2][4] = 0;
		}
		else if(chassis.chassis_flag.if_stand == 1 &&  !(mode.chassis_stand_state == STAND_LEG_RESET) && !(mode.chassis_stand_state == STAND_LEG_SHRINK && chassis.chassis_flag.if_step_up == 1))
		{
		 T[2][4] = 0;
		 T[2][5] = 0;
			 
		}
			
		 T[0][4] = 0;
		 T[0][5] = 0;

		
		for(int i=0;i<4;i++)
		{
			if(i==0||i==2)
			{

				T[i][8] = 0;
				T[i][9] = 0;
				T[i][0] = 0;
				T[i][1] = 0;					
					
				T[i][2] = 0;
				T[i][3] = 0;
				T[i][6] = 0;
				T[i][7] = 0;

			}
		}
  }

		if( if_off_groud(&right_leg) == 1 || chassis.chassis_flag.if_stand == 1 )
	{ 
		if(chassis.chassis_flag.if_stand == 1 && (mode.chassis_stand_state == STAND_IF_SAFE || (mode.chassis_stand_state == STAND_LEG_SHRINK && chassis.chassis_flag.if_step_up == 0))) //倒地自起转腿
		{
		 T[3][6] = 0;
		}
		else if(chassis.chassis_flag.if_stand == 1 &&  !(mode.chassis_stand_state == STAND_LEG_RESET) && !(mode.chassis_stand_state == STAND_LEG_SHRINK && chassis.chassis_flag.if_step_up == 1))
		{
		 T[3][6] = 0;
		 T[3][7] = 0;
		}
		
		 T[1][6] = 0;
		 T[1][7] = 0;
		
		for(int i=0;i<4;i++)
		{
			if(i==1 ||i==3)
			{
			 	T[i][8] = 0;
				T[i][9] = 0;
				T[i][0] = 0;
				T[i][1] = 0;					 
			
				T[i][2] = 0;
				T[i][3] = 0;
				T[i][4] = 0;
				T[i][5] = 0;
			}
		}
  }
	
	   left_leg.T_wheel  = T[0][0] + T[0][1] + T[0][2] + T[0][3] + T[0][4] + T[0][5] + T[0][8] + T[0][9] + T[0][6] + T[0][7]; 
	   right_leg.T_wheel = T[1][0] + T[1][1] + T[1][2] + T[1][3] + T[1][6] + T[1][7] + T[1][8] + T[1][9] + T[1][4] + T[1][5];
	   left_leg.T_hip    = T[2][0] + T[2][1] + T[2][2] + T[2][3] + T[2][4] + T[2][5] + T[2][8] + T[2][9] + T[2][6] + T[2][7];
	   right_leg.T_hip   = T[3][0] + T[3][1] + T[3][2] + T[3][3] + T[3][6] + T[3][7] + T[3][8] + T[3][9] + T[3][4] + T[3][5];
	
	//轮子补偿力矩
	Wheel_Offect(left_leg.T_wheel ,right_leg.T_wheel, left_leg.T_hip, right_leg.T_hip);
	left_leg.wheel_speed_offect[0] = (chassis.pre_chassis_v - chassis.chassis_v)*PREDICT_WHEEL_SPEED_TORGUE_K;
	left_leg.wheel_speed_offect[1] = - (chassis.pre_chassis_yaw_speed - chassis.yaw_w)*PREDICT_WHEEL_YAW_TORGUE_K;	
	right_leg.wheel_speed_offect[0] =(chassis.pre_chassis_v - chassis.chassis_v)*PREDICT_WHEEL_SPEED_TORGUE_K;
	right_leg.wheel_speed_offect[1] = (chassis.pre_chassis_yaw_speed - chassis.yaw_w)*PREDICT_WHEEL_YAW_TORGUE_K;	
	
	if( if_off_groud(&left_leg) == 0 && chassis.chassis_flag.if_stand == 0)
	{
	  left_leg.wheel_speed_offect[0] = (chassis.pre_chassis_v - chassis.chassis_v)*PREDICT_WHEEL_SPEED_TORGUE_K;
	  left_leg.wheel_speed_offect[1] = - (chassis.pre_chassis_yaw_speed - chassis.yaw_w)*PREDICT_WHEEL_YAW_TORGUE_K;	
	}
  else 
	{
		left_leg.wheel_speed_offect[0] = 0;
	  left_leg.wheel_speed_offect[1] = 0;	
	}
	if( if_off_groud(&right_leg) == 0 && chassis.chassis_flag.if_stand == 0)
	{
	  right_leg.wheel_speed_offect[0] =(chassis.pre_chassis_v - chassis.chassis_v)*PREDICT_WHEEL_SPEED_TORGUE_K;
	  right_leg.wheel_speed_offect[1] = (chassis.pre_chassis_yaw_speed - chassis.yaw_w)*PREDICT_WHEEL_YAW_TORGUE_K;	
	}
	else 
	{
	  right_leg.wheel_speed_offect[0] =0;
	  right_leg.wheel_speed_offect[1] =0;
	}
	
	left_leg.T_wheel_speed = T[0][0] + T[0][1] ;//+ left_leg.wheel_speed_offect[0];
	left_leg.T_wheel_yaw  =  T[0][2] + T[0][3] ;//+ left_leg.wheel_speed_offect[1];
	left_leg.T_wheel_balance= T[0][4] + T[0][5] + T[0][8] + T[0][9] ;//+ T[0][6] + T[0][7];
	right_leg.T_wheel_speed = T[1][0] + T[1][1] ;//+ right_leg.wheel_speed_offect[0];
	right_leg.T_wheel_yaw  =  T[1][2] + T[1][3] ;//+ right_leg.wheel_speed_offect[1]; 
	right_leg.T_wheel_balance= T[1][6] + T[1][7] + T[1][8] + T[1][9];// + T[1][4] + T[1][5] ;
	
	left_leg.T_joint_speed = T[2][0] + T[2][1];
	left_leg.T_joint_yaw  =  T[2][2] + T[2][3];	
	left_leg.T_joint_balance= T[2][4] + T[2][5] + T[2][8] + T[2][9]; 
	right_leg.T_joint_speed = T[3][0] + T[3][1];
	right_leg.T_joint_yaw  =  T[3][2] + T[3][3];	
	right_leg.T_joint_balance= T[3][6] + T[3][7] + T[3][8] + T[3][9];
	
	
	left_leg.T_wheel  = left_leg.T_wheel_yaw  + left_leg.T_wheel_speed  + left_leg.T_wheel_balance; 
	right_leg.T_wheel = right_leg.T_wheel_yaw + right_leg.T_wheel_speed + right_leg.T_wheel_balance;
	left_leg.T_hip    = left_leg.T_joint_yaw  + left_leg.T_joint_speed  + left_leg.T_joint_balance;
	right_leg.T_hip   = right_leg.T_joint_yaw + right_leg.T_joint_speed + right_leg.T_joint_balance;
	
//     left_leg.T_wheel  = 0; 
//	   right_leg.T_wheel = 0;
//	   left_leg.T_hip    = 0;
//	   right_leg.T_hip   = 0;

//	   left_leg.T_wheel  = T[0][0] + T[0][1] + T[0][2] + T[0][3] + T[0][4] + T[0][5] + T[0][8] + T[0][9]; 
//	   right_leg.T_wheel = T[1][0] + T[1][1] + T[1][2] + T[1][3] + T[1][6] + T[1][7] + T[1][8] + T[1][9];
//	   left_leg.T_hip    = T[2][0] + T[2][1] + T[2][2] + T[2][3] + T[2][4] + T[2][5] + T[2][8] + T[2][9];
//	   right_leg.T_hip   = T[3][0] + T[3][1] + T[3][2] + T[3][3] + T[3][6] + T[3][7] + T[3][8] + T[3][9];
}


//力矩转换
void motor_curr_tans()
{
	 if(mode.chassis_state != CHASSIS_WEAK) //关节电流
	 {
			chassis_tor.left_joint1_tor  = -left_leg.T_front*JOINT_TOR;
			chassis_tor.left_joint4_tor  = -left_leg.T_back*JOINT_TOR;
			chassis_tor.right_joint1_tor = right_leg.T_front*JOINT_TOR;
			chassis_tor.right_joint4_tor = right_leg.T_back*JOINT_TOR;		
	 }
	 else
	 {
	 	chassis_tor.left_joint1_tor  = 0;
	  chassis_tor.left_joint4_tor  = 0;
    chassis_tor.right_joint1_tor = 0;
	  chassis_tor.right_joint4_tor = 0;	 
	 }
	 

	 if(mode.chassis_state != CHASSIS_WEAK) //轮子电流
	 {
	   chassis_tor.left_wheel_tor   = left_leg.T_wheel*WHEEL_TOR;
     chassis_tor.right_wheel_tor  = -right_leg.T_wheel*WHEEL_TOR;
	 }
	 else
	 {
	   chassis_tor.left_wheel_tor   = 0;
     chassis_tor.right_wheel_tor  = 0;
	 }
	 
	left_leg.T_front_m = -leg[left][joint_1].Torque * JOINT_TOR;
	left_leg.T_back_m = -leg[left][joint_4].Torque * JOINT_TOR;
	right_leg.T_front_m = leg[right][joint_1].Torque * JOINT_TOR;
	right_leg.T_back_m = leg[right][joint_4].Torque * JOINT_TOR;
	
	chassis_tor.left_joint1_tor =limit_function( chassis_tor.left_joint1_tor,-35.0f,35.0f);
	chassis_tor.left_joint4_tor = limit_function( chassis_tor.left_joint4_tor,-35.0f,35.0f);
	chassis_tor.right_joint1_tor = limit_function( chassis_tor.right_joint1_tor,-35.0f,35.0f);
	chassis_tor.right_joint4_tor = limit_function( chassis_tor.right_joint4_tor,-35.0f,35.0f);
	chassis_tor.left_wheel_tor = limit_function( chassis_tor.left_wheel_tor,-16384,16384);
	chassis_tor.right_wheel_tor = limit_function( chassis_tor.right_wheel_tor,-16384,16384);
}


/************************************************************************状态计算函数************************************************************************/
void param_set() //参数变量赋值
{
	//腿部参数
	 left_leg.phi1 =    (90.0f - (leg[left][joint_1].Angle - LEFT_JOINT_FRONT_ANGLE_ST))*0.01745f;
	 left_leg.phi4 =    (90.0f - (leg[left][joint_4].Angle - LEFT_JOINT_BACK_ANGLE_ST))*0.01745f;
	 left_leg.phi1_w =  -leg[left][joint_1].Velocity;           
	 left_leg.phi4_w =  -leg[left][joint_4].Velocity;
	 	
	 right_leg.phi1 =   (90.0f + (leg[right][joint_1].Angle - RIGHT_JOINT_FRONT_ANGLE_ST))*0.01745f;
	 right_leg.phi4 =   (90.0f + (leg[right][joint_4].Angle - RIGHT_JOINT_BACK_ANGLE_ST))*0.01745f;
	 right_leg.phi1_w =  leg[right][joint_1].Velocity;
	 right_leg.phi4_w =  leg[right][joint_4].Velocity;
	        	
	// 机体参数
   chassis.pitch = INS.Roll*0.01745f;
   chassis.pitch_w = INS.Gyro[1];
   chassis.yaw = INS.YawTotalAngle*0.01745f;
   chassis.yaw_w = INS.Gyro[2]; 
   chassis.roll = -INS.Pitch*0.01745f;//-1.3f*0.01745f;
   chassis.roll_w = -INS.Gyro[0];
	//轮子参数
	left_leg.w_ecd =   -motor[left].speed_rpm*0.0066f;
	right_leg.w_ecd =  motor[right].speed_rpm* 0.0066f; 
	left_leg.real_T_wheel = motor[0].given_current/WHEEL_TOR;
	right_leg.real_T_wheel = motor[1].given_current*0.000009535149f;
}



 /*  ___x
 * |    1  _____  4
 * |y     /     \
 *      2 \     / 3
 *         \   /
 *          \./
 *           5
 */

//计算T1,T2
void VMC_joint_torque(LEGParam *leg)
{
	float s32 = arm_sin_f32(leg->phi3 - leg->phi2);
  float phi02 = leg->phi0 - leg->phi2;
  float phi03 = leg->phi0 - leg->phi3;
  float F_m_L = leg->F_leg * leg->leg_length;
	
	j_.j_[0] = BIG_LEG * arm_sin_f32(phi03) * arm_sin_f32(leg->phi1 - leg->phi2) / s32;
  j_.j_[1] = BIG_LEG * arm_cos_f32(phi03) * arm_sin_f32(leg->phi1 - leg->phi2) /(leg->leg_length * s32);
  j_.j_[2] = BIG_LEG * arm_sin_f32(phi02) * arm_sin_f32(leg->phi3 - leg->phi4) / s32;
  j_.j_[3] = BIG_LEG * arm_cos_f32(phi02) * arm_sin_f32(leg->phi3 - leg->phi4) /(leg->leg_length * s32);

  if((leg->leg_length * s32) != 0)
	{
   leg->T_front = (BIG_LEG * arm_sin_f32(leg->phi1 - leg->phi2) * (leg->T_hip * arm_cos_f32(phi03) + F_m_L * arm_sin_f32(phi03))) / (leg->leg_length * s32);   //T1
   leg->T_back = (BIG_LEG * arm_sin_f32(leg->phi3 - leg->phi4) * (leg->T_hip * arm_cos_f32(phi02) + F_m_L * arm_sin_f32(phi02))) / (leg->leg_length * s32);  //T2
	}
	else
	{
	 leg->T_front = 0;   //T1
   leg->T_back = 0;  //T2
	}
}
  

//计算phi2_w,phi0_w,theta_w,leg_length_dot,height_v
void VMC_leg(LEGParam *leg , ChassisParam *chassis)
{
	float xD, yD, xB, yB, xC, yC, BD, A0, B0, A1, d_xB, d_yB;
	leg->coord[Xd] = xD = JOINT_DISTANCE + BIG_LEG*arm_cos_f32(leg->phi4);
	leg->coord[Yd] = yD = BIG_LEG*arm_sin_f32(leg->phi4);
	leg->coord[Xb] = xB = BIG_LEG*arm_cos_f32(leg->phi1);
	leg->coord[Yb] = yB = BIG_LEG*arm_sin_f32(leg->phi1);
	BD = powf(leg->coord[Xd] - leg->coord[Xb] , 2) + powf(leg->coord[Yd] - leg->coord[Yb] , 2);
	A0 = 2 * SMALL_LEG * (leg->coord[Xd] - leg->coord[Xb]);
  B0 = 2 * SMALL_LEG * (leg->coord[Yd] - leg->coord[Yb]);
	leg->phi2 = 2 * atan2f(B0 + sqrt(powf(A0, 2) + powf(B0, 2) - powf(BD, 2)), A0 + BD);
	leg->coord[Xc] = xC = xB + SMALL_LEG * arm_cos_f32(leg->phi2);
  leg->coord[Yc] = yC = yB + SMALL_LEG * arm_sin_f32(leg->phi2);
	
	leg->phi0 = atan2f(yC, xC - JOINT_DISTANCE / 2);
	if(leg == &left_leg)
	leg->leg_length = sqrt(powf(xC - JOINT_DISTANCE / 2, 2) + powf(yC, 2)) + LEG_LENGTH_OFFECT;
	else leg->leg_length = sqrt(powf(xC - JOINT_DISTANCE / 2, 2) + powf(yC, 2));
	leg->phi3 = atan2f(yC - yD, xC - xD);
	
	if(leg->phi0>=-180*0.01745f && leg->phi0<=-90*0.01745f)// 确定方向--杆和垂直方向的夹角
	{
		 leg->theta = -leg->phi0 - 1.5f * PI - chassis->pitch; 
	}
	else
	{
		 leg->theta = -leg->phi0 + 0.5f * PI - chassis->pitch;
	}

  leg->height = leg->leg_length * arm_cos_f32(leg->theta);  //腿的垂直长度

  //matlab精确求解d_L0和phi0_w
	A1 = (BIG_LEG * leg->phi1_w * arm_sin_f32(leg->phi1 - leg->phi3) + BIG_LEG * leg->phi4_w * arm_sin_f32(leg->phi3 - leg->phi4))/arm_sin_f32(leg->phi3 - leg->phi2);
  d_xB = -BIG_LEG * leg->phi1_w * arm_sin_f32(leg->phi1);
	d_yB = BIG_LEG * leg->phi1_w * arm_cos_f32(leg->phi1);
  leg->leg_length_dot = (yC*(d_yB + A1*arm_cos_f32(leg->phi2)) + xC*(d_xB - A1*arm_sin_f32(leg->phi2)))/leg->leg_length;
	leg->phi0_w = (xC*(d_yB + A1*arm_cos_f32(leg->phi2)) - yC*(d_xB - A1*arm_sin_f32(leg->phi2)))/(leg->leg_length*leg->leg_length);
  leg->theta_w = -(leg->phi0_w + chassis->pitch_w);
	leg->leg_length_ddot = (leg->leg_length_dot - leg->last_leg_length_dot)/0.001f;
  leg->theta_w_dot = (leg->theta_w - leg->last_theta_w)/0.001f;
	leg->height_v = leg->leg_length_dot * arm_cos_f32(leg->theta) - leg->leg_length * arm_sin_f32(leg->theta) * leg->theta_w;
	if(leg == &left_leg)
	{
		chassis_Filter_Data.left_height_v = leg->height_v;
	  leg->leg_length_ddot = KalmanFilter( &kalman_left_leg_length_ddot , leg->leg_length_ddot);
	  leg->theta_w_dot = KalmanFilter( &kalman_left_theta_w_dot , leg->theta_w_dot);
		leg->height_v = KalmanFilter( &kalman_left_height_v , leg->height_v);
		chassis_Filter_Data.left_theta_w = KalmanFilter( &kalman_left_theta_w , leg->theta_w);
	}
	else if(leg == &right_leg)
	{
		chassis_Filter_Data.right_height_v = leg->height_v;
		leg->leg_length_ddot = KalmanFilter( &kalman_right_leg_length_ddot , leg->leg_length_ddot);
	  leg->theta_w_dot = KalmanFilter( &kalman_right_theta_w_dot , leg->theta_w_dot);
		leg->height_v = KalmanFilter( &kalman_right_height_v , leg->height_v);
		chassis_Filter_Data.right_theta_w = KalmanFilter( &kalman_right_theta_w , leg->theta_w);
	}
	
  leg->z_w_ddot = INS.MotionAccel_n[Z] - leg->leg_length_ddot * arm_cos_f32(leg->theta)   //用来计算轮子的竖直加速度
	              + 2.0f * leg->leg_length_dot * leg->theta_w * arm_sin_f32(leg->theta) 
								+ leg->leg_length * leg->theta_w_dot * arm_cos_f32(leg->theta) 
								+ leg->theta * powf(leg->theta_w, 2) * arm_sin_f32(leg->theta);						
	
	leg->last_leg_length_dot = leg->leg_length_dot;//记录上次的值
	leg->last_theta_w = leg->theta_w;
}




//离地检测
bool if_off_groud(LEGParam *leg)
{
	float mea_F_,mea_Tp_,p_;
	float det = j_.j_[0] * j_.j_[3] - j_.j_[1] * j_.j_[2];
  j_.inv_j_[0] = j_.j_[3] / det;
  j_.inv_j_[1] = -j_.j_[1] / det;
  j_.inv_j_[2] = -j_.j_[2] / det;
  j_.inv_j_[3] = j_.j_[0] / det;

  mea_F_ = j_.inv_j_[0] * leg->T_front_m + j_.inv_j_[1] * leg->T_back_m;
  mea_Tp_ = j_.inv_j_[2] * leg->T_front_m + j_.inv_j_[3] * leg->T_back_m;
  p_ = mea_F_ * arm_cos_f32(leg->theta) + mea_Tp_ * arm_sin_f32(leg->theta) / leg->leg_length;
	leg->measure_F = p_;
	leg->measure_zw =  (M_WHEEL) * (9.8f + leg->z_w_ddot); 
	
	if(leg == &left_leg)
    leg->leg_F_N = p_ + (M_WHEEL) * (9.8f + leg->z_w_ddot) + left_leg.spring_leg_F + chassis.FN_yaw/arm_cos_f32(leg->theta);
	else if(leg == &right_leg)
		leg->leg_F_N = p_ + (M_WHEEL) * (9.8f + leg->z_w_ddot) + right_leg.spring_leg_F - chassis.FN_yaw/arm_cos_f32(leg->theta);
	 
//	if(get_contact_weight(leg)<0.15f || INS.MotionAccel_n[Z] < -6.0f )
//	 return 1;
//	else 
//	 return 0;
	
	if(leg->leg_F_N < 25.0f  || INS.MotionAccel_n[Z] < -6.0f)
	{
		return 1;
	}
	else 
	{
    return 0;
	}  
}
 
// 计算着地概率 (0.0f 到 1.0f)
float get_contact_weight(LEGParam *leg) 
{
    // ... 前面的动力学解算 leg_F_N 保持不变 ...
    
    float F_th = 25.0f; // 临界受力
    float k = 0.2f;     // 平滑系数，k越小越平滑，k越大越像开关
    
    // 快速 Sigmoid 逼近或直接用 math.h 的 exp
    float w = 1.0f / (1.0f + expf(-k * (leg->leg_F_N - F_th)));
    return w; 
}


//气弹簧推力计算
 void FN_spring(LEGParam *leg)
{
	float s2=0.05f, l1=BIG_LEG, l2=SMALL_LEG, l3=0.0475f,s1=0,ls=0;
	float phi_1=1.2217f, phi_3=0, Fs=330.0f, phi_s=0;
  s1 = sqrt(l1*l1+l3*l3-2*l1*l3*arm_cos_f32(phi_1));//0.2037f;	
	phi_s = fabs(asinf(l3/s1*arm_sin_f32(phi_1)));//0.2209f;
	phi_3 = fabs(acosf((l1*l1+l2*l2-leg->leg_length*leg->leg_length)/(2*l1*l2))) + 0.1404f;
	ls = sqrt(s1*s1+s2*s2-2*s1*s2*arm_cos_f32(phi_3 - phi_s));
	leg->spring_leg_F = Fs*( s1*s2*arm_sin_f32(phi_3 - phi_s)*leg->leg_length )/( l1*l2*arm_sin_f32(phi_3)*ls );
	if(leg == &left_leg)
	leg->spring_leg_F = KalmanFilter( &kalman_left_leg_F , leg->spring_leg_F);
	else if(leg == &right_leg)
	leg->spring_leg_F = KalmanFilter( &kalman_right_leg_F , leg->spring_leg_F);
	
} 

  float offset_x=0,offset_z=0;
	float V_wl=0,V_wr=0;
//打滑检测
void speed_slip_detect()
{

	offset_x = -INS.Gyro[Y]*INS.Gyro[Y]*CENTER_IMU_W - INS.Gyro[Z]*INS.Gyro[Z]*CENTER_IMU_W - INS.dgyro[Z]*CENTER_IMU_L - INS.dgyro[Y]*CENTER_IMU_H; 
	offset_z = 0;//-INS.Gyro[X]*INS.Gyro[X]*CENTER_IMU_H - INS.Gyro[Y]*INS.Gyro[Y]*CENTER_IMU_H - INS.dgyro[X]*CENTER_IMU_L + INS.dgyro[Y]*CENTER_IMU_W;
	//修正轮子速度
	 left_leg.wheel_w = left_leg.w_ecd - left_leg.phi0_w - chassis.pitch_w;   
   right_leg.wheel_w = right_leg.w_ecd - right_leg.phi0_w - chassis.pitch_w;
	
	//以轮子为基点,计算机体两侧髋关节处的速度
	
  left_leg.body_v = left_leg.wheel_w * WHEEL_RADIUS + left_leg.leg_length * left_leg.theta_w* arm_cos_f32(left_leg.theta) + left_leg.leg_length_dot* arm_sin_f32(left_leg.theta);
  right_leg.body_v = right_leg.wheel_w * WHEEL_RADIUS + right_leg.leg_length * right_leg.theta_w* arm_cos_f32(left_leg.theta) + right_leg.leg_length_dot * arm_sin_f32(right_leg.theta);
//	left_leg.body_v = left_leg.w_ecd * WHEEL_RADIUS;
//	right_leg.body_v = right_leg.w_ecd * WHEEL_RADIUS;
  chassis.measure_chassis_v = (left_leg.body_v + right_leg.body_v) / 2; // 机体水平为两侧速度的平均值
	
	V_wl = INS.Gyro[2]*(0.5f*WHEEL_DISTANCE) + left_leg.body_v;
	V_wr = -INS.Gyro[2]*(0.5f*WHEEL_DISTANCE) + right_leg.body_v;
	if(fabs(V_wl - V_wr) > 0.5f)
		chassis.chassis_flag.if_slipping = 1; 
	else
		chassis.chassis_flag.if_slipping = 0;
	
	//卡尔曼融合加速度计测量速度
	 static float k, prior, measure, cov ,b;
	 chassis.accel_last = chassis.accel;
	 KalmanFilter(&kalman_motion_accel_x,INS.MotionAccel_b[X]);
	 KalmanFilter(&kalman_motion_accel_z,INS.MotionAccel_b[Z]);
	 chassis.accel =  (-kalman_motion_accel_x.X_now - offset_x)*cos(chassis.pitch) - (kalman_motion_accel_z.X_now - offset_z)*sin(chassis.pitch) ;//陀螺仪加速度
	if(fabs(chassis.accel) < 0.3f)//消除加速度零漂值
	{
	  chassis.accel =0;
	}
   b = (chassis.accel_last + chassis.accel) / 2.0f;    // 加速度梯形积分
   prior = chassis.chassis_v + b * chassis_delta; // x' = Fx + Bu,先验
   measure = chassis.measure_chassis_v;
   cov = chassis.chassis_v_cov + VEL_PROCESS_NOISE * chassis_delta; // P' = P + Q ,先验协方差
   chassis.chassis_v_cov = cov;               //协方差更新
	 if(chassis.chassis_flag.if_slipping == 0 && if_off_groud(&right_leg)==0 && if_off_groud(&left_leg)==0)
   k = cov / (cov + VEL_MEASURE_NOISE);     // K = P'/(P'+R),卡尔曼增益
	 else
	 k = cov / (cov + VEL_MEASURE_NOISE_SLIP);     // K = P'/(P'+R),卡尔曼增益(打滑)
   chassis.chassis_v = prior + k * (measure - prior); // x^ = x'+K(z-x'),后验估计
   chassis.chassis_v_cov *= (1 - k);                  // P^ = (1-K)P',后验协方差
	 limit_function(chassis.chassis_v_cov, 0.01, 100);   // 协方差限幅 
	 //chassis.distance += chassis.chassis_v*chassis_delta;   //实际位移
	 
}


  

//失控检测
bool if_out_of_control()
{
	static float out_time=0,now_time=0;
	now_time=HAL_GetTick()/1000.0f;
 if((fabs(chassis.roll) >= (30*0.01745f)    
	 || fabs(chassis.pitch) >= (28*0.01745f) 
	 || fabs(left_leg.theta - right_leg.theta)>40.0f*0.01745f 
   || ((left_leg.theta/0.01745f) < -60.0f || (left_leg.theta/0.01745f) > 80.0f) || ((right_leg.theta/0.01745f) < -60.0f || (right_leg.theta/0.01745f) > 80.0f))  
//   || (fabs(chassis.chassis_v)<2.5f)
	 && mode.chassis_state != CHASSIS_WEAK && mode.chassis_state != CHASSIS_STAND && out_time == 0)
	{
		out_time=HAL_GetTick()/1000.0f;
//		chassis.chassis_flag.if_enable = 0;
		return 1;
	}
	else 
	{
		if(now_time - out_time >= 0.1f)
		{
		  out_time = 0;
		  return 0;
		}
		else
		{
//		  chassis.chassis_flag.if_enable = 0;
		  return 1;
		}
	}
}

/***************************************************************限幅函数*********************************************************************/


//斜坡处理
float slope_limit(float cur_speed, float speed_ref ,float limit)                 
{
    if(fabs(cur_speed - speed_ref) >= limit)
    {
            if (cur_speed > speed_ref)
            {
                speed_ref = cur_speed - limit;
            }
            if (cur_speed < speed_ref)
            {
                speed_ref = cur_speed + limit;
            }
    }			  
    return speed_ref;
}


//加速度限制
float limit_add_speed(float cur_speed, float speed_ref)                 
{
    if(fabs(cur_speed - speed_ref) >= speed_limit())
    {
            if (cur_speed > speed_ref)
            {
                speed_ref = cur_speed - speed_limit();
            }
            if (cur_speed < speed_ref)
            {
                speed_ref = cur_speed + speed_limit();
            }
    }			  
    return speed_ref;
}


//加速度限制赋值
float speed_limit()                
{		
	float limit_speed;
	if(mode.chassis_state == CHASSIS_FOLLOW)
	{
		if(chassis.chassis_flag.if_super_warning == 0)
		{
	   if(chassis.remote.rc_ctrl_key_v == 1)
	   limit_speed = CHASSIS_SPEED_LIMIT_FLY; 
		 else if(chassis.remote.rc_ctrl_key_shift == 1&&chassis.remote.rc_ctrl_key_d==1)
	   limit_speed = CHASSIS_SPEED_LIMIT_SHIFT; 
		 else limit_speed = CHASSIS_SPEED_LIMIT_NORMAL; 
	  }
		else
		{
		  limit_speed = 0.6f; 
		}
	}
	else if(mode.chassis_state == CHASSIS_TOP)
	limit_speed = CHASSIS_SPEED_LIMIT_TOP; 
	return limit_speed;
}

//限幅函数
float limit_function(float sum,float min,float max)
{
	if(sum>=max)
		sum = max;
	if(sum<=min) 
		sum = min;
	return sum;
}
	 
bool if_leg_same_side()
{
  if(left_leg.theta * right_leg.theta >= 0)
		return 1;
	else
		return 0;
}


float chassis_top_w()
{
	float chassis_w=0;
  if(robot_status.chassis_power_limit <= 50)
		chassis_w = TARGER_TOP_SPEED_45;
	else if(robot_status.chassis_power_limit > 50 && robot_status.chassis_power_limit <= 60)
		chassis_w = TARGER_TOP_SPEED_50;
	else if(robot_status.chassis_power_limit > 60 && robot_status.chassis_power_limit <= 70)
		chassis_w = TARGER_TOP_SPEED_55;
	else if(robot_status.chassis_power_limit > 70)
		chassis_w = TARGER_TOP_SPEED_60;
	
	return chassis_w;
}

float chassis_power_v()
{
	float chassis_v=0;
  if(USART_Rx_data.rc_ctrl_key_v ==1)   
		chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_F;     //跳台阶速度  f
	else if(USART_Rx_data.rc_ctrl_key_shift ==1 && USART_Rx_data.rc_ctrl_key_r == 0 && USART_Rx_data.rc_ctrl_key_d == 0)
	{
		if(robot_status.chassis_power_limit <= 50)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_45;
		else if(robot_status.chassis_power_limit > 50 && robot_status.chassis_power_limit <= 60)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_50;
		else if(robot_status.chassis_power_limit > 60 && robot_status.chassis_power_limit <= 70)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_55;
		else if(robot_status.chassis_power_limit > 70)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_60;
	}
	else if(USART_Rx_data.rc_ctrl_key_shift ==1 && USART_Rx_data.rc_ctrl_key_r == 0 && USART_Rx_data.rc_ctrl_key_d ==1)
		chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_SHIFT;  //飞坡速度  shift + d
	else if(USART_Rx_data.rc_ctrl_key_shift ==1 && USART_Rx_data.rc_ctrl_key_r == 1)
		chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_SHIFT_R; //下台阶速度  shift +r
	else 
	{
		if(robot_status.chassis_power_limit <= 50)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_45;
		else if(robot_status.chassis_power_limit > 50 && robot_status.chassis_power_limit <= 60)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_50;
		else if(robot_status.chassis_power_limit > 60 && robot_status.chassis_power_limit <= 70)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_55;
		else if(robot_status.chassis_power_limit > 70)
			chassis_v = KEY_CHASSIS_V_ASSIGN_RATIO_60;
	}
	return chassis_v;
}

/**************************************************************************滤波器**********************************************************************************/
#define MVF_LENGTH 15	//滑动平均滤波器长度
float moving_average_filtre_ROLl(float xn)
{
  static int index = -1;
  static float buffer[MVF_LENGTH];
  static float sum = 0;
  float yn = 0;
  int i = 0;
  if(index == -1)
  {
	//初始化
    for(i = 0; i <MVF_LENGTH; i++)
    {
      buffer[i] = xn;
    }
    sum = xn*MVF_LENGTH;
    index = 0;
  }
  else
  {
    sum -= buffer[index];
    buffer[index] = xn;
    sum += xn;
    index++;
    if(index >= MVF_LENGTH)
    {
      index = 0;
    }
  }
  yn = sum/MVF_LENGTH;
  return yn;
}

void chassis_Filter()
{
   chassis_Filter_Data.chassis_roll = moving_average_filtre_ROLl(chassis.roll);

}
