#include "mode_task.h"
#include "gimbal_task.h"
#include "cmsis_os.h"
#include "bsp_dwt.h"
#include "ins_task.h"
#include "config.h"
#include "remote_control.h"
#include "vision_task.h"
#include "lowpass.h"
#include "kalman.h"
#include "can_receive.h"
#include "bsp_transmit.h"
#include "SMC.h" 

/***************************************************陀螺仪方向未改***************************************************/
GIMBAL_t GIMBAL;
uint32_t gimbal_time = 0;
FTSMC_struct_t FTSMC_yaw;
FTSMC_struct_t FTSMC_pitch;

FTSMC_struct_t FTSMC_vision_yaw;
FTSMC_struct_t FTSMC_vision_pitch;

FTSMC_struct_t FTSMC_vision_yaw_guard;
FTSMC_struct_t FTSMC_vision_pitch_guard;

feedforward_control_t yaw_forward;
feedforward_control_t pitch_forward;

feedforward_control_t yaw_vision_forward;
feedforward_control_t pitch_vision_forward;

feedforward_control_t yaw_vision_forward_guard;
feedforward_control_t pitch_vision_forward_guard;

feedforward_control_t yaw_vision_forward_mechanism;
feedforward_control_t pitch_vision_forward_mechanism;

vision_feedforward_control_t yaw_vision_forward_V;
vision_feedforward_control_t pitch_vision_forward_V;

vision_feedforward_control_t yaw_vision_forward_V_GUARD;
vision_feedforward_control_t pitch_vision_forward_V_GUARD;

vision_feedforward_control_t yaw_vision_forward_mechanism_V;
vision_feedforward_control_t pitch_vision_forward_mechanism_V;

vision_feedforward_control_t yaw_vision_forward_a;
vision_feedforward_control_t pitch_vision_forward_a;

vision_feedforward_control_t yaw_vision_forward_a_GUARD;
vision_feedforward_control_t pitch_vision_forward_a_GUARD;

vision_feedforward_control_t yaw_vision_forward_mechanism_a;
vision_feedforward_control_t pitch_vision_forward_mechanism_a;

first_order_filter_type_t pitch_lowpass_key,yaw_lowpass_key;
float low_pass_yaw_key_num[1] = {LowPass_YAW_KEY_NUM};
float low_pass_pitch_key_num[1] = {LowPass_PITCH_KEY_NUM};

extKalman_t key_yaw;
extKalman_t key_pitch;

extKalman_t vision_yaw;
extKalman_t vision_pitch;

extKalman_t FTSMC_yaw_v;
extKalman_t FTSMC_yaw_a;

extKalman_t FTSMC_pitch_v;
extKalman_t FTSMC_pitch_a;

 pid_struct_t pid_angle_yaw,pid_angle_pitch;   //无视觉pid
 pid_struct_t pid_speed_yaw,pid_speed_pitch;
 
 pid_struct_t pid_angle_yaw_vision_armor,pid_angle_pitch_vision_armor;  //装甲板自瞄pid
 pid_struct_t pid_speed_yaw_vision_armor,pid_speed_pitch_vision_armor;

 pid_struct_t pid_angle_yaw_vision_mechanism,pid_angle_pitch_vision_mechanism;  //打符pid
 pid_struct_t pid_speed_yaw_vision_mechanism,pid_speed_pitch_vision_mechanism;
 
float yaw_forward_chassis=0,pitch_forward_chassis=0;

 void StartGIMBALTask(void const * argument)
{  
	gimbal_task_init();
	vTaskDelay(10);
  for(;;)
  {
		chassis_angle_std();
		if(mode.controls_state == controller)
		{
		  gimbal_mode_rc();
		}
		else if(mode.controls_state == keyboart)
		{
		  gimbal_mode_key();
		}
		gimbal_task_pid_calc();
		task_time_delta.gimbal_delta = DWT_GetDeltaT(&gimbal_time);
    vTaskDelay(1);
	}
}

void gimbal_task_init(void)
{
	GIMBAL.yaw_cal_mecheism_angle = -0.0f;
	GIMBAL.pitch_cal_mecheism_angle = 0.0f;
	GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT;
	GIMBAL.last_gimbal_mode = GIMBAL_NORMAL;
	GIMBAL.IF_FOLLOW_ALLOW = 1;
	GIMBAL.IF_MIDDLE = 0;
	GIMBAL.IF_READY = 0;
	GIMBAL.IF_TURN_OVER = 1;
	GIMBAL.IF_TURN = 0;
	GIMBAL.pid_pitch_speed_out=0;
	GIMBAL.yaw_tar= INS.YawTotalAngle;
	GIMBAL.pitch_tar = INS.Pitch;
	
	KalmanCreate(&key_yaw, 0.1, 200);
	KalmanCreate(&key_pitch, 0.1, 200);
	 
	KalmanCreate(&vision_yaw, 0.1, 150);
	KalmanCreate(&vision_pitch, 0.1, 150);
	
	KalmanCreate(&FTSMC_yaw_v, 0.1, 200);
	KalmanCreate(&FTSMC_yaw_a, 0.1, 200);
	
	KalmanCreate(&FTSMC_pitch_v, 0.1, 200);
	KalmanCreate(&FTSMC_pitch_a, 0.1, 200);
			
	first_order_filter_init( &yaw_lowpass_key, LowPass_YAW_KEY_TIME, low_pass_yaw_key_num);
	first_order_filter_init( &pitch_lowpass_key,LowPass_PITCH_KEY_TIME,low_pass_pitch_key_num);
	
	feedforward_control_init(&yaw_forward , NORMAL_YAW_ALPHA,NORMAL_YAW_BELTA,NORMAL_YAW_OUTMAX);        //键鼠跟随前馈
	feedforward_control_init(&pitch_forward , NORMAL_PITCH_ALPHA,NORMAL_PITCH_BELTA,NORMAL_PITCH_OUTMAX);
	
//	feedforward_control_init(&yaw_vision_forward , VISION_YAW_ALPHA,VISION_YAW_BELTA,VISION_YAW_OUTMAX);
//	feedforward_control_init(&pitch_vision_forward , VISION_PITCH_ALPHA,VISION_PITCH_BELTA,VISION_PITCH_OUTMAX);
//	
	feedforward_control_init(&yaw_vision_forward_mechanism , VISION_YAW_ALPHA_MECHANIASM,VISION_YAW_BELTA_MECHANIASM,VISION_YAW_OUTMAX_MECHANIASM);          //打符普通视觉前馈
	feedforward_control_init(&pitch_vision_forward_mechanism , VISION_PITCH_ALPHA_MECHANIASM,VISION_PITCH_BELTA_MECHANIASM,VISION_PITCH_OUTMAX_MECHANIASM);

	vision_feedforward_control_init(&yaw_vision_forward_V , VISION_YAW_ALPHA_V,VISION_YAW_BELTA_V,VISION_YAW_OUTMAX_V);                //装甲板视觉速度前馈
	vision_feedforward_control_init(&pitch_vision_forward_V , VISION_PITCH_ALPHA_V,VISION_PITCH_BELTA_V,VISION_PITCH_OUTMAX_V);
	
	vision_feedforward_control_init(&yaw_vision_forward_V_GUARD , VISION_YAW_ALPHA_V_GUARD ,VISION_YAW_BELTA_V_GUARD ,VISION_YAW_OUTMAX_V_GUARD);            //装甲板陀螺视觉速度前馈
	vision_feedforward_control_init(&pitch_vision_forward_V_GUARD , VISION_PITCH_ALPHA_V_GUARD ,VISION_PITCH_BELTA_V_GUARD ,VISION_PITCH_OUTMAX_V_GUARD);
	
	vision_feedforward_control_init(&yaw_vision_forward_mechanism_V , VISION_YAW_ALPHA_MECHANIASM_V,VISION_YAW_BELTA_MECHANIASM_V,VISION_YAW_OUTMAX_MECHANIASM_V);          //打符视觉速度前馈
	vision_feedforward_control_init(&pitch_vision_forward_mechanism_V , VISION_PITCH_ALPHA_MECHANIASM_V,VISION_PITCH_BELTA_MECHANIASM_V,VISION_PITCH_OUTMAX_MECHANIASM_V);
	
	vision_feedforward_control_init(&yaw_vision_forward_a , VISION_YAW_ALPHA_A,VISION_YAW_BELTA_A,VISION_YAW_OUTMAX_A);          //装甲板视觉加速度前馈
	vision_feedforward_control_init(&pitch_vision_forward_a , VISION_PITCH_ALPHA_A,VISION_PITCH_BELTA_A,VISION_PITCH_OUTMAX_A);
	
	vision_feedforward_control_init(&yaw_vision_forward_a_GUARD , VISION_YAW_ALPHA_A_GUARD ,VISION_YAW_BELTA_A_GUARD ,VISION_YAW_OUTMAX_A_GUARD);        //装甲板陀螺视觉前馈
	vision_feedforward_control_init(&pitch_vision_forward_a_GUARD , VISION_PITCH_ALPHA_A_GUARD ,VISION_PITCH_BELTA_A_GUARD ,VISION_PITCH_OUTMAX_A_GUARD);
	
	vision_feedforward_control_init(&yaw_vision_forward_mechanism_a , VISION_YAW_ALPHA_MECHANIASM_A,VISION_YAW_BELTA_MECHANIASM_A,VISION_YAW_OUTMAX_MECHANIASM_A);       //打符视觉加速度前馈
	vision_feedforward_control_init(&pitch_vision_forward_mechanism_a , VISION_PITCH_ALPHA_MECHANIASM_A,VISION_PITCH_BELTA_MECHANIASM_A,VISION_PITCH_OUTMAX_MECHANIASM_A);
	
	FTSMC_init(&FTSMC_yaw,  //结构体               Y1 > Y2 , 1 < Y2 < 2
	              70,//float A,            //大误差收敛速度        
                1,//float B,            //小误差收敛速度        
	              1.5f,//float Y1,           //大误差非线性强度          
                1.3f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
                7000.0f,//float K1,           //抗扰动能力    
                120000,//float K2,           //趋近速度/平滑性       
								0.0001f,//float phi,          //饱和函数厚度
								7.0f,        //输入限幅
								0.001f,    //误差下限
								0.0000222f,            //惯量
								0.001f,     //运行时间间隔  
								0,
								0,
								&FTSMC_yaw_v,
								&FTSMC_yaw_a);              
		
	FTSMC_init(&FTSMC_pitch,  //结构体               Y1 > Y2 , 1 < Y2 < 2
						50,//float A,            //大误差收敛速度        
						1,//float B,            //小误差收敛速度        
						1.5f,//float Y1,           //大误差非线性强度          
						1.1f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
						6000.0f,//float K1,           //抗扰动能力    
						100000,//float K2,           //趋近速度/平滑性       
						0.0001f,//float phi,          //饱和函数厚度
						7.0f,        //输入限幅
						0.001f,    //误差下限
						0.0000222f,            //惯量
						0.001f,      //运行时间间隔  
						0,
						0,
						&FTSMC_pitch_v,
						&FTSMC_pitch_a);           

	FTSMC_init(&FTSMC_vision_yaw,  //结构体               Y1 > Y2 , 1 < Y2 < 2
						120,//float A,            //大误差收敛速度        
						1,//float B,            //小误差收敛速度        
						1.5f,//float Y1,           //大误差非线性强度          
						1.3f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
						13000.0f,//float K1,           //抗扰动能力    
						80000,//float K2,           //趋近速度/平滑性       
						0.1f*0.01745f,//float phi,          //饱和函数厚度
						4.0f,        //输入限幅
						0.001f,    //误差下限
						0.0000222f,            //惯量
						0.001f,               //运行时间间隔
						0.0f,
						1.0f,
						0,
						0);  

	 FTSMC_init(&FTSMC_vision_pitch,  //结构体               Y1 > Y2 , 1 < Y2 < 2
						150,//float A,            //大误差收敛速度        
						1,//float B,            //小误差收敛速度        
						1.5f,//float Y1,           //大误差非线性强度          
						1.3f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
						11000.0f,//float K1,           //抗扰动能力    
						80000,//float K2,           //趋近速度/平滑性       
						0.1f*0.01745f,//float phi,          //饱和函数厚度
						4.0f,        //输入限幅
						0.001f,    //误差下限
						0.0000222f,            //惯量
						0.001f,      //运行时间间隔  
						0.3f,
						2.0f,
						0,
						0);     

	FTSMC_init(&FTSMC_vision_yaw_guard,  //结构体               Y1 > Y2 , 1 < Y2 < 2
						120,//float A,            //大误差收敛速度        
						1,//float B,            //小误差收敛速度        
						1.5f,//float Y1,           //大误差非线性强度          
						1.3f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
						7000.0f,//float K1,           //抗扰动能力    //10000
						80000,//float K2,           //趋近速度/平滑性       
						0.1f*0.01745f,//float phi,          //饱和函数厚度
						3.0f,        //输入限幅
						0.001f,    //误差下限
						0.0000222f,            //惯量
						0.001f,               //运行时间间隔
						0.1f,
						2.0f,
						0,
						0);  

	 FTSMC_init(&FTSMC_vision_pitch_guard,  //结构体               Y1 > Y2 , 1 < Y2 < 2
						150,//float A,            //大误差收敛速度        
						1,//float B,            //小误差收敛速度        
						1.5f,//float Y1,           //大误差非线性强度          
						1.3f,//float Y2,           //小误差收敛速度/奇异性     越大越慢
						12000.0f,//float K1,           //抗扰动能力    //11000
						80000,//float K2,           //趋近速度/平滑性       
						0.1f*0.01745f,//float phi,          //饱和函数厚度
						6.0f,        //输入限幅
						0.001f,    //误差下限
						0.0000222f,            //惯量
						0.001f,      //运行时间间隔  
						0.2f,
						2.0f,
						0,
						0);  
							
	//无视觉  
	//yaw
	pid_init(&pid_angle_yaw ,PID_GIMBAL_YAW_ANGLE_KP ,PID_GIMBAL_YAW_ANGLE_KI ,PID_GIMBAL_YAW_ANGLE_KD ,PID_GIMBAL_YAW_ANGLE_IBAND ,PID_GIMBAL_YAW_ANGLE_IMAX ,PID_GIMBAL_YAW_ANGLE_MAX);                   
	pid_init(&pid_speed_yaw ,PID_GIMBAL_YAW_SPEED_KP ,PID_GIMBAL_YAW_SPEED_KI ,PID_GIMBAL_YAW_SPEED_KD ,0 ,PID_GIMBAL_YAW_SPEED_IMAX , PID_GIMBAL_YAW_SPEED_MAX);
	//pitch
	pid_init(&pid_angle_pitch,PID_GIMBAL_PITCH_ANGLE_KP	,PID_GIMBAL_PITCH_ANGLE_KI ,PID_GIMBAL_PITCH_ANGLE_KD ,0 ,PID_GIMBAL_PITCH_ANGLE_IMAX ,PID_GIMBAL_PITCH_ANGLE_MAX);     
	pid_init(&pid_speed_pitch,PID_GIMBAL_PITCH_SPEED_KP ,PID_GIMBAL_PITCH_SPEED_KI ,PID_GIMBAL_PITCH_SPEED_KD ,0 ,PID_GIMBAL_PITCH_SPEED_IMAX ,PID_GIMBAL_PITCH_SPEED_MAX);
	
	//视觉(装甲板)
	//yaw
	pid_init(&pid_angle_yaw_vision_armor ,PID_VISION_YAW_ANGLE_KP ,PID_VISION_YAW_ANGLE_KI ,PID_VISION_YAW_ANGLE_KD ,PID_VISION_PITCH_ANGLE_IBanD ,PID_VISION_YAW_ANGLE_IMAX ,PID_VISION_YAW_ANGLE_MAX);                   
	pid_init(&pid_speed_yaw_vision_armor ,PID_VISION_YAW_SPEED_KP ,PID_VISION_YAW_SPEED_KI ,PID_VISION_YAW_SPEED_KD ,0 ,PID_VISION_YAW_SPEED_IMAX , PID_VISION_YAW_SPEED_MAX);
	//pitch
	pid_init(&pid_angle_pitch_vision_armor,PID_VISION_PITCH_ANGLE_KP	,PID_VISION_PITCH_ANGLE_KI ,PID_VISION_PITCH_ANGLE_KD ,0 ,PID_VISION_PITCH_ANGLE_IMAX ,PID_VISION_PITCH_ANGLE_MAX);
	pid_init(&pid_speed_pitch_vision_armor,PID_VISION_PITCH_SPEED_KP  ,PID_VISION_PITCH_SPEED_KI ,PID_VISION_PITCH_SPEED_KD ,0 ,PID_VISION_PITCH_SPEED_IMAX ,PID_VISION_PITCH_SPEED_MAX);
	//视觉(打符)
	//yaw
	pid_init(&pid_angle_yaw_vision_mechanism ,PID_VISION_YAW_ANGLE_MECHANISM_KP ,PID_VISION_YAW_ANGLE_MECHANISM_KI ,PID_VISION_YAW_ANGLE_MECHANISM_KD ,0 ,PID_VISION_YAW_ANGLE_MECHANISM_IMAX ,PID_VISION_YAW_ANGLE_MECHANISM_MAX);                   
	pid_init(&pid_speed_yaw_vision_mechanism,PID_VISION_YAW_SPEED_MECHANISM_KP ,PID_VISION_YAW_SPEED_MECHANISM_KI ,PID_VISION_YAW_SPEED_MECHANISM_KD ,0 ,PID_VISION_YAW_SPEED_MECHANISM_IMAX , PID_VISION_YAW_SPEED_MECHANISM_MAX);
	//pitch
	pid_init(&pid_angle_pitch_vision_mechanism,PID_VISION_PITCH_ANGLE_MECHANISM_KP	,PID_VISION_PITCH_ANGLE_MECHANISM_KI ,PID_VISION_PITCH_ANGLE_MECHANISM_KD ,0 ,PID_VISION_PITCH_ANGLE_MECHANISM_IMAX ,PID_VISION_PITCH_ANGLE_MECHANISM_MAX);
	pid_init(&pid_speed_pitch_vision_mechanism,PID_VISION_PITCH_SPEED_MECHANISM_KP  ,PID_VISION_PITCH_SPEED_MECHANISM_KI ,PID_VISION_PITCH_SPEED_MECHANISM_KD ,0 ,PID_VISION_PITCH_SPEED_MECHANISM_IMAX ,PID_VISION_PITCH_SPEED_MECHANISM_MAX);
}
  

void gimbal_task_pid_calc(void)
{	
	 if(USART_Rx_data.if_chassis_top == 1)
	 {
		 yaw_forward_chassis = GIMBAL.chassis_yaw_forward_w/15.0f;
//		 pitch_forward_chassis = -GIMBAL.kalman_chassis_pitch_forward_w*10.0f;
//		   yaw_forward_chassis = GIMBAL.chassis_yaw_forward_w*arm_cos_f32((yaw_dm.Angle - GIMBAL.chassis_follow_yaw)*0.01745f + VISION_PHI)*VISION_R/Rx_Vision_Message.distance + GIMBAL.chassis_yaw_forward_w/30.0f;
	 }
	 else
	 { 
		 yaw_forward_chassis = 0;
		 pitch_forward_chassis = 0;
	 }
			 
	if(mode.gimbal_state == GIMBAL_WEAK)
	{
	  GIMBAL.pid_yaw_speed_out = 0;
	  GIMBAL.pid_pitch_speed_out = 0;
	}
	else if( mode.gimbal_state == GIMBAL_READY)  //回正pid
	{
	  													 pid_calc(&pid_angle_yaw, yaw_dm.Angle, GIMBAL.yaw_tar) ;
		GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw, INS.Gyro[2],pid_angle_yaw.output);
		
																 pid_calc(&pid_angle_pitch, GIMBAL.pitch_tar, pitch_dm.Angle);
                                 pid_calc(&pid_speed_pitch, -INS.Gyro[1], pid_angle_pitch.output);
		if( pid_speed_pitch.output < -2.5f )
	    GIMBAL.pid_pitch_speed_out = -2.5f + pitch_offset();
		else if( pid_speed_pitch.output > 2.5f )
			GIMBAL.pid_pitch_speed_out = 2.5f + pitch_offset();
		else GIMBAL.pid_pitch_speed_out = pid_speed_pitch.output + pitch_offset();
			
	}
	else if( mode.gimbal_state != GIMBAL_VISION) //正常pid
	{
		if(mode.controls_state == controller)
		{
			
//			GIMBAL.pid_yaw_speed_out =   FTSMC_calc(&FTSMC_yaw, INS.Gyro[2] ,INS.YawTotalAngle/57.2958f, GIMBAL.yaw_tar/57.2958f);
			
//		  GIMBAL.pid_pitch_speed_out = FTSMC_calc(&FTSMC_pitch, -INS.Gyro[1] ,INS.Pitch/57.2958f, GIMBAL.pitch_tar/57.2958f)+ pitch_offset();
			
																 pid_calc(&pid_angle_yaw, INS.YawTotalAngle, GIMBAL.yaw_tar) ;
			GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw, INS.Gyro[2],pid_angle_yaw.output+ feedforward_control_calc(&yaw_forward,GIMBAL.yaw_tar));
			
																	 pid_calc(&pid_angle_pitch, INS.Pitch,  GIMBAL.pitch_tar);
			GIMBAL.pid_pitch_speed_out = pid_calc(&pid_speed_pitch, -INS.Gyro[1], pid_angle_pitch.output) + pitch_offset();
		}
		else
		{
//						GIMBAL.pid_yaw_speed_out =   FTSMC_calc(&FTSMC_yaw, INS.Gyro[2] ,INS.YawTotalAngle/57.2958f, GIMBAL.lowpass_yaw_tar/57.2958f);
			
//		  GIMBAL.pid_pitch_speed_out = FTSMC_calc(&FTSMC_pitch, -INS.Gyro[1] ,INS.Pitch/57.2958f, GIMBAL.lowpass_pitch_tar/57.2958f)+ pitch_offset();
			
																	 pid_calc(&pid_angle_yaw, INS.YawTotalAngle, GIMBAL.lowpass_yaw_tar) ;
			GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw,INS.Gyro[2],pid_angle_yaw.output+ feedforward_control_calc(&yaw_forward,GIMBAL.lowpass_yaw_tar));
//			
																	 pid_calc(&pid_angle_pitch, INS.Pitch,  GIMBAL.lowpass_pitch_tar);
			GIMBAL.pid_pitch_speed_out = pid_calc(&pid_speed_pitch, -INS.Gyro[1], pid_angle_pitch.output + feedforward_control_calc(&pitch_forward,GIMBAL.lowpass_pitch_tar)) + pitch_offset();
		}
		
	}	
  else if(mode.gimbal_state == GIMBAL_VISION) //视觉pid
	{		 
		 if(mode.vision_switch_state == VISION_ARMOR)
		 {     
			 if(Rx_Vision_Message.id == ARMOR_GUARD)
			 {
			  GIMBAL.pid_yaw_speed_out = FTSMC_calc(&FTSMC_vision_yaw_guard, INS.Gyro[2] ,INS.YawTotalAngle/57.2958f, GIMBAL.yaw_tar/57.2958f , vision_feedforward_control_calc(&yaw_vision_forward_V_GUARD,GIMBAL.yaw_v_vision_tar) , vision_feedforward_control_calc(&yaw_vision_forward_a_GUARD,GIMBAL.yaw_a_vision_tar)*10000.0f)+yaw_forward_chassis;
				
//			 GIMBAL.pid_yaw_angle_vision_out = pid_calc(&pid_angle_yaw_vision_armor, INS.YawTotalAngle, GIMBAL.yaw_tar) + vision_feedforward_control_calc(&yaw_vision_forward_V,GIMBAL.yaw_v_vision_tar);
//				GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw_vision_armor,INS.Gyro[2],GIMBAL.pid_yaw_angle_vision_out) + vision_feedforward_control_calc(&yaw_vision_forward_a,GIMBAL.yaw_a_vision_tar) + yaw_forward_chassis;
//			 
			  GIMBAL.pid_pitch_speed_out = FTSMC_calc(&FTSMC_vision_pitch_guard, -INS.Gyro[1] ,INS.Pitch/57.2958f, GIMBAL.pitch_tar/57.2958f, vision_feedforward_control_calc(&pitch_vision_forward_V_GUARD,GIMBAL.pitch_v_vision_tar), vision_feedforward_control_calc(&pitch_vision_forward_a_GUARD  ,GIMBAL.pitch_a_vision_tar))+ pitch_offset();
			 
//				GIMBAL.pid_pitch_angle_vision_out = pid_calc(&pid_angle_pitch_vision_armor, INS.Pitch, GIMBAL.pitch_tar) + vision_feedforward_control_calc(&pitch_vision_forward_V_GUARD,GIMBAL.pitch_v_vision_tar);
//				GIMBAL.pid_pitch_speed_out = pid_calc(&pid_speed_pitch_vision_armor, -INS.Gyro[1], GIMBAL.pid_pitch_angle_vision_out) + vision_feedforward_control_calc(&pitch_vision_forward_a_GUARD,GIMBAL.pitch_a_vision_tar)+ pitch_offset() + pitch_forward_chassis;	 
			 }
			 else
			 {
			 	 GIMBAL.pid_yaw_speed_out = FTSMC_calc(&FTSMC_vision_yaw, INS.Gyro[2] ,INS.YawTotalAngle/57.2958f, GIMBAL.yaw_tar/57.2958f , vision_feedforward_control_calc(&yaw_vision_forward_V,GIMBAL.yaw_v_vision_tar) , vision_feedforward_control_calc(&yaw_vision_forward_a,GIMBAL.yaw_a_vision_tar)*10000.0f)+yaw_forward_chassis;
				
//			 GIMBAL.pid_yaw_angle_vision_out = pid_calc(&pid_angle_yaw_vision_armor, INS.YawTotalAngle, GIMBAL.yaw_tar) + vision_feedforward_control_calc(&yaw_vision_forward_V,GIMBAL.yaw_v_vision_tar);
//				GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw_vision_armor,INS.Gyro[2],GIMBAL.pid_yaw_angle_vision_out) + vision_feedforward_control_calc(&yaw_vision_forward_a,GIMBAL.yaw_a_vision_tar) + yaw_forward_chassis;
			 
			   GIMBAL.pid_pitch_speed_out = FTSMC_calc(&FTSMC_vision_pitch, -INS.Gyro[1] ,INS.Pitch/57.2958f, GIMBAL.pitch_tar/57.2958f, vision_feedforward_control_calc(&pitch_vision_forward_V,GIMBAL.pitch_v_vision_tar), vision_feedforward_control_calc(&pitch_vision_forward_a,GIMBAL.pitch_a_vision_tar)*10000.0f)+ 1.7f*arm_cos_f32(INS.Pitch*0.01745f);
			 }
			 
		}
		else if( mode.vision_switch_state == VISION_SMALL_MECHANISM || mode.vision_switch_state == VISION_BIG_MECHANISM || mode.vision_switch_state == VISION_CAL_MECHANISM)
		 {																    
				GIMBAL.pid_yaw_angle_vision_out=	pid_calc(&pid_angle_yaw_vision_mechanism, INS.YawTotalAngle, GIMBAL.yaw_tar) +  vision_feedforward_control_calc(&yaw_vision_forward_mechanism_V,GIMBAL.yaw_v_vision_tar);
				GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw_vision_mechanism, INS.Gyro[2],GIMBAL.pid_yaw_angle_vision_out) + vision_feedforward_control_calc(&yaw_vision_forward_mechanism_a,GIMBAL.yaw_a_vision_tar*100);
			
				GIMBAL.pid_pitch_angle_vision_out=	pid_calc(&pid_angle_pitch_vision_mechanism, INS.Pitch, GIMBAL.pitch_tar) + vision_feedforward_control_calc(&pitch_vision_forward_mechanism_V,GIMBAL.pitch_v_vision_tar) + vision_feedforward_control_calc(&pitch_vision_forward_mechanism_a,GIMBAL.pitch_a_vision_tar);
				GIMBAL.pid_pitch_speed_out = pid_calc(&pid_speed_pitch_vision_mechanism, -INS.Gyro[1], GIMBAL.pid_pitch_angle_vision_out) + 1.8f*arm_cos_f32(INS.Pitch*0.01745f) + vision_feedforward_control_calc(&pitch_vision_forward_mechanism_a,GIMBAL.pitch_a_vision_tar*100);;
			 
//			 	GIMBAL.pid_yaw_angle_vision_out=	pid_calc(&pid_angle_yaw_vision_mechanism, INS.YawTotalAngle, GIMBAL.yaw_tar) +  vision_feedforward_control_calc(&yaw_vision_forward_mechanism_V,GIMBAL.yaw_v_vision_tar);
//				GIMBAL.pid_yaw_speed_out = pid_calc(&pid_speed_yaw_vision_mechanism, INS.Gyro[2],pid_angle_yaw_vision_mechanism.output);
//			
//				GIMBAL.pid_pitch_angle_vision_out=	pid_calc(&pid_angle_pitch_vision_mechanism, INS.Pitch, GIMBAL.pitch_tar)+ vision_feedforward_control_calc(&pitch_vision_forward_mechanism_V,GIMBAL.pitch_v_vision_tar);
//				GIMBAL.pid_pitch_speed_out = pid_calc(&pid_speed_pitch_vision_mechanism, -INS.Gyro[1], pid_angle_pitch_vision_mechanism.output) + pitch_offset();
		 } 
	}
}


/************************************************************************遥控器控制************************************************************************************************************************/


//遥控器控制
void gimbal_mode_rc(void)     
{
	switch(mode.gimbal_state)
	{
		case GIMBAL_NORMAL://云台正常
	       GIMBAL.yaw_tar += -rc_ctrl.rc.ch2*RC_YAW_ASSIGN_RATIO;
		     GIMBAL.pitch_tar += rc_ctrl.rc.ch3*RC_PITCH_ASSIGN_RATIO;
		     pitch_protect();
	       break;
		
		case GIMBAL_TURN: //云台掉头
		     GIMBAL.pitch_tar += rc_ctrl.rc.ch3*RC_PITCH_ASSIGN_RATIO;
		     pitch_protect();
		     if(GIMBAL.IF_TURN == 1)
				 {
           GIMBAL.yaw_tar += 180.0f;
					 GIMBAL.IF_TURN = 0;
					 
					 if(GIMBAL.chassis_follow_yaw == YAW_CHASSIS_FRONT)
					  GIMBAL.chassis_follow_yaw = YAW_CHASSIS_BACK;
					 else if(GIMBAL.chassis_follow_yaw == YAW_CHASSIS_BACK)
					  GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT;
				 }
				 if(fabs(INS.YawTotalAngle - GIMBAL.yaw_tar) < 5.0f)
					 GIMBAL.IF_TURN_OVER = 1;
				 break;
				 
		case GIMBAL_MIDDLE://云台pitch回正
//			   GIMBAL.yaw_tar += -rc_ctrl.rc.ch2*RC_YAW_ASSIGN_RATIO;
		     GIMBAL.yaw_tar = INS.YawTotalAngle;
		  	 if(fabs(GIMBAL.pitch_tar - INS.Pitch) < 1.5f && fabs(INS.Pitch)>5)
			   {
					 if(INS.Pitch < -5.0f)
					 {
						 GIMBAL.pitch_tar = INS.Pitch + 3.0f;
					 }
					 else if(INS.Pitch > 5.0f)
					 {
						 GIMBAL.pitch_tar = INS.Pitch - 3.0f;
					 } 	
			   }
				 else if(fabs(INS.Pitch)<=5)
				 {
							GIMBAL.pitch_tar = 0.0f;
							GIMBAL.IF_MIDDLE = 0;				
				 }
				 pitch_protect();
			   break;
				 
    case GIMBAL_READY://云台yaw回正
			
				 if( -8.4f - pitch_dm.Angle > 180)
					GIMBAL.pitch_tar = -8.4f - 360;  
				 else if( -8.4f - pitch_dm.Angle < -180)
					GIMBAL.pitch_tar = -8.4f + 360;					 
				 else GIMBAL.pitch_tar = -8.4f;
		  
		     if(GIMBAL.IF_READY == 1 && fabs(yaw_dm.Angle - GIMBAL.chassis_follow_yaw) >= 5.0f) //yaw回正
				 {
					 if(GIMBAL.chassis_follow_yaw - yaw_dm.Angle > 180)
            GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw-360;  
					 else if(GIMBAL.chassis_follow_yaw - yaw_dm.Angle < -180)
						GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw+360;
					 else GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw; 
					 GIMBAL.IF_READY_OVER = 0;
				 }
				 else if(fabs(yaw_dm.Angle - GIMBAL.chassis_follow_yaw) < 5.0f && GIMBAL.IF_NEED_READY == 1)
				 {
					 GIMBAL.IF_READY = 1;
	         GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw;
					 GIMBAL.IF_READY_OVER = 1;
				 }
				 else if(fabs(yaw_dm.Angle - GIMBAL.chassis_follow_yaw) < 5.0f && GIMBAL.IF_NEED_READY == 0)
				 {
				   GIMBAL.IF_READY = 0;
					 GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw;// GIMBAL.chassis_follow_yaw;
					 GIMBAL.pitch_tar = INS.Pitch;
					 GIMBAL.IF_READY_OVER = 0;
				 }
				 break;
			
		case GIMBAL_VISION://云台视觉		
			   GIMBAL.yaw_tar = GIMBAL.yaw_vision_tar;
		     GIMBAL.pitch_tar = GIMBAL.pitch_vision_tar;
		     pitch_protect();
			   break;
		
		case GIMBAL_WEAK:  //云台无力
			   GIMBAL.yaw_tar = INS.YawTotalAngle;
		     GIMBAL.pitch_tar = INS.Pitch;
		     pitch_protect();
		     break;
	}
}
	


//键鼠控制
void gimbal_mode_key(void)     
{
	if(rc_ctrl.mouse.vy>700) //鼠标限幅
		rc_ctrl.mouse.vy=700;
	if(rc_ctrl.mouse.vx>700)
		rc_ctrl.mouse.vx=700;
	
	switch(mode.gimbal_state)
	{
		case GIMBAL_NORMAL:	//云台正常
	       GIMBAL.yaw_tar += -rc_ctrl.mouse.vx*KEY_YAW_ASSIGN_RATIO;
		     GIMBAL.pitch_tar += rc_ctrl.mouse.vy*KEY_PITCH_ASSIGN_RATIO;
		     pitch_protect();
		     GIMBAL.lowpass_yaw_tar = KalmanFilter(&key_yaw,GIMBAL.yaw_tar);
		     GIMBAL.lowpass_pitch_tar = first_order_filter_cali(&pitch_lowpass_key,GIMBAL.pitch_tar);
	       break;
		
		case GIMBAL_TURN:  //云台掉头
		     GIMBAL.pitch_tar += rc_ctrl.mouse.vy*KEY_PITCH_ASSIGN_RATIO;
		     pitch_protect();     
		     GIMBAL.pitch_tar = first_order_filter_cali(&pitch_lowpass_key,GIMBAL.pitch_tar);
		     if(GIMBAL.IF_TURN == 1)
				 {
           GIMBAL.yaw_tar += 180.0f;
					 GIMBAL.IF_TURN = 0;
				 }
				 if(fabs(INS.YawTotalAngle - GIMBAL.yaw_tar) < 3.0f)
					 GIMBAL.IF_TURN_OVER = 1;
				 break;

		case GIMBAL_MIDDLE://云台pitch回正
//			   GIMBAL.yaw_tar += -rc_ctrl.rc.ch2*RC_YAW_ASSIGN_RATIO;
		     GIMBAL.yaw_tar = INS.YawTotalAngle;
				 GIMBAL.lowpass_yaw_tar = KalmanFilter(&key_yaw,GIMBAL.yaw_tar);
		  	 if(fabs(GIMBAL.pitch_tar - INS.Pitch) < 1.5f && fabs(INS.Pitch)>5)
			   {
					 if(INS.Pitch < -5.0f)
					 {
						 GIMBAL.pitch_tar = INS.Pitch + 3.0f;
					 }
					 else if(INS.Pitch > 5.0f)
					 {
						 GIMBAL.pitch_tar = INS.Pitch - 3.0f;
					 } 	
			   }
				 else if(fabs(INS.Pitch)<=5)
				 {
							GIMBAL.pitch_tar = 0.0f;
							GIMBAL.IF_MIDDLE = 0;				
				 }
				 pitch_protect();
				 GIMBAL.lowpass_pitch_tar = first_order_filter_cali(&pitch_lowpass_key,GIMBAL.pitch_tar);
			   break;
				 
    case GIMBAL_READY://云台yaw回正
			
				 if( -8.4f - pitch_dm.Angle > 180)
					GIMBAL.pitch_tar = -8.4f - 360;  
				 else if( -8.4f - pitch_dm.Angle < -180)
					GIMBAL.pitch_tar = -8.4f + 360;					 
				 else GIMBAL.pitch_tar = -8.4f;
				 
		     if(GIMBAL.IF_READY == 1 && fabs(yaw_dm.Angle - GIMBAL.chassis_follow_yaw) >= 5.0f)
				 {
					 if(GIMBAL.chassis_follow_yaw - yaw_dm.Angle > 180)
            GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw-360;  
					 else if(GIMBAL.chassis_follow_yaw - yaw_dm.Angle < -180)
						GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw+360;
					 else GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw; 
					 GIMBAL.IF_READY_OVER = 0;
				 }
				 else if(fabs(yaw_dm.Angle - GIMBAL.chassis_follow_yaw) < 5.0f && GIMBAL.IF_NEED_READY == 1)
				 {
					 GIMBAL.IF_READY = 1;
	         GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw;
					 GIMBAL.IF_READY_OVER = 1;
				 }
				 else if(fabs(yaw_dm.Angle - GIMBAL.chassis_follow_yaw) < 5.0f && GIMBAL.IF_NEED_READY == 0)
				 {
				   GIMBAL.IF_READY = 0;
					 GIMBAL.yaw_tar = GIMBAL.chassis_follow_yaw;// GIMBAL.chassis_follow_yaw;
					 GIMBAL.IF_READY_OVER = 0;
				 }
				 break;

				 
		case GIMBAL_VISION: //云台视觉
		     if(mode.vision_switch_state == VISION_CAL_MECHANISM || mode.vision_switch_state == VISION_BIG_MECHANISM || mode.vision_switch_state == VISION_SMALL_MECHANISM)
				 {
					 if(mode.vision_switch_state == VISION_ARMOR && Rx_Vision_Message.id == ARMOR_GUARD)
					 {
						 GIMBAL.yaw_cal_mecheism_angle += (rc_ctrl.keyboard.key_A - rc_ctrl.keyboard.key_D)*0.001f;
						 GIMBAL.pitch_cal_mecheism_angle += (rc_ctrl.keyboard.key_W - rc_ctrl.keyboard.key_S)*0.001f;
					 }
				 	 GIMBAL.yaw_tar = GIMBAL.yaw_vision_tar + GIMBAL.yaw_cal_mecheism_angle;
		       GIMBAL.pitch_tar = GIMBAL.pitch_vision_tar + GIMBAL.pitch_cal_mecheism_angle;
				 }
			    else
					{						
						GIMBAL.yaw_tar = GIMBAL.yaw_vision_tar;
		        GIMBAL.pitch_tar = GIMBAL.pitch_vision_tar;
					}
		     pitch_protect();
			   break;
		
		case GIMBAL_WEAK: //云台无力
			   GIMBAL.yaw_tar = INS.YawTotalAngle;
		     GIMBAL.pitch_tar = INS.Pitch;
		     pitch_protect(); 
		     break;
	}
}


	int dis_angle=0;
//底盘朝向判断
void chassis_angle_std()
{
 if(GIMBAL.IF_NEED_READY == 0)
 {
	 if(USART_Rx_data.if_chassis_top == 0)
	 {
		 if(rc_ctrl.keyboard.key_R == 1)
		 {
		   GIMBAL.chassis_follow_yaw = YAW_CHASSIS_BACK;
		 }
		else
		 {
			if( fabs(yaw_dm.Angle - YAW_CHASSIS_BACK) <30.0f && GIMBAL.chassis_follow_yaw == YAW_CHASSIS_FRONT)
				GIMBAL.chassis_follow_yaw = YAW_CHASSIS_BACK;
			else if( fabs(yaw_dm.Angle - YAW_CHASSIS_FRONT) <30.0f && GIMBAL.chassis_follow_yaw == YAW_CHASSIS_BACK)
				GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT;
	   }
	 }
	 else GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT;
 }
 else
 {
	 dis_angle = yaw_dm.Angle - YAW_CHASSIS_BACK;
	 
	 if(yaw_dm.Angle - YAW_CHASSIS_BACK>180)
	 dis_angle = yaw_dm.Angle - YAW_CHASSIS_BACK-360;
	 else if(yaw_dm.Angle - YAW_CHASSIS_BACK<-180)
	 dis_angle = yaw_dm.Angle - YAW_CHASSIS_BACK+360;
	 else dis_angle = yaw_dm.Angle - YAW_CHASSIS_BACK;
	
	 
   if(dis_angle < 0 )  // 头在左侧
	 {
	   if((-dis_angle + 90) > (USART_Rx_data.deal_left_theta + 50) )
			 GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT;
		 else GIMBAL.chassis_follow_yaw = YAW_CHASSIS_BACK;
	 }
   else	if(dis_angle > 0 )  // 头在右侧
	 {
		 if((dis_angle + 90) > (USART_Rx_data.deal_right_theta + 50) )
			 GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT;
		 else GIMBAL.chassis_follow_yaw = YAW_CHASSIS_BACK;
	 }
	 
	 if(abs(dis_angle) < 30)
		 GIMBAL.chassis_follow_yaw = YAW_CHASSIS_BACK;
	 else if(abs(dis_angle) > 150)
		 GIMBAL.chassis_follow_yaw = YAW_CHASSIS_FRONT; 
 }
 
}
	

//pitch限位
void pitch_protect()
{
  if(GIMBAL.pitch_tar > PITCH_MAX_TAR)
		GIMBAL.pitch_tar = PITCH_MAX_TAR;
	else if(GIMBAL.pitch_tar < PITCH_MIN_TAR)
		GIMBAL.pitch_tar = PITCH_MIN_TAR;
}


//pitch重力补偿
float pitch_offset()
{
 float T_pitch = 1.7f*arm_cos_f32(INS.Pitch*0.01745f);
 return T_pitch;
}

