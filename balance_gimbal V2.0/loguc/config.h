#ifndef __CONFIG_H
#define __CONFIG_H




/*以下三个define用于控制是否发送电流，不需要发送的部分注掉就可以,用于快速注掉电流*/
#define CHASSIS
#define GIMBAL
#define SHOOT
#define JUDGE_TETS



/*********************************************************************************底盘参数**************************************************************************************/

//底盘pid
#define PID_CHASSIS_KP 5.1f
#define PID_CHASSIS_KI 0.0f
#define PID_CHASSIS_KD 0.0f
#define PID_CHASSIS_IMAX 0.0f
#define PID_CHASSIS_MAX 16384
//底盘功率pid
#define PID_CHASSIS_BUFFER_KP 5.1f
#define PID_CHASSIS_BUFFER_KI 0.0f
#define PID_CHASSIS_BUFFER_KD 0.0f
#define PID_CHASSIS_BUFFER_IMAX 0.0f
#define PID_CHASSIS_BUFFER_MAX 16384


//底盘pid(分轮）
#define PID_CHASSIS_FR_KP 5.1f
#define PID_CHASSIS_FR_KI 0.0f
#define PID_CHASSIS_FR_KD 0.0f
#define PID_CHASSIS_FR_IMAX 6000.0f
#define PID_CHASSIS_FR_MAX 16384

#define PID_CHASSIS_FL_KP 5.1f
#define PID_CHASSIS_FL_KI 0.0f
#define PID_CHASSIS_FL_KD 0.0f
#define PID_CHASSIS_FL_IMAX 0.0f
#define PID_CHASSIS_FL_MAX 16384

#define PID_CHASSIS_BR_KP 5.1f
#define PID_CHASSIS_BR_KI 0.0f
#define PID_CHASSIS_BR_KD 0.0f
#define PID_CHASSIS_BR_IMAX 0.0f
#define PID_CHASSIS_BR_MAX 16384

#define PID_CHASSIS_BL_KP 5.1f
#define PID_CHASSIS_BL_KI 0.0f
#define PID_CHASSIS_BL_KD 0.0f
#define PID_CHASSIS_BL_IMAX 0.0f
#define PID_CHASSIS_BL_MAX 16384


//底盘跟随pid
#define PID_CHASSIS_FOLLOW_KP 150.0f
#define PID_CHASSIS_FOLLOW_KI 0.0f
#define PID_CHASSIS_FOLLOW_KD 1000.0f
#define PID_CHASSIS_FOLLOW_IMAX 2000.0f
#define PID_CHASSIS_FOLLOW_MAX 2800.0f

//底盘跟随前馈
#define CHASSIS_FOLLOW_ALPHA 2000.0f
#define CHASSIS_FOLLOW_BELTA 0.0f
#define CHASSIS_FOLLOW_OUTMAX 2000.0f

//底盘跟随初始值
#define SPECIAL_ACT_FRONT_ECD 1550
#define SPECIAL_ACT_BACK_ECD  5634
//最大缓冲能量
#define CONST__MAX_POWERBUFFER                  60
//功率限制判断
#define CONST__POWERBUFFER_Urgent              	10  
//底盘功率最大总输出 50000
#define CONST__CHASSIS_TOTAL_OUTPUT_MAX        	60000	

/**
 * @brief 加速度限制
 * @param 
 */
 
#define	 SPEED_ADD_NORMAL 2.5f	//普通模式
#define	 SPEED_ADD_SHIFT 4.9f	//加速模式
#define SPEED_ADD_FLY 7.9f //飞坡模式
/**
 * @brief 键鼠控制
 * @param 
 */
#define NORMAL_SPEED 300.0f*12
#define SHIFT_SPEED 450.0f*12
#define FLY_SPEED 700.0f*12
//鼠标限速
#define mouse_limit	 900

//功率限制-速度（目标值系数）
#define SPEED_45W 260*13
#define SPEED_50W 270*13
#define SPEED_55W 275*13
#define SPEED_60W 275*13
#define SPEED_65W 280*13
#define SPEED_70W 285*13
#define SPEED_75W 290*13
#define SPEED_80W 295*13
#define SPEED_85W 300*13
#define SPEED_90W 310*13
#define SPEED_95W 330*13
#define SPEED_100W 350*13
#define SPEED_120W 350*13
#define SPEED_DEFAULT_W 300*13


/*********************************************************************************云台参数**************************************************************************************/

/*视觉模式—装甲板模式-adrc计算过程*/
#define OMIGA 100
/**************TD**********/
#define ADRC_r 30			//快速跟踪因子
#define ADRC_h 0.001f		//滤波因子，系统调用步长
/**************ESO*********/
#define ADRC_b 				20	//系统系数，
#define ADRC_delta 		0.01	//线性区宽度
#define ADRC_belta01	(3*(OMIGA))								//扩张状态观测器反馈增益1
#define ADRC_belta02	(3*(OMIGA)*(OMIGA))				//扩张状态观测器反馈增益2
#define ADRC_belta03	((OMIGA)*(OMIGA)*(OMIGA))	//扩张状态观测器反馈增益3
/**************NLSEF*******/
#define ADRC_alpha1	0.90		//
#define ADRC_alpha2	1.46		//
#define ADRC_belta1	500	//跟踪输入信号增益，类似kp
#define ADRC_belta2	0.20		//跟踪微分信号增益，类似kd


//云台无视觉pid

#define PID_GIMBAL_PITCH_ANGLE_KP 0.8f
#define PID_GIMBAL_PITCH_ANGLE_KI 0.0f
#define PID_GIMBAL_PITCH_ANGLE_KD 0.3f
#define PID_GIMBAL_PITCH_ANGLE_IMAX 2.0f
#define PID_GIMBAL_PITCH_ANGLE_MAX 5.0f

#define PID_GIMBAL_PITCH_SPEED_KP 1.5f
#define PID_GIMBAL_PITCH_SPEED_KI 0.0f
#define PID_GIMBAL_PITCH_SPEED_KD 0.0f
#define PID_GIMBAL_PITCH_SPEED_IMAX 2.0f
#define PID_GIMBAL_PITCH_SPEED_MAX 8.5f

#define PID_GIMBAL_YAW_ANGLE_KP 4.5f
#define PID_GIMBAL_YAW_ANGLE_KI 0.0f
#define PID_GIMBAL_YAW_ANGLE_KD 0.1f
#define PID_GIMBAL_YAW_ANGLE_IMAX 200.0f
#define PID_GIMBAL_YAW_ANGLE_MAX 100.0f  //2 ,0 , 0  ,10 ,10000

#define PID_GIMBAL_YAW_SPEED_KP 2000.0f
#define PID_GIMBAL_YAW_SPEED_KI 0.05f
#define PID_GIMBAL_YAW_SPEED_KD 10.0f
#define PID_GIMBAL_YAW_SPEED_IMAX 10000.0f
#define PID_GIMBAL_YAW_SPEED_MAX 30000.0f  //1480	,0 ,0 ,3000 ,30000

//云台前馈

#define PITCH_FOLLOW_ALPHA 2.0f  //5
#define PITCH_FOLLOW_BELTA 0.0f
#define PITCH_FOLLOW_OUTMAX 100.0f

#define YAW_FOLLOW_ALPHA 2.0f  //2
#define YAW_FOLLOW_BELTA 0.0f
#define YAW_FOLLOW_OUTMAX 100.0f


//云台视觉pid（普通）

#define PID_VISION_PITCH_ANGLE_KP 0.7f//0.7f
#define PID_VISION_PITCH_ANGLE_KI 0.00f
#define PID_VISION_PITCH_ANGLE_KD 0.0f//0.0f
#define PID_VISION_PITCH_ANGLE_IMAX 0.6f
#define PID_VISION_PITCH_ANGLE_MAX 4.0f  //4.2, 0.001, 0, 4000, 10000

#define PID_VISION_PITCH_SPEED_KP 1.5f//1.5f
#define PID_VISION_PITCH_SPEED_KI 0.0f
#define PID_VISION_PITCH_SPEED_KD 0.0f
#define PID_VISION_PITCH_SPEED_IMAX 3.0f
#define PID_VISION_PITCH_SPEED_MAX 8.5f  //1500, 100, 0, 10000, 30000

#define PID_VISION_YAW_ANGLE_KP 5.0f
#define PID_VISION_YAW_ANGLE_KI 0.03f
#define PID_VISION_YAW_ANGLE_KD 0.1f
#define PID_VISION_YAW_ANGLE_IMAX 4000.0f
#define PID_VISION_YAW_ANGLE_MAX 500.0f    // 3.35, 0.0001, 0, 4000, 10000 

#define PID_VISION_YAW_SPEED_KP 2800.0f
#define PID_VISION_YAW_SPEED_KI 0.05f
#define PID_VISION_YAW_SPEED_KD 0.0f
#define PID_VISION_YAW_SPEED_IMAX 10000.0f
#define PID_VISION_YAW_SPEED_MAX 30000.0f     //1600, 200, 0, 10000, 30000

//云台视觉pid（能量机关）

#define PID_VISION_MECHANISM_PITCH_ANGLE_KP 0.6f
#define PID_VISION_MECHANISM_PITCH_ANGLE_KI 0.0f
#define PID_VISION_MECHANISM_PITCH_ANGLE_KD 0.0f
#define PID_VISION_MECHANISM_PITCH_ANGLE_IMAX 4000.0f
#define PID_VISION_MECHANISM_PITCH_ANGLE_MAX 200.0f   //4.2, 0.001, 0, 4000, 10000

#define PID_VISION_MECHANISM_PITCH_SPEED_KP 0.8f
#define PID_VISION_MECHANISM_PITCH_SPEED_KI 0.0f
#define PID_VISION_MECHANISM_PITCH_SPEED_KD 0.0f
#define PID_VISION_MECHANISM_PITCH_SPEED_IMAX 4.0f
#define PID_VISION_MECHANISM_PITCH_SPEED_MAX 8.0f   //1500, 100, 0, 10000, 30000

#define PID_VISION_MECHANISM_YAW_ANGLE_KP 3.0f
#define PID_VISION_MECHANISM_YAW_ANGLE_KI 0.0f
#define PID_VISION_MECHANISM_YAW_ANGLE_KD 0.0f
#define PID_VISION_MECHANISM_YAW_ANGLE_IMAX 4000.0f
#define PID_VISION_MECHANISM_YAW_ANGLE_MAX 100.0f     // 3.35, 0.0001, 0, 4000, 10000 

#define PID_VISION_MECHANISM_YAW_SPEED_KP 2500.0f
#define PID_VISION_MECHANISM_YAW_SPEED_KI 0.05f
#define PID_VISION_MECHANISM_YAW_SPEED_KD 0.0f
#define PID_VISION_MECHANISM_YAW_SPEED_IMAX 10000.0f
#define PID_VISION_MECHANISM_YAW_SPEED_MAX 30000.0f     // 3.35, 0.0001, 0, 4000, 10000 

//视觉卡尔曼滤波参数
#define VISION_PITCH_T_Q 0.1f
#define VISION_PITCH_T_R 30.0f

#define VISION_YAW_T_Q 0.1f
#define VISION_YAW_T_R 30.0f


/*******************************************************************************摩擦轮参数**************************************************************************************/
//摩擦轮Pid
#define PID_SHOOT_KP 5.0f
#define PID_SHOOT_KI 0.0f
#define PID_SHOOT_KD 0.0f
#define PID_SHOOT_IMAX 8000.0f
#define PID_SHOOT_MAX 16384.0f

/*摩擦轮转速*/
#define FRICTION_SPEED 7500 //7150



/********************************************************************************拨弹盘参数**************************************************************************************/
//拨弹盘pid
#define PID_PILL_ODD_ANGLE_KP 0.28f//0.25f
#define PID_PILL_ODD_ANGLE_KI 0.0f
#define PID_PILL_ODD_ANGLE_KD 0.0f
#define PID_PILL_ODD_ANGLE_IMAX 0.0f
#define PID_PILL_ODD_ANGLE_MAX 3000.0f

#define PID_PILL_ODD_SPEED_KP 6.0f
#define PID_PILL_ODD_SPEED_KI 0.0f
#define PID_PILL_ODD_SPEED_KD 2.0f
#define PID_PILL_ODD_SPEED_IMAX 0.0f
#define PID_PILL_ODD_SPEED_MAX 10000.0f

#define PID_PILL_CON_SPEED_KP 18.0f
#define PID_PILL_CON_SPEED_KI 0.0f		
#define PID_PILL_CON_SPEED_KD 0.0f
#define PID_PILL_CON_SPEED_IMAX 0.0f
#define PID_PILL_CON_SPEED_MAX 10000.0f

#endif

