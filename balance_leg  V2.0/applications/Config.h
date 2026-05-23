#ifndef __CONFIG_H
#define __CONFIG_H

#ifndef PI
#define PI 3.14159265358979323846f
#endif

#define left 0
#define right 1
#define joint_1 0
#define joint_4 1

/*以下三个define用于控制是否发送电流，不需要发送的部分注掉就可以,用于快速注掉电流*/

#define CAP
//#define BAT
#define TIRGGER_SENT


/*********************************************************************************底盘参数**************************************************************************************/
//陀螺目标转速
#define TARGER_TOP_SPEED_45 8 //rad/s
#define TARGER_TOP_SPEED_50 10
#define TARGER_TOP_SPEED_55 10
#define TARGER_TOP_SPEED_60 10
 
#define TARGER_TOP_SLOW_SPEED 0//4//12.56 //rad/s

//遥控器赋值系数
#define RC_CHASSIS_V_ASSIGN_RATIO   0.0030//0.0026f//飞坡速度0.00363f//跳跃速度0.0027f  1.78
#define KEY_CHASSIS_V_ASSIGN_RATIO_SHIFT   2.6f//2.2f
#define KEY_CHASSIS_V_ASSIGN_RATIO_SHIFT_R   1.85f//2.2f
#define KEY_CHASSIS_V_ASSIGN_RATIO_F   1.75f//2.2f
#define KEY_CHASSIS_V_ASSIGN_RATIO     2.0f//2.2f
#define KEY_CHASSIS_V_ASSIGN_RATIO_45  1.8f
#define KEY_CHASSIS_V_ASSIGN_RATIO_50  1.95f
#define KEY_CHASSIS_V_ASSIGN_RATIO_55  2.0f
#define KEY_CHASSIS_V_ASSIGN_RATIO_60  2.0f

#define RC_LEG_LENGTH_ASSIGN_RATIO   0.0000003f
#define KEY_LEG_LENGTH_ASSIGN_RATIO   0.0002f

//机体高度值
#define MAX_HEIGHT    0.35f
#define MEDIUM_HEIGHT 0.205f
#define MIN_HEIGHT    0.133f

//离地检测力矩阈值
#define OFF_GROUND_THRESHOLD 5.0f

//失控检测pitch角度值
#define OUT_OF_CONTROL_PITCH 30*0.01745f

//旋转速度限制
#define LIMIT_TARGET_W      15.0f            //8/////////////////////////////////// //////////////
#define LIMIT_TARGET_OFF_W  20.0f         

#define LIMIT_TARGET_Angle      (20.0f*0.01745f*3.0f)
#define LIMIT_TARGET_OFF_Angle  (50.0f*0.01745f)
/**********************pid相关参数****************************/
//关节电机复位PID
//角度环
#define PID_LEG_RESET_ANGLE_KP   2.5f
#define PID_LEG_RESET_ANGLE_KI   0.0f
#define PID_LEG_RESET_ANGLE_KD   0.0f
#define PID_LEG_RESET_ANGLE_IMAX 0.0f
#define PID_LEG_RESET_ANGLE_MAX  20.0f  
//速度环  
#define PID_LEG_RESET_SPEED_KP   0.02f
#define PID_LEG_RESET_SPEED_KI   0.0f
#define PID_LEG_RESET_SPEED_KD   0.0f
#define PID_LEG_RESET_SPEED_IMAX 0.0f
#define PID_LEG_RESET_SPEED_MAX  12.0f  

//左腿腿长PID
#define PID_LEFT_LENGTH_ANGLE_KP   1500.0f
#define PID_LEFT_LENGTH_ANGLE_KI   0.03f
#define PID_LEFT_LENGTH_ANGLE_KD   0.0f
#define PID_LEFT_LENGTH_ANGLE_IMAX 0.0f
#define PID_LEFT_LENGTH_ANGLE_MAX  100.0f  

#define PID_LEFT_LENGTH_SPEED_KP   200.0f
#define PID_LEFT_LENGTH_SPEED_KI   0.0f
#define PID_LEFT_LENGTH_SPEED_KD   0.0f
#define PID_LEFT_LENGTH_SPEED_IMAX 0.0f
#define PID_LEFT_LENGTH_SPEED_MAX  300.0f 
//右腿腿长PID
#define PID_RIGHT_LENGTH_ANGLE_KP   1500.0f
#define PID_RIGHT_LENGTH_ANGLE_KI   0.03f
#define PID_RIGHT_LENGTH_ANGLE_KD   0.0f
#define PID_RIGHT_LENGTH_ANGLE_IMAX 0.0f
#define PID_RIGHT_LENGTH_ANGLE_MAX  100.0f 

#define PID_RIGHT_LENGTH_SPEED_KP   200.0f
#define PID_RIGHT_LENGTH_SPEED_KI   0.0f
#define PID_RIGHT_LENGTH_SPEED_KD   0.0f
#define PID_RIGHT_LENGTH_SPEED_IMAX 0.0f
#define PID_RIGHT_LENGTH_SPEED_MAX  300.0f 
  

//roll轴补偿pid
//角度环
#define PID_ROLL_ANGLE_KP   25.0f
#define PID_ROLL_ANGLE_KI   0.0f
#define PID_ROLL_ANGLE_KD   0.0f
#define PID_ROLL_ANGLE_IMAX 0.0f
#define PID_ROLL_ANGLE_MAX  2.5f  
//速度环
#define PID_ROLL_SPEED_KP   70.0f
#define PID_ROLL_SPEED_KI   0.0f
#define PID_ROLL_SPEED_KD   0.0f
#define PID_ROLL_SPEED_IMAX 0.0f
#define PID_ROLL_SPEED_MAX  60.0f 

//roll轴腿长补偿pid
//角度环
#define PID_LENGTH_ROLL_ANGLE_KP   1.0f
#define PID_LENGTH_ROLL_ANGLE_KI   0.0f
#define PID_LENGTH_ROLL_ANGLE_KD   0.0f
#define PID_LENGTH_ROLL_ANGLE_IMAX 0.0f
#define PID_LENGTH_ROLL_ANGLE_MAX  0.01f  
//速度环
#define PID_LENGTH_ROLL_SPEED_KP   0.1f
#define PID_LENGTH_ROLL_SPEED_KI   0.0f
#define PID_LENGTH_ROLL_SPEED_KD   0.0f
#define PID_LENGTH_ROLL_SPEED_IMAX 0.0f
#define PID_LENGTH_ROLL_SPEED_MAX  0.01f 

//抗劈叉PID
#define PID_diverge_KP   1.5f
#define PID_diverge_KI   0.0f
#define PID_diverge_KD   0.0f
#define PID_diverge_IMAX 0.0f
#define PID_diverge_MAX  4.0f 

//底盘跟随前馈
#define CHASSIS_FOLLOW_ALPHA 100.0f
#define CHASSIS_FOLLOW_BELTA 0.0f
#define CHASSIS_FOLLOW_OUTMAX 10.0f


//腿长加速度卡尔曼滤波参数
#define VISION_LEG_LENGTH_DDOT_T_Q 0.1f
#define VISION_LEG_LENGTH_DDOT_T_R 30.0f

//theta角加速度卡尔曼滤波参数
#define VISION_THETA_W_DOT_T_Q 0.1f
#define VISION_THETA_W_DOT_T_R 30.0f

//加速度限制
#define CHASSIS_SPEED_LIMIT_NORMAL 0.9f
#define CHASSIS_SPEED_LIMIT_SHIFT 1.2f//0.95f//0.95f            ///////////////////////////////////////////////
#define CHASSIS_SPEED_LIMIT_FLY 1.5f
#define CHASSIS_SPEED_LIMIT_TOP 0.95f 

//轮毂预测力矩补偿系数
#define PREDICT_WHEEL_SPEED_TORGUE_K  5//5//0.03f
#define PREDICT_WHEEL_YAW_TORGUE_K    0//5

//实际输出力矩限幅
#define MAX_JOINT_TORGUE 9.0f
#define MIN_JOINT_TORGUE -9.0f

#define MAX_WHEEL_TORGUE 16384.0f
#define MIN_WHEEL_TORGUE 16384.0f

//小陀螺行进
#define CHASSIS_V_TOP_OFFSET -0.07f
/****************************************************************拨弹盘*********************************************************************************/
//拨弹盘pid
#define PID_TIRGGER_ANGLE_SINGLE_KP 0.3f
#define PID_TIRGGER_ANGLE_SINGLE_KI 0.0f
#define PID_TIRGGER_ANGLE_SINGLE_KD 0.0f
#define PID_TIRGGER_ANGLE_SINGLE_IMAX 0.0f
#define PID_TIRGGER_ANGLE_SINGLE_MAX 7000.0f

#define PID_TIRGGER_SPEED_SINGLE_KP 14.0f
#define PID_TIRGGER_SPEED_SINGLE_KI 0.0f
#define PID_TIRGGER_SPEED_SINGLE_KD 0.0f
#define PID_TIRGGER_SPEED_SINGLE_IMAX 0.0f
#define PID_TIRGGER_SPEED_SINGLE_MAX 13000.0f

#define PID_TIRGGER_SPEED_LONG_KP 20.0f    
#define PID_TIRGGER_SPEED_LONG_KI 0.0f		
#define PID_TIRGGER_SPEED_LONG_KD 0.0f
#define PID_TIRGGER_SPEED_LONG_IMAX 0.0f
#define PID_TIRGGER_SPEED_LONG_MAX 13000.0f

#define TIRGGER_ECD 29123.56f  //8191*19.2*5/3/9  拨弹盘转动一格

//单发完成阈值
#define TIRGGER_SINGLE_OVER_THRESHOLD 4000
//回拨完成阈值 
#define IIRGGER_BACK_OVER_THRESHOLD  5000

//卡弹计时 
//力矩阈值
#define TIRGGER_FORWARD_TORQUE_THRESHOLD 9000
#define TIRGGER_BACK_TORQUE_THRESHOLD 9000
//计时阈值
#define TIRGGER_FORWARD_TIME_THRESHOLD 60
#define TIRGGER_BACK_TIME_THRESHOLD 60

//拨弹盘转速
#define   V_TIRGGER_01 -213.33f  //76.8
#define   V_TIRGGER_02 -213.33f*2.0f
#define   V_TIRGGER_03 -213.33f*3.0f
#define   V_TIRGGER_04 -213.33f*4.0f
#define   V_TIRGGER_05 -213.33f*5.0f
#define   V_TIRGGER_06 -213.33f*6.0f
#define   V_TIRGGER_07 -213.33f*7.0f
#define   V_TIRGGER_08 -213.33f*8.0f
#define   V_TIRGGER_09 -213.33f*9.0f
#define   V_TIRGGER_10 -213.33f*10.0f 
#define   V_TIRGGER_11 -213.33f*11.0f
#define   V_TIRGGER_12 -213.33f*12.0f
#define   V_TIRGGER_13 -213.33f*13.0f
#define   V_TIRGGER_14 -213.33f*14.0f
#define   V_TIRGGER_15 -213.33f*15.0f//正在用
#define   V_TIRGGER_16 -213.33f*16.0f
#define   V_TIRGGER_17 -213.33f*17.0f
#define   V_TIRGGER_18 -213.33f*18.0f
#define   V_TIRGGER_19 -213.33f*19.0f
#define   V_TIRGGER_20 -213.33f*20.0f
#define   V_TIRGGER_21 -213.33f*21.0f
#define   V_TIRGGER_22 -213.33f*22.0f
#define   V_TIRGGER_23 -213.33f*23.0f
#define   V_TIRGGER_24 -213.33f*24.0f
#define   V_TIRGGER_25 -213.33f*25.0f
#define   V_TIRGGER_26 -213.33f*26.0f
#define   V_TIRGGER_27 -213.33f*27.0f
#define   V_TIRGGER_28 -213.33f*28.0f
#define   V_TIRGGER_29 -213.33f*29.0f
#define   V_TIRGGER_30 -213.33f*30.0f



#endif


