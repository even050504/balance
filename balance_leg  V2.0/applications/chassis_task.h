#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "pid.h"
#include "stdbool.h"
#include "kalman_filter.h"
#include "kalman.h"

//转矩系数
//关节电机
#define JOINT_TOR 1.0f
//轮电机
#define WHEEL_TOR 3326.263229f   //I = T * WHEEL_TOR(X--ROLL减速箱)(3508)
//#define WHEEL_TOR 0.0028f //脉塔7015

//关节电机复位角度
#define LEFT_JOINT_FRONT_ANGLE  97.1f
#define LEFT_JOINT_BACK_ANGLE  75.8f
#define RIGHT_JOINT_FRONT_ANGLE   60.7f
#define RIGHT_JOINT_BACK_ANGLE  -98.7f

//关节电机标定角度  
#define LEFT_JOINT_FRONT_ANGLE_ST   164.0f
#define LEFT_JOINT_BACK_ANGLE_ST    -22.42f//-36.9f  
#define RIGHT_JOINT_FRONT_ANGLE_ST  -166.8f
#define RIGHT_JOINT_BACK_ANGLE_ST   56.56f 

#define LEG_LENGTH_OFFECT 0.0f
// 底盘参数
#define SMALL_LEG 0.254f          // 小腿
#define BIG_LEG 0.215f             // 大腿
#define JOINT_DISTANCE 0.0f     // 关节间距
#define WHEEL_RADIUS 0.0635f       // 轮子半径
#define WHEEL_DISTANCE 0.42f      // 轮子间距
   

//跳跃参数
//时间参数
#define JUMP_STRETCH_TIME_SECOND 0.16f    //伸腿时间
#define JUMP_SHRINK_TIME_SECOND  0.315f   //收腿时间
#define JUMP_RETENT_TIME_SECOND  0.0f    //空中时间

#define JUMP_STRETCH_TIME_FIRST 0.18f    //伸腿时间
#define JUMP_SHRINK_TIME_FIRST  0.35f   //收腿时间
#define JUMP_RETENT_TIME_FIRST  0.0f    //空中时间
  
//跳跃力矩参数
#define JUMP_STRETCH_POWER  260.0f //伸腿力矩
#define JUMP_SHRINK_POWER   -200.0f //收腿力矩
#define JUMP_KEEP_POWER     100.0f //保持力矩

#define JUMP_STRETCH_POWER_FIRST  280.0f //伸腿力矩

//质量参数
#define M_WHEEL 0.17f//0.15f  
 #define M_BODY 22.21f 
#define M_LEG 1.88f

#define LEG_SPRING 90.0f//70.0f 

#define BALANCE_GRAVITY_BIAS 0
#define ROLL_GRAVITY_BIAS 0.03f
#define MAX_ACC_REF 0.7f
#define MAX_DIST_TRACK 0.1f
#define MAX_VEL_TRACK 0.5f

#define CENTER_IMU_R 0.13f // IMU距离旋转中心的距离
#define CENTER_IMU_W  0.0175f       //前后
#define CENTER_IMU_L -0.05677f       //左右
#define CENTER_IMU_H  0.02639f       //上下
#define CENTER_IMU_THETA 0.9768f

#define VEL_PROCESS_NOISE 25  // 速度过程噪声
#define VEL_MEASURE_NOISE 800 // 速度测量噪声
#define VEL_MEASURE_NOISE_SLIP 1000000 // 速度打滑测量噪声
//#define ACCEL_PROCESS_NOISE 25  // 加速度过程噪声
//#define ACCEL_MEASURE_NOISE 800 // 加速度测量噪声
// 同时估计加速度和速度时对加速度的噪声
// 更好的方法是设置为动态,当有冲击时/加加速度大时更相信轮速
#define ACC_PROCESS_NOISE 2000 // 加速度过程噪声
#define ACC_MEASURE_NOISE 0.01 // 加速度测量噪声

#define Xb 0
#define Yb 1
#define Xc 2
#define Yc 3
#define Xd 4
#define Yd 5


typedef struct 
{
	// joint数据
	float phi1, phi3, phi2, phi4, phi0;
	float phi1_w, phi4_w, phi2_w, phi0_w; 
	float T_back_m, T_front_m; //反馈的力矩
	
	// wheel数据
	float w_ecd;      // 电机编码器速度
	float wheel_dist; // 单侧轮子的位移
	float wheel_w;    // 单侧轮子的速度
	float body_v;     // 测量的机体速度
	float T_wheel;    // 轮子的力矩
	float real_T_wheel; //轮子实际力矩
	
	// 连杆数据
	float theta, theta_w, theta_w_dot,last_theta,last_theta_w; // 杆和垂直方向的夹角,为控制状态之一
	float leg_length, leg_length_dot, last_leg_length_dot, leg_length_ddot;  //腿长
	float height, height_v; //腿的竖直高度
	float coord[6]; // xb yb xc yc xd yd 坐标
	float z_w_ddot; // 轮毂竖直加速度
	float spring_leg_F; //气弹簧弹力
	float leg_F_N; // 计算的腿部支持力
	float wheel_v; //轮毂实际旋转和前进速度
	float measure_F; //腿部实际推力
	float measure_zw;
  float contact_ground; //离地概率
	//目标值
	float F_leg, T_hip;       //轮子沿腿的支持力 ，腿对机体的转矩
	float T_back, T_front;    //输出力矩
	float target_leg_length;  //目标腿长	
	float target_theta;       //起身腿部旋转目标角度
	float target_theta_w;     //起身腿部旋转目标角速度
	
	//LQR计算的力矩	
	float T_wheel_balance;        //轮毂平衡力矩
	float T_wheel_yaw;            //轮毂转向力矩
	float T_wheel_speed;          //轮毂速度力矩
	float T_joint_balance;        //关节平衡力矩
	float T_joint_yaw;            //关节转向力矩
	float T_joint_speed;          //关节速度力矩
	float wheel_speed_offect[2];  //轮毂补偿力矩
}LEGParam;

typedef struct
{
	bool key_jump;                            //跳跃按键
	bool key_top;                             //陀螺按键
	bool key_chassis_weak;                    //无力按键

	bool chassis_if_reversing;                // 机体是否需要逆转
	bool if_step_up;                          // 是否上台阶
	bool if_stand;
	bool if_jump;
	bool if_slipping;                         // 是否有轮子打滑   
	bool if_gamble_syn;                       // 云台是否同步完成
	bool if_need_gimbal_ready;                // 云台是否需要准备
	bool if_need_gimbal_weak;                 // 云台 是否需要无力
	bool if_enable;                           // 电机是否使能
	bool if_gimbal_turn_over;                 // 掉头过程中底盘不动
	bool yaw_chassis_dirtection;              // 底盘朝向
	bool if_chassis_top_stop;                 // 是否陀螺缓停
	int  if_first_gimbal_syn;                 // 判断是否是第一次进入云台回正模式
	bool if_second_jump;                      // 是否二段跳
	
	bool if_super_warning;                    // 是否超电错误
}ChassisFlag;


typedef struct
{
	uint8_t            rc_ctrl_sl;            //遥控器左拨杆
	uint8_t            rc_ctrl_sr;            //遥控器右拨杆            //1+1=2
	
	int                rc_ctrl_ch0;           //右边上下通道
	int                rc_ctrl_ch2;           //右边左右通道（加负号）
	
	uint8_t            rc_ctrl_key_w;
	uint8_t            rc_ctrl_key_s;
	uint8_t            rc_ctrl_key_a;
	uint8_t            rc_ctrl_key_d;
	uint8_t            rc_ctrl_key_q;
	uint8_t            rc_ctrl_key_e;
	uint8_t            rc_ctrl_key_r;
	uint8_t            rc_ctrl_key_shift;
	uint8_t            rc_ctrl_key_ctrl;
	uint8_t            rc_ctrl_key_f;
	uint8_t            rc_ctrl_key_g;   
	uint8_t            rc_ctrl_key_z;
	uint8_t            rc_ctrl_key_x;
	uint8_t            rc_ctrl_key_c;
	uint8_t            rc_ctrl_key_v;
	uint8_t            rc_ctrl_key_b;                                //6+2=8
}Remote_t;

typedef struct
{	  
	  ChassisFlag chassis_flag;                 // 底盘标识符结构体	
	  Remote_t remote;                          // 遥控器结构体
//用于roll力矩补偿
	  float slope_angle;                        // roll斜坡角度
	  float slope_h;                            // roll斜坡高度
	  float FN_yaw;                             // 急转弯力矩补偿
	  float FN_Roll;                            // Roll轴补偿力矩

//用于卡尔曼滤波器估计速度	
    float measure_chassis_v;                  // 底盘速度测量值
	  float limit_chassis_v;                    // 限幅后底盘目标速度
    float chassis_v_cov;                      // 速度方差

//底盘目标值
		float target_chassis_v;                   // 底盘目标速度	
	  float target_yaw;                         // 底盘目标yaw	
	  float target_yaw_w;                       // 底盘目标yaw_w
	  float target_angle;       //暂用
	  float rc_ctrl_ch1;                        // 遥控器值
	
//底盘实际值	
    float accel,accel_last;                   // 水平方向加速度,用于计算速度预测值
    float distance;                           // 底盘位移距离
    float chassis_v;                          // 底盘实际速度
    float yaw;                                // 底盘实际yaw
	  float yaw_w;                              // 底盘实际yaw角速度            
    float pitch;                              // 底盘实际pitch角度
		float pitch_w;                            // 底盘实际pitc角速度
    float roll;                               // 底盘roll角度
  	float roll_w;                             // 底盘roll角速度
		float jump_diatance;                     //底盘跳跃距离
		
//用于失控检测	
	  int out_of_cnt;                           // 失控计数
		
//用于轮毂力矩补偿
	  float pre_chassis_v,pre_chassis_yaw_speed; //预测速度和预测yaw速度 用于补偿轮毂力矩
//选择底盘陀螺方向
    int top_direction;                         //底盘陀螺方向
//功率限制 
    float p_limit_v;                           //功率速度限制
		float p_limit_w;                           //功率陀螺限制

//二段跳越相关
    float first_jump_end_time;                 // 记录第一次跳跃结束的时刻 (秒)
		float wait_second_jump_flag;               // 标记是否正在等待 0.8s 后的连跳
    
}ChassisParam;

  
typedef struct
{
  float chassis_roll;
	float left_height_v;
	float right_height_v;
	float left_theta_w;
	float right_theta_w;
}chassis_Filter_Data_t;


typedef struct
{
  float left_joint1_tor;
	float left_joint4_tor;
	float right_joint1_tor;
	float right_joint4_tor;
	float left_wheel_tor;
	float right_wheel_tor;
}chassis_tor_t;


typedef struct
{
  float j_[4];
  float	inv_j_[4];
}Jacobi_t;


typedef struct
{
  float chassis_speed_out;
  float chassis_angle_out;
}CHASSIS_PID_OUT_t;
extern CHASSIS_PID_OUT_t CHASSIS_PID_OUT;

void chassis_init(void);
void target_set(void);
float limit_function(float sum,float min,float max);
float speed_limit(void);
float limit_add_speed(float cur_speed, float speed_ref);
void param_set(void);
void VMC_leg(LEGParam *leg , ChassisParam *chassis);
void VMC_joint_torque(LEGParam *leg);
void LQRcalc(void);
void chassis_pid(void);
void motor_curr_tans(void);
void speed_slip_detect(void);
bool if_off_groud(LEGParam *leg);
void chassis_restart(LEGParam *leg);
bool if_out_of_control(void);
bool if_leg_same_side(void);
void FN_spring(LEGParam *leg);
float chassis_top_w(void);
float slope_limit(float cur_speed, float speed_ref ,float limit);
float moving_average_filtre_ROLl(float xn);
void chassis_Filter(void);
float chassis_power_v(void);
float get_contact_weight(LEGParam *leg); 


extern float front_m_l;
extern LEGParam left_leg,right_leg;
extern ChassisParam chassis;
extern chassis_tor_t chassis_tor;
extern pid_struct_t wz_angle,wz_speed;
extern pid_struct_t diverge;
extern pid_struct_t pid_left_length,pid_right_length;
extern	float qwqwp,qwqwm, V_wl,V_wr;
extern pid_struct_t pid_left_length,pid_right_length,pid_left_length_speed,pid_right_length_speed;
extern float chassis_delta;
extern 	float T[4][10];//F_leg,T_hip
extern float target_left_leg_length ,target_right_leg_length;
extern pid_struct_t pid_angle_roll,pid_speed_roll;
extern pid_struct_t pid_length_angle_roll,pid_length_speed_roll;
extern extKalman_t kalman_length_roll,kalman_length_roll_speed;
extern chassis_Filter_Data_t chassis_Filter_Data;
#endif
