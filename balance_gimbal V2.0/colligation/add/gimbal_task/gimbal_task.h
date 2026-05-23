#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H

#include "stdbool.h"
#include "bsp_pid.h"
#include "SMC.h" 

void StartGIMBALTask(void const * argument);
void gimbal_task_init(void);
void gimbal_task_pid_calc(void);
void gimbal_mode_rc(void);
void pitch_protect (void);
void gimbal_mode_key(void);
float pitch_offset(void);
void chassis_angle_std(void);
	
typedef struct
{
	//标志位
  int last_gimbal_mode;
	bool IF_FOLLOW_ALLOW;
	bool IF_MIDDLE;
	bool IF_TURN;
  bool IF_TURN_OVER;
	bool IF_NEED_READY;     //是否需要云台准备
	bool IF_READY;          
	bool IF_READY_OVER;     //云台是否准备好   
	bool IF_NEED_WEAK;      //云台是否需要无力
	bool vision_block;
	bool if_enable;
	bool if_transmit_break;
	//参数
	float yaw_tar;
  float pitch_tar;
	
	float yaw_vision_tar;
	float pitch_vision_tar;
	
	float yaw_v_vision_tar;
	float pitch_v_vision_tar;
	
	float yaw_a_vision_tar;
	float pitch_a_vision_tar;
	
	float kalman_yaw_tar;
	float kalman_pitch_tar;
	
	float lowpass_yaw_tar;
	float lowpass_pitch_tar;
	
	float lowpass_two_yaw_tar;
	float lowpass_two_pitch_tar;
	
	float pid_yaw_speed_out;
	float pid_pitch_speed_out;
	
	float pid_yaw_speed_vision_out;
	float pid_pitch_speed_vision_out;
	
	float pid_yaw_angle_vision_out;
	float pid_pitch_angle_vision_out;
	
	float last_yaw_vision_tar;
	float chassis_follow_yaw;
	
	float chassis_yaw_forward_w;
	float chassis_pitch_forward_w;
	float kalman_chassis_pitch_forward_w;
	
	//视觉标定角度
	float yaw_cal_mecheism_angle;
	float pitch_cal_mecheism_angle;	
	
}GIMBAL_t;
extern GIMBAL_t GIMBAL;

extern feedforward_control_t yaw_forward;
extern feedforward_control_t pitch_forward;

extern pid_struct_t pid_angle_yaw,pid_angle_pitch;   //无视觉pid
extern pid_struct_t pid_speed_yaw,pid_speed_pitch;
 
extern pid_struct_t pid_angle_yaw_vision_armor,pid_angle_pitch_vision_armor;  //装甲板自瞄pid
extern pid_struct_t pid_speed_yaw_vision_armor,pid_speed_pitch_vision_armor;

extern pid_struct_t pid_angle_yaw_vision_mechanism,pid_angle_pitch_vision_mechanism;  //打符pid
extern pid_struct_t pid_speed_yaw_vision_mechanism,pid_speed_pitch_vision_mechanism;
extern float pitch_offset_k;


extern vision_feedforward_control_t yaw_vision_forward_V;
extern vision_feedforward_control_t pitch_vision_forward_V;

extern vision_feedforward_control_t yaw_vision_forward_mechanism_V;
extern vision_feedforward_control_t pitch_vision_forward_mechanism_V;

extern vision_feedforward_control_t yaw_vision_forward_a;
extern vision_feedforward_control_t pitch_vision_forward_a;

extern vision_feedforward_control_t yaw_vision_forward_mechanism_a;
extern vision_feedforward_control_t pitch_vision_forward_mechanism_a;

extern feedforward_control_t pitch_vision_forward;

extern feedforward_control_t yaw_vision_forward_mechanism;
extern feedforward_control_t pitch_vision_forward_mechanism;

extern vision_feedforward_control_t yaw_vision_forward_V_GUARD;
extern vision_feedforward_control_t pitch_vision_forward_V_GUARD;

extern vision_feedforward_control_t yaw_vision_forward_a_GUARD;
extern vision_feedforward_control_t pitch_vision_forward_a_GUARD;


extern FTSMC_struct_t FTSMC_yaw;
extern FTSMC_struct_t FTSMC_pitch;
extern FTSMC_struct_t FTSMC_vision_pitch;
extern FTSMC_struct_t FTSMC_vision_yaw;
extern FTSMC_struct_t FTSMC_vision_yaw_guard;
extern FTSMC_struct_t FTSMC_vision_pitch_guard;
#endif
