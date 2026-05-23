#include "vofa.h"
#include "usart.h"
#include "cmsis_os.h"
#include "ins_task.h" 
#include "bsp_dwt.h"
#include "can_receive.h"
#include "referee.h"
#include "mode_task.h"
#include "chassis_task.h"
#include "chassis_power_control.h"
#include "bsp_transmit.h"
#include "struct_typedef.h"
#include "tirgger_task.h"
#include "tof_f.h"

uint32_t vofa_time = 0;
extern 	float V_wl,V_wr, front_m_l,front_m_r,qwed1,qwed	 , limit_w,limit_angle ;
Vofa_data_m_2 Vofa_data_2={.tail={0x00,0x00,0x80,0x7f}};
Vofa_data_m_4 Vofa_data_4={.tail={0x00, 0x00,0x80,0x7f}};
Vofa_data_m_8 Vofa_data_8={.tail={0x00,0x00,0x80,0x7f}};
int qww=0;
extern HAL_StatusTypeDef can_1_DM,can_2_DM, can_1_DJ,can_2_DJ, asd1,asd2,asd3 ;
extern float initial_give_power[2],aea1,aea2,aea3;
extern int awww,asas1,asas2,awed;
extern pid_struct_t restart_joint_angle_back_l,restart_joint_angle_front_l,//关节电机复位pid角度环
             restart_joint_angle_back_r,restart_joint_angle_front_r,
						 restart_joint_speed_back_l,restart_joint_speed_front_l,//关节电机复位pid速度环
             restart_joint_speed_back_r,restart_joint_speed_front_r;
extern pid_struct_t chassis_wz;
extern   float offset_x,offset_z;
float weqw=0,aca;
extern 	 float target_x_offset;
extern float chassis_left_F_yaw,chassis_right_F_yaw;
void StartVOFATask(void const *
 	argument)  
{  
  for(;;)
  {qww++;
//				TOFTask();
//		Vofa_Send_Data8( (TOF[0].dis/100.0f) , (chassis.chassis_v * 0.29f + 0.086f) , (chassis.chassis_v * 0.26f + 0.086f) ,if_jump_(),kalman_length_roll_speed.X_now ,leg[0][1].Angle,left_leg.leg_length , right_leg.leg_length );
//				Vofa_Send_Data8( left_leg.F_leg, right_leg.F_leg, left_leg.height, right_leg.height, pid_left_length_speed.output,pid_right_length_speed.output , left_leg.spring_leg_F , INS.MotionAccel_n[Z] );
//		Vofa_Send_Data8(  left_leg.target_leg_length, right_leg.target_leg_length ,target_x_offset , left_leg.theta/0.01745, right_leg.theta/0.01745f ,  left_leg.height, right_leg.height,chassis.pitch/0.01745f);
//		Vofa_Send_Data8( chassis.p_limit_v ,  chassis.chassis_v,   SuperCAP.cap_v ,TOF[0].dis/100.0f , SuperCAP.real_power, pid_speed_roll.output , left_leg.leg_length , right_leg.leg_length );
//	Vofa_Send_Data8(mode.chassis_state , mode.chassis_stand_state , chassis.pitch/0.01745f , left_leg.theta/0.01745f ,right_leg.theta/0.01745f , left_leg.leg_length  ,right_leg.leg_length , if_off_groud(&right_leg));
//Vofa_Send_Data8( pid_angle_roll.output, pid_speed_roll.output , (chassis.chassis_v * 0.27f + 0.086f) ,kalman_length_roll.X_now/0.01745f,kalman_length_roll_speed.X_now ,chassis.roll_w,chassis.pitch/0.01745f , chassis.roll/0.01745f );
//				Vofa_Send_Data8( mode.tirgger_state , TIRGGER.ecd_total , motor[TIRGGER_motor].total_ecd , TIRGGER.pid_tirgger_out , motor[TIRGGER_motor].speed_rpm ,0,left_leg.theta/0.01745f,right_leg.theta/0.01745f);
		Vofa_Send_Data8(SuperCAP.dcdc_c ,SuperCAP.real_power ,SuperCAP.cap_v, chassis.p_limit_w , chassis.p_limit_v , powerlimit.set_power , power_heat_data.buffer_energy , powerlimit.referee_max_power);
//						Vofa_Send_Data8(awww ,chassis.target_yaw_w/0.01745f , chassis.yaw_w/0.01745f , left_leg.height , right_leg.height , SuperCAP.cap_v ,powerlimit.referee_max_power,0);
//				Vofa_Send_Data8(awww ,SuperCAP.real_power , powerlimit.initial_total_power , powerlimit.set_power , power_heat_data.buffer_energy , SuperCAP.cap_v ,powerlimit.referee_max_power,SuperCAP.cap_c);
//    Vofa_Send_Data4(pm.pm_power , motor[1].given_current , motor[1].speed_rpm , 0);
//		Vofa_Send_Data8(initial_give_power[0] , initial_give_power[1] , powerlimit.initial_total_power , power_heat_data.buffer_energy ,pm.pm_power , powerlimit.T_Yaw_factor, left_leg.T_wheel_yaw*powerlimit.T_Yaw_factor  + left_leg.T_wheel_speed*powerlimit.T_Speed_factor   , left_leg.T_wheel_yaw + left_leg.T_wheel_speed );
//		Vofa_Send_Data8(powerlimit.referee_max_power , initial_give_power[0]+initial_give_power[1] , power_heat_data.buffer_energy , motor[0].ecd, motor[1].ecd, mode.chassis_state, USART_Rx_data.target_yaw.d,0);
//				Vofa_Send_Data8(INS.Gyro[X] , INS.Gyro[Y] , INS.Gyro[Z] ,INS.dgyro[X] , INS.dgyro[Y] , INS.dgyro[Z],INS.MotionAccel_b[X] , INS.MotionAccel_b[Z]);
//		  Vofa_Send_Data8( left_leg.leg_length , left_leg.target_leg_length , right_leg.leg_length ,right_leg.target_leg_length , left_leg.leg_F_N , right_leg.leg_F_N, USART_Rx_data.rc_ctrl_ch0, USART_Rx_data.target_yaw);
//		Vofa_Send_Data8(left_leg.theta/0.01745f , right_leg.theta/0.01745f , left_leg.leg_F_N ,right_leg.leg_F_N ,left_leg.leg_length ,right_leg.leg_length,left_leg.wheel_v , right_leg.wheel_v);
//		Vofa_Send_Data8(left_leg.T_front,left_leg.T_front_m,left_leg.T_back,left_leg.T_back_m,right_leg.T_front,right_leg.T_front_m,right_leg.T_back,right_leg.T_back_m);			
//		Vofa_Send_Data4(left_leg.F_leg,pid_left_length.output,right_leg.F_leg,pid_right_length.output);
//		Vofa_Send_Data8(leg_motor[0][0].if_break , leg_motor[0][1].if_break, leg_motor[1][0].if_break, leg_motor[1][1].if_break, mode.chassis_jump_state  ,USART_Rx_data.if_transmit_break  ,left_leg.height , right_leg.height);
		
//		Vofa_Send_Data8(leg[0][0].Torque,leg[0][1].Torque,chassis_tor.left_joint1_tor,chassis_tor.left_joint4_tor ,chassis_tor.right_wheel_tor,motor[0].speed_rpm,chassis_tor.left_wheel_tor,motor[0].given_current );	
//		task_time_delta.vofa_delta = DWT_GetDeltaT(&vofa_time);
	
    vTaskDelay(10);
  }
}
 
void Vofa_Send_Data2(float data1, float data2)
{
    Vofa_data_2.ch_data[0] = data1;
    Vofa_data_2.ch_data[1] = data2;
    HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&Vofa_data_2, sizeof(Vofa_data_2));  
	
//    CDC_Transmit_FS((uint8_t *)&Vofa_data_2,sizeof(Vofa_data_2)); 
}

void Vofa_Send_Data4(float data1, float data2,float data3, float data4)
{
    Vofa_data_4.ch_data[0] = data1;
    Vofa_data_4.ch_data[1] = data2; 
    Vofa_data_4.ch_data[2] = data3;
    Vofa_data_4.ch_data[3] = data4;
    HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&Vofa_data_4, sizeof(Vofa_data_4));   
}

void Vofa_Send_Data8(float data1, float data2,float data3, float data4,float data5, float data6,float data7, float data8)
{ 
    Vofa_data_8.ch_data[0] = data1;
    Vofa_data_8.ch_data[1] = data2;
    Vofa_data_8.ch_data[2] = data3;
    Vofa_data_8.ch_data[3] = data4;
    Vofa_data_8.ch_data[4] = data5;
    Vofa_data_8.ch_data[5] = data6;
    Vofa_data_8.ch_data[6] = data7;
    Vofa_data_8.ch_data[7] = data8;
    HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&Vofa_data_8, sizeof(Vofa_data_8));    
}


