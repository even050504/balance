#include "vofa.h"
#include "usart.h"
#include "cmsis_os.h"
#include "gimbal_task.h"
#include "ins_task.h" 
#include "bsp_dwt.h"
#include "tirgger.h"
#include "shoot.h"
#include "can_receive.h"
#include "vision_task.h"
#include "mode_task.h"
#include "remote_control.h" 
#include "bsp_transmit.h"

uint32_t vofa_time = 0;
extern int dm_a,dm_b;
Vofa_data_m_2 Vofa_data_2={.tail={0x00,0x00,0x80,0x7f}};
Vofa_data_m_4 Vofa_data_4={.tail={0x00,0x00,0x80,0x7f}};
Vofa_data_m_8 Vofa_data_8={.tail={0x00,0x00,0x80,0x7f}};
extern int asas1,asas2,heat_cnt;
extern float yaw_forward_chassis,pitch_forward_chassis;
float gimbal_t=0;
void StartVOFATask(void const * argument)
{
  for(;;)
  {
		gimbal_t = HAL_GetTick()/1000.0f;
//			Vofa_Send_Data8( GIMBAL.yaw_tar , INS.YawTotalAngle , GIMBAL.pitch_tar , INS.Pitch ,judge_shoot() ,INS.Gyro[2] ,Rx_Vision_Message.enable_yaw_diff.d/2.5f , Rx_Vision_Message.enable_pitch_diff.d );
//		Vofa_Send_Data8( GIMBAL.yaw_vision_tar , INS.YawTotalAngle , GIMBAL.pitch_vision_tar , INS.Pitch ,Rx_Vision_Message.appear ,GIMBAL.vision_block , IF_DISCERN()   ,judge_shoot());
		Vofa_Send_Data8( GIMBAL.yaw_vision_tar , INS.YawTotalAngle , GIMBAL.pitch_vision_tar , INS.Pitch ,yaw_vision_forward_V_GUARD.output, yaw_vision_forward_a_GUARD.output , pitch_vision_forward_V_GUARD.output, pitch_vision_forward_a_GUARD.output);
//		Vofa_Send_Data8( mode.gimbal_state , judge_shoot() , judge_shoot() , Rx_Vision_Message.YAW.d ,Rx_Vision_Message.PITCH.d ,yaw_vision_forward_a.output ,GIMBAL.pid_yaw_angle_vision_out ,INS.Gyro[2]  );
//		Vofa_Send_Data8(motor[SHOOT_LEFT].speed_rpm , -motor[SHOOT_RIGHT].speed_rpm , SHOOT.v_shoot , SHOOT.initial_speed , SHOOT.last_shoot_num , SHOOT.real_shoot_num,SHOOT.shoot_left_out , SHOOT.shoot_right_out);
//Vofa_Send_Data8(motor[SHOOT_LEFT].speed_rpm , -motor[SHOOT_RIGHT].speed_rpm ,SHOOT.real_shoot_heat,USART_Rx_data.real_heat ,motor[SHOOT_LEFT].given_current ,motor[SHOOT_RIGHT].given_current ,asas1,heat_cnt );

		//		Vofa_Send_Data4(motor[0].given_current,motor[1].given_current,motor[2].given_current,motor[3].given_current);
//		  Vofa_Send_Data2(BMI088.Accel[0],INS.MotionAccel_b[0]);
	//	Vofa_Send_Data4(shoot_data.initial_speed,SHOOT.v_shoot,-motor[6].speed_rpm,motor[5].speed_rpm);
//		  Vofa_Send_Data2(GIMBAL.last_yaw_vision_tar,Rx_Vision_Message.Vision_Yaw_Angle.d);
		 //Vofa_Send_Data8(pid_angle_yaw.output, yaw_forward.output ,GIMBAL.yaw_tar,INS.YawTotalAngle,pid_angle_yaw.i_out,USART_Rx_data.data_4, USART_Rx_data.data_5,rc_ctrl.rc.WHEEL_State);//
//		Vofa_Send_Data8(power_heat_data.buffer_energy,SuperCAP.Real_Power,robot_status.chassis_power_limit,SuperCAP.C_Vol,SuperCAP.C_Power,SuperCAP.Mode_C,0,0);
//Vofa_Send_Data4( USART_Rx_data.initial_speed.d , USART_Rx_data.shooter_barrel_heat_cool.d , USART_Rx_data.shooter_barrel_heat_limit.d,0);		
		task_time_delta.vofa_delta = DWT_GetDeltaT(&vofa_time);
    vTaskDelay(10);
  }
}

void Vofa_Send_Data2(float data1, float data2)
{ 
    Vofa_data_2.ch_data[0] = data1;
    Vofa_data_2.ch_data[1] = data2;
    HAL_UART_Transmit_DMA(&huart6, (uint8_t *)&Vofa_data_2, sizeof(Vofa_data_2));   
//    CDC_Transmit_FS((uint8_t *)&Vofa_data_2,sizeof(Vofa_data_2)); 
}

void Vofa_Send_Data4(float data1, float data2,float data3, float data4)
{
    Vofa_data_4.ch_data[0] = data1;
    Vofa_data_4.ch_data[1] = data2;
    Vofa_data_4.ch_data[2] = data3;
    Vofa_data_4.ch_data[3] = data4;
    HAL_UART_Transmit_DMA(&huart6, (uint8_t *)&Vofa_data_4, sizeof(Vofa_data_4));   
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
    HAL_UART_Transmit_DMA(&huart6, (uint8_t *)&Vofa_data_8, sizeof(Vofa_data_8));   
}

