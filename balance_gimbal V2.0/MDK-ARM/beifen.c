/***********************************************************************************************************************
C文件
#include "Steering_UI.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "can_receive.h"
#include "CAN_transmit.h"
#include "bsp_pid.h"
#include "ins_task.h"
#include "gimbal_task.h"
#include "chassis_task.h"
#include "referee.h"
#include "shoot_bd_task.h"
#include "shoot_mc_task.h"
#include "mode_task.h"
#include "sent_task.h"
#include "Nautilus_UI.h"
#include "can_receive.h"

UI_date_t UI_date;

void StartUITask(void const * argument)
{
  
  for(;;)
  {
		UI_ID_Set();
		
		if(rc_ctrl.keyboard.key_G == 1)      //按G刷新
		{
			UI_reset();				
		}
		else 
		{
			UI_Pitch_angle();
			UI_Yaw_angle();
			UI_shoot_speed();
			UI_shoot_num();
			UI_chassis_mode();
			UI_gimbal_direction();
			UI_shoot_mode();
			UI_controls_mode();
			UI_SuperCAP_Voltage();
			
			
			
UI_SendGraph(7,UI_date.Pitch_Angle,UI_date.Yaw_Angle,UI_date.shoot_speed,UI_date.shoot_num,UI_date.chassis_mode,UI_date.gimbal_direction,UI_date.shoot_mode);
			osDelay(10);
			UI_SendGraph(1,UI_date.controls_mode);
						
		}
		
    osDelay(10);
  }
}

//字母动态
//数字静态
void UI_reset (void)
{
	Float_Draw(&UI_date.Pitch_Angle, "abc" , UI_Graph_ADD , 0 ,UI_Color_Orange , 15 , 2 , 3 , 1050 , 540 , -INS.Roll );
	Float_Draw(&UI_date.Yaw_Angle, "abd" , UI_Graph_ADD , 0 ,UI_Color_Orange , 15 , 2 , 3 , 950 , 540 , INS.Yaw );
	Float_Draw(&UI_date.shoot_speed, "abe" , UI_Graph_ADD , 0 ,UI_Color_Green , 15 , 2 , 3 , 850 , 540 , shoot_data.initial_speed );
	Float_Draw(&UI_date.shoot_num, "abf" , UI_Graph_ADD , 0 ,UI_Color_Green , 15 , 2 , 3 , 750 , 540 ,  projectile_allowance.projectile_allowance_17mm);
	Circle_Draw(&UI_date.chassis_mode, "abg" , UI_Graph_ADD , 0 , UI_Color_Green , 8 , 795 , 150 , 15);
	Circle_Draw(&UI_date.gimbal_direction, "abh" , UI_Graph_ADD , 0 , UI_Color_Green , 8 , 570 , 230 , 15);
	Circle_Draw(&UI_date.shoot_mode, "abi" , UI_Graph_ADD , 0 , UI_Color_Orange , 8 , 450 , 540 , 15);
	Circle_Draw(&UI_date.controls_mode, "abj" , UI_Graph_ADD , 0 , UI_Color_Orange , 8 , 425 , 600 , 15);
	Float_Draw(&UI_date.SC_Vol, "abk", UI_Graph_ADD, 0, UI_Color_Cyan, 40, 2, 3, 200, 700, SuperCap.SC_VOL);
	
  UI_SendGraph(7,UI_date.Pitch_Angle,UI_date.Yaw_Angle,UI_date.shoot_speed,UI_date.shoot_num,UI_date.chassis_mode,UI_date.gimbal_direction,UI_date.shoot_mode);
	osDelay(10);
  UI_SendGraph(1,UI_date.controls_mode);
	vTaskDelay(10);

}




void UI_ID_Set(void)
{
	Robot_ID = robot_status.robot_id;
	Cilent_ID = Robot_ID + 0x0100;
}




//动态UI
void UI_Pitch_angle(void)
{
	if(mode.shoot_mc_state == SHOOT_MC_CLOSE)
		Float_Draw(&UI_date.Pitch_Angle, "abc" , UI_Graph_Change , 0 ,UI_Color_Orange , 15 , 2 , 3 , 1050 , 540 , -INS.Roll );
	else
		Float_Draw(&UI_date.Pitch_Angle, "abc" , UI_Graph_Change , 0 ,UI_Color_Green , 15 , 2 , 3 , 1050 , 540 , -INS.Roll );
}


void UI_Yaw_angle(void)
{
	if(mode.shoot_mc_state == SHOOT_MC_CLOSE)
		Float_Draw(&UI_date.Yaw_Angle, "abd" , UI_Graph_Change , 0 ,UI_Color_Orange , 15 , 2 , 3 , 950 , 540 , INS.Yaw );
	else
		Float_Draw(&UI_date.Yaw_Angle, "abd" , UI_Graph_Change , 0 ,UI_Color_Green , 15 , 2 , 3 , 950 , 540 , INS.Yaw );
}

void UI_shoot_speed(void)
{
	if(shoot_data.initial_speed>24.5&&shoot_data.initial_speed<23.5)
		Float_Draw(&UI_date.shoot_speed, "abe" , UI_Graph_Change , 0 ,UI_Color_Green , 15 , 2 , 3 , 850 , 540 , shoot_data.initial_speed );
	else
		Float_Draw(&UI_date.shoot_speed, "abe" , UI_Graph_Change , 0 ,UI_Color_Orange , 15 , 2 , 3 ,850 , 540 , shoot_data.initial_speed );
}

void UI_shoot_num(void)
{
		Float_Draw(&UI_date.shoot_num, "abf" , UI_Graph_Change , 0 ,UI_Color_Green , 15 , 2 , 3 , 750 , 540 ,  projectile_allowance.projectile_allowance_17mm);
}

void UI_chassis_mode(void)
{
	if(chassis_state == FOLLOW)
	Circle_Draw(&UI_date.chassis_mode, "abg" , UI_Graph_Change , 0 , UI_Color_Green , 8 , 795 , 150 , 15);
  if(chassis_state == TUOLUO)
	Circle_Draw(&UI_date.chassis_mode, "abg" , UI_Graph_Change , 0 , UI_Color_Yellow , 8 , 795 , 150 , 15);
	if(chassis_state == CHASSIS_WEAK)
	Circle_Draw(&UI_date.chassis_mode, "abg" , UI_Graph_Change , 0 , UI_Color_Orange , 8 , 795 , 150 , 15);
}

void UI_gimbal_direction(void)
{
	if(yaw_chassic == 1540)
	Circle_Draw(&UI_date.gimbal_direction, "abh" , UI_Graph_Change , 0 , UI_Color_Green , 8 , 570 , 230 , 15);
  if(yaw_chassic == 5630)
	Circle_Draw(&UI_date.gimbal_direction, "abh" , UI_Graph_Change , 0 , UI_Color_Orange , 8 , 570 , 230 , 15);
}


void UI_shoot_mode(void)
{
	if(shoot_bd_state == SHOOT_BD_SINGLE)
		Circle_Draw(&UI_date.shoot_mode, "abi" , UI_Graph_Change , 0 , UI_Color_Green , 8 , 1015 , 150 , 15);
	if(shoot_bd_state == SHOOT_BD_LONG)
		Circle_Draw(&UI_date.shoot_mode, "abi" , UI_Graph_Change , 0 , UI_Color_Yellow , 8 , 1015 , 150 , 15);
	if(shoot_bd_state == SHOOT_BD_WEAK)
		Circle_Draw(&UI_date.shoot_mode, "abi" , UI_Graph_Change , 0 , UI_Color_Orange , 8 , 1015 , 150 , 15);
}


void UI_controls_mode(void)
{
	if(rc_ctrl.keyboard.flag_B)
		Circle_Draw(&UI_date.controls_mode, "abj" , UI_Graph_Change , 0 , UI_Color_Green , 8 , 425 , 600 , 15);
  else
		Circle_Draw(&UI_date.controls_mode, "abj" , UI_Graph_Change , 0 , UI_Color_Orange , 8 , 425 , 600 , 15);
}



float SC_VOL_last;
void UI_SuperCAP_Voltage(void)
{

		if((SuperCap.SC_VOL-SC_VOL_last)<=0.2f || (SuperCap.SC_VOL-SC_VOL_last)>=-0.2f){
			Float_Draw(&UI_date.SC_Vol, "abk", UI_Graph_Change, 0, UI_Color_Cyan, 40, 2, 3, 200, 700, SuperCap.SC_VOL);//修改
		}
		SC_VOL_last = SuperCap.SC_VOL;
	
}




//静态UI
//竖线是1，横线是2；
void UI_sight_gun(void)
{
	Line_Draw(&UI_date.gun_sight_axis11, "111" , UI_Graph_Change , 0 , UI_Color_Green , 2 , 960, 800, 960, 280);


}


******************************************************************************************************************************************/







/***************************************************************************************************************************************************
H文件
#include "Nautilus_UI.h"
void UI_reset (void);
void StartUITask(void const * argument);
void UI_ID_Set(void);
void UI_init(void);

void UI_Pitch_angle(void);
void UI_Yaw_angle(void);
void UI_shoot_speed(void);
void UI_shoot_num(void);
void UI_chassis_mode(void);
void UI_gimbal_direction(void);
void UI_shoot_mode(void);
void UI_controls_mode(void);
void UI_sight_gun(void);
void UI_SuperCAP_Voltage(void);

typedef struct
{
	//动态
	FloInt_Data_t  Pitch_Angle;
	FloInt_Data_t  Yaw_Angle;
	FloInt_Data_t  shoot_speed;
	FloInt_Data_t  shoot_num;
	Graph_Data_t   chassis_mode;
	Graph_Data_t   gimbal_direction;
	Graph_Data_t   shoot_mode;
	Graph_Data_t   controls_mode;
	FloInt_Data_t  SC_Vol;
	//静态
	Graph_Data_t   gun_sight_axis11;
	Graph_Data_t   gun_sight_axis12;
	Graph_Data_t   gun_sight_axis13;
	Graph_Data_t   gun_sight_axis14;
	Graph_Data_t   gun_sight_axis21;
	Graph_Data_t   gun_sight_axis22;
	Graph_Data_t   gun_sight_axis23;
	Graph_Data_t   gun_sight_axis24;
	
	
}UI_date_t;

extern UI_date_t UI_date;
*************************************************************************************************************/








