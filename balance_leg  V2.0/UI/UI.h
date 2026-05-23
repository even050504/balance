#ifndef UI_H
#define UI_H
#include "UI_typedef.h"
#include "referee.h"
#include "math.h"

typedef struct
{
	
	ui_interface_line_t  GUN_Sight_MainAxis;//瞄准镜中轴
	ui_interface_line_t  GUN_Sight_LateralAxis_1;//横轴线 1
	ui_interface_line_t  GUN_Sight_LateralAxis_2;//横轴线 2
	ui_interface_line_t  GUN_Sight_LateralAxis_3;//横轴线 3
	ui_interface_line_t  GUN_Sight_Centerline;//中心弹道线
	ui_interface_line_t  GUN_Mirror_Line;
	ui_interface_round_t GUN_Down_Circle;         //落点圆
	
	ui_interface_line_t  Margin_L_Line_1;//车体左斜线
	ui_interface_line_t  Margin_L_Line_2;//车体左横线
	ui_interface_line_t  Margin_R_Line_1;//车体右斜线
	ui_interface_line_t  Margin_R_Line_2;//车体右横线

	ui_interface_line_t  Hit_Line_1;//命中距离线
	ui_interface_line_t  Hit_Line_2;
	ui_interface_line_t  Hit_Line_3;
	
	ui_interface_round_t Gimbal_Dire_Circle;
}UI_STAY_T;

typedef struct
{
	ui_interface_round_t Chassis_Follow;
  ui_interface_round_t Chassis_Gyro;
	ui_interface_round_t If_Pluck;
	ui_interface_round_t If_HG;
	ui_interface_round_t If_Fly;
	ui_interface_round_t If_Shift;
	ui_interface_line_t Gimbal_Forward_Line;
	
	ui_interface_line_t fire_line1;
	ui_interface_line_t fire_line2;
	
//	ui_interface_round_t Gimbal_Vision;
	
	FloInt_Data_t Shoot_Speed;
	FloInt_Data_t Allow_Shoot_Count;
	FloInt_Data_t Pitch_Data;
	FloInt_Data_t Yaw_Data;
	
	FloInt_Data_t SC_Vol_Date;
	Graph_Data_t SC_Vol_Graph;
	
	Graph_Data_t Gimbal_Vision;
	
	FloInt_Data_t Set_1;
	FloInt_Data_t Set_2;
	FloInt_Data_t Set_3;
	FloInt_Data_t Now_1;
	FloInt_Data_t Now_2;
	FloInt_Data_t Now_3;
	ui_interface_round_t FIRE_OK;
	
	ui_string_frame_t Gimbal_Mode;
	ui_string_frame_t Gimbal_Forward_line;
	ui_string_frame_t If_Hit;
	ui_string_frame_t Pluck_State;
}UI_CHANGE_T;


extern game_robot_HP_t read_last_blood;
extern UI_STAY_T UI_STAY;
extern UI_CHANGE_T UI_CHANGE;
extern float Last_SC_Vol;
extern float CAP_Vol_Angle;

void UI_Task(void const * argument);
void Frame_UI_Send(void);
void Gimbal_Mode_string(ui_string_frame_t *Gimbal_Mode);
void Gimbal_Direction_string(ui_string_frame_t *Gimbal_Mode);

void Shoot_If_Hit(ui_string_frame_t *If_Hit);
void Pluck_IF_Normal(ui_string_frame_t *IF_Normal);
void Blood_Init(void);
void Read_Blood(void);
void Fire_Ok(ui_interface_line_t *fire_line1, ui_interface_line_t *fire_line2);
//void Fire_Ok(ui_interface_round_t *fireok);
void UI_Stay_Date_Init(void);
void UI_Stay_Date_Send(void);
void UI_Change_Data_Init(void);
void UI_Change_Data_Send(void);
void UI_Gun_Sight(void);
void GUN_Sight_MainAxis(ui_interface_line_t *GUN_Sight_MainAxis);
void GUN_Sight_LateralAxis_1(ui_interface_line_t *GUN_Sight_LateralAxis_1);
void GUN_Sight_LateralAxis_2(ui_interface_line_t *GUN_Sight_LateralAxis_2);
void GUN_Sight_LateralAxis_3(ui_interface_line_t *GUN_Sight_LateralAxis_3);
void GUN_Sight_Centerline(ui_interface_line_t *GUN_Sight_Centerline);
void GUN_Mirror_Line(ui_interface_line_t *GUN_Mirror_Line);
void GUN_Down_Circle(ui_interface_round_t *GUN_Down_Circle);

void Margin_Line(void);
void Margin_L_Line_1(ui_interface_line_t *Margin_L_Line_1);
void Margin_L_Line_2(ui_interface_line_t *Margin_L_Line_2);
void Margin_R_Line_1(ui_interface_line_t *Margin_R_Line_1);
void Margin_R_Line_2(ui_interface_line_t *Margin_R_Line_2);

void Hit_Line(void);
void Hit_Line_1(ui_interface_line_t *Hit_Line_1);
void Hit_Line_2(ui_interface_line_t *Hit_Line_2);
void Hit_Line_3(ui_interface_line_t *Hit_Line_3);

void Gimbal_Dire_Circle(ui_interface_round_t *Gimbal_Dire_Circle);

void UI_Chassis_Mode(void);
void UI_Chassis_Follow(ui_interface_round_t *Chassis_Follow);
void UI_Chassis_Gyro(ui_interface_round_t *Chassis_Gyro);
void UI_If_Pluck(ui_interface_round_t *If_Pluck);
void UI_If_HG(ui_interface_round_t *If_HG);
void UI_If_Fly(ui_interface_round_t *If_Fly);
void UI_If_Shift(ui_interface_round_t *If_Shift);
//void UI_Gimbal_Vision(ui_interface_round_t *Gimbal_Vision);

void Gimbal_Forward_Line(ui_interface_line_t *Gimbal_Forward_Line);
void Vision_Mode_Graph(void);

void Pitch_Yaw_Data(void);
void SC_Vol_Date(void);
void SC_Vol_Graph(void);
void UI_Fric_Speed_Data(void);
void UI_Shoot(void);
#endif

