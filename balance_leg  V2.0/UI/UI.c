#include "bsp_transmit.h"
#include "cmsis_os.h"
#include "UI_typedef.h"
#include "UI.h"
#include "bsp_transmit.h"
#include "referee.h"
#include "can_re.h"
#include "math.h"
#include <stdlib.h>
#include "pluck.h" 

int UI_STAY_CNT = 0;
float UI_CHANGE_CNT = 18;
int UI_JUDGE = 0;

UI_STAY_T UI_STAY;
UI_CHANGE_T UI_CHANGE;
void UI_Task(void const * argument)
{
  UI_JUDGE = 1;
  for(;;)
  {
		UI_CHANGE_CNT ++;
		UI_Set_ID();
		if(USART_Rx_data.re_ui == 1)
	  {
			UI_STAY_CNT++;
			UI_JUDGE = 0;	
			UI_Stay_Date_Init();
			UI_Stay_Date_Send();
			
	  }
		else 
		{
			UI_JUDGE = 1;
		}
		
		UI_Change_Data_Init();
		UI_Change_Data_Send();
		Frame_UI_Send();
    vTaskDelay(1);
  }
 
}



/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void UI_Stay_Date_Init(void)
{
	
	UI_Gun_Sight();
	Margin_Line();
	Hit_Line();
//	Gimbal_Dire_Circle(&UI_STAY.Gimbal_Dire_Circle);
}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void UI_Stay_Date_Send(void)
{
	
	if(UI_STAY_CNT >=0 && UI_STAY_CNT <= 7)
	{
		ui_proc_image_frame(7,UI_STAY.GUN_Sight_MainAxis,
						  UI_STAY.GUN_Sight_LateralAxis_1,
						  UI_STAY.GUN_Sight_LateralAxis_2,
						  UI_STAY.GUN_Sight_LateralAxis_3,
						  UI_STAY.GUN_Sight_Centerline,
						  UI_STAY.GUN_Mirror_Line,
						  UI_STAY.GUN_Down_Circle);
	}
	if(UI_STAY_CNT >=7 && UI_STAY_CNT < 9)
	{
		ui_proc_image_frame(1,UI_STAY.Gimbal_Dire_Circle);
	}
	
//	if(UI_STAY_CNT >= 10 && UI_STAY_CNT <= 17)
//	{
//		ui_proc_image_frame(7,UI_STAY.Margin_L_Line_1,
//		                      UI_STAY.Margin_L_Line_2,
//		                      UI_STAY.Margin_R_Line_1,
//		                      UI_STAY.Margin_R_Line_2,
//		                      UI_STAY.Hit_Line_1,
//		                      UI_STAY.Hit_Line_2,
//		                      UI_STAY.Hit_Line_3);
////		vTaskDelay(1);
//		UI_STAY_CNT = 0;
//	}
	if(UI_STAY_CNT >= 10 && UI_STAY_CNT <= 12)
	{
		ui_proc_image_frame(2,UI_STAY.Margin_L_Line_1,
		                      UI_STAY.Margin_L_Line_2
		                      );
//
	}
	if(UI_STAY_CNT >= 13 && UI_STAY_CNT <= 17)
	{
		ui_proc_image_frame(2,
		                      UI_STAY.Margin_R_Line_1,
		                      UI_STAY.Margin_R_Line_2
		                      );
//	
	}
	if(UI_STAY_CNT >= 18 && UI_STAY_CNT <= 21)
	{
		ui_proc_image_frame(2,
		                      UI_STAY.Hit_Line_1,
		                      UI_STAY.Hit_Line_2
		                      );
//	
	}
	if(UI_STAY_CNT >= 22 && UI_STAY_CNT <= 26)
	{
		ui_proc_image_frame(1,
		                      UI_STAY.Hit_Line_3);
		UI_STAY_CNT = 0;
	}
	vTaskDelay(1);
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_Change_Data_Init(void)
{
	

		UI_Chassis_Follow(&UI_CHANGE.Chassis_Follow);
		UI_Chassis_Gyro(&UI_CHANGE.Chassis_Gyro);
		UI_If_Pluck(&UI_CHANGE.If_Pluck);
		UI_If_HG(&UI_CHANGE.If_HG);

		Gimbal_Forward_Line(&UI_CHANGE.Gimbal_Forward_Line);
		Pitch_Yaw_Data();
		SC_Vol_Date();
		SC_Vol_Graph();
		UI_Fric_Speed_Data();
		UI_Shoot();
	

}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void UI_Change_Data_Send(void)
{
	
		ui_proc_image_frame(1,UI_CHANGE.Chassis_Follow);
		vTaskDelay(1);
		ui_proc_image_frame(1,UI_CHANGE.Chassis_Gyro);
		vTaskDelay(1);
		ui_proc_image_frame(1,UI_CHANGE.Chassis_Follow);
		vTaskDelay(1);
		ui_proc_image_frame(1,UI_CHANGE.Chassis_Gyro);
		vTaskDelay(1);

		ui_proc_image_frame(7,UI_CHANGE.Now_1,
		                      UI_CHANGE.Now_2,
		                      UI_CHANGE.Now_3,
		                      UI_CHANGE.Set_1,
		                      UI_CHANGE.Set_2,
		                      UI_CHANGE.Set_3,
		                      UI_CHANGE.FIRE_OK);
		vTaskDelay(5);

		ui_proc_image_frame(2,UI_CHANGE.Yaw_Data,UI_CHANGE.Pitch_Data);

	  vTaskDelay(1);


	  ui_proc_image_frame(2,UI_CHANGE.Allow_Shoot_Count,UI_CHANGE.Shoot_Speed);
	  vTaskDelay(1);
	

		ui_proc_image_frame(1,UI_CHANGE.If_Pluck);
		vTaskDelay(1);
		ui_proc_image_frame(1,UI_CHANGE.If_Pluck);
		vTaskDelay(1);
		ui_proc_image_frame(1,UI_CHANGE.If_HG);
		vTaskDelay(1);
		ui_proc_image_frame(1,UI_CHANGE.If_HG);
		vTaskDelay(1);

		
		ui_proc_image_frame(2,UI_CHANGE.SC_Vol_Date,UI_CHANGE.SC_Vol_Graph);
	  vTaskDelay(1);
		


  
	
	
	
//	Pluck_IF_Normal(&UI_CHANGE.Pluck_State);
//  vTaskDelay(2);
//	
//	Shoot_If_Hit(&UI_CHANGE.If_Hit);
//	vTaskDelay(1);

//	Fire_Ok(&UI_CHANGE.fire_line1,&UI_CHANGE.fire_line2);
//	vTaskDelay(1);
	
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void Frame_UI_Send(void)
{
	
	
	Pluck_IF_Normal(&UI_CHANGE.Pluck_State);
  vTaskDelay(1);
	
//	Shoot_If_Hit(&UI_CHANGE.If_Hit);
//	vTaskDelay(1);
	
	Gimbal_Mode_string(&UI_CHANGE.Gimbal_Mode);
	vTaskDelay(1);
   
	Gimbal_Direction_string(&UI_CHANGE.Gimbal_Forward_line);
	vTaskDelay(1);
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void Pluck_IF_Normal(ui_string_frame_t *IF_Normal)
{
	if(IF_Normal == NULL)
	{
		return;
	}
	
	IF_Normal->option.figure_name[0] = 'p';
	IF_Normal->option.figure_name[1] = 'l';
	IF_Normal->option.figure_name[2] = '2';
	
	if(UI_JUDGE == 0)
	{
		IF_Normal->option.operate_tpyel = UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		IF_Normal->option.operate_tpyel = UI_Graph_Change;
	}
    IF_Normal->option.figure_tpye = 7;
    IF_Normal->option.layer = 1;
    IF_Normal->option.font_size = 40;
    IF_Normal->option.start_x = 1535;
    IF_Normal->option.start_y = 386;
	  if(pluck_normal == 0)
		{
			IF_Normal->option.color = UI_Color_Purplish_red;
		}
		else IF_Normal->option.color = UI_Color_Cyan;
	  
	  IF_Normal->option.width = 2;
	  IF_Normal->option.str_length = 6;
	
		strcpy(IF_Normal->option.string, "BLOCK");
		ui_proc_string_frame(IF_Normal);
}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void Gimbal_Mode_string(ui_string_frame_t *Gimbal_Mode)
{
	if(Gimbal_Mode == NULL)
	{
		return;
	}
	
	Gimbal_Mode->option.figure_name[0] = 'a';
	Gimbal_Mode->option.figure_name[1] = 'u';
	Gimbal_Mode->option.figure_name[2] = '2';
	
	if(UI_JUDGE == 0)
	{
		Gimbal_Mode->option.operate_tpyel = UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		Gimbal_Mode->option.operate_tpyel = UI_Graph_Change;
	}
    Gimbal_Mode->option.figure_tpye = 7;
    Gimbal_Mode->option.layer = 1;
    Gimbal_Mode->option.font_size = 20;
    Gimbal_Mode->option.start_x = 605;
    Gimbal_Mode->option.start_y = 830;
	  Gimbal_Mode->option.color = UI_Color_Purplish_red;
	  Gimbal_Mode->option.width = 2;
	  Gimbal_Mode->option.str_length = 6;
	
	  if(USART_Rx_data.Vision_Mode == 1)
		{
			strcpy(Gimbal_Mode->option.string, "VISION");
		}
		else strcpy(Gimbal_Mode->option.string, "NORMAL");
		
		ui_proc_string_frame(Gimbal_Mode);
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void Gimbal_Direction_string(ui_string_frame_t *Gimbal_Direction)
{
	if(Gimbal_Direction == NULL)
	{
		return;
	}
	
	Gimbal_Direction->option.figure_name[0] = '1';
	Gimbal_Direction->option.figure_name[1] = '2';
	Gimbal_Direction->option.figure_name[2] = '9';
	
	if(UI_JUDGE == 0)
	{
		Gimbal_Direction->option.operate_tpyel = UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		Gimbal_Direction->option.operate_tpyel = UI_Graph_Change;
	}
    Gimbal_Direction->option.figure_tpye = 7;
    Gimbal_Direction->option.layer = 1;
    Gimbal_Direction->option.font_size = 20;
    Gimbal_Direction->option.start_x = 550;
    Gimbal_Direction->option.start_y = 280;
	  Gimbal_Direction->option.color = UI_Color_Purplish_red;
	  Gimbal_Direction->option.width = 2;
	  Gimbal_Direction->option.str_length = 6;
	
	  if(USART_Rx_data.gimbal_direction == 1)
		{
			strcpy(Gimbal_Direction->option.string, "FORWAD");
		}
		else strcpy(Gimbal_Direction->option.string, "BEHIND");
		
		ui_proc_string_frame(Gimbal_Direction);
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void UI_Gun_Sight(void)
{
  GUN_Sight_MainAxis(&UI_STAY.GUN_Sight_MainAxis);
	GUN_Sight_LateralAxis_1(&UI_STAY.GUN_Sight_LateralAxis_1);
	GUN_Sight_LateralAxis_2(&UI_STAY.GUN_Sight_LateralAxis_2);
	GUN_Sight_LateralAxis_3(&UI_STAY.GUN_Sight_LateralAxis_3);
	
	GUN_Sight_Centerline(&UI_STAY.GUN_Sight_Centerline);
	GUN_Mirror_Line(&UI_STAY.GUN_Mirror_Line);
	GUN_Down_Circle(&UI_STAY.GUN_Down_Circle);
	
}

/**
 
 * @brief          瞄准镜中轴
 * @param[in]      
 * @retval  
 */
void GUN_Sight_MainAxis(ui_interface_line_t *GUN_Sight_MainAxis)
{
	GUN_Sight_MainAxis->figure_name[0] = 0;
	GUN_Sight_MainAxis->figure_name[1] = 1;
	GUN_Sight_MainAxis->figure_name[2] = 1;
	GUN_Sight_MainAxis->operate_tpyel = UI_Graph_ADD;
	GUN_Sight_MainAxis->layer = 0;
	GUN_Sight_MainAxis->color = UI_Color_Green;
	GUN_Sight_MainAxis->width = 1;
	GUN_Sight_MainAxis->start_x = 930;
	GUN_Sight_MainAxis->start_y = 448;
	GUN_Sight_MainAxis->end_x = 990;
	GUN_Sight_MainAxis->end_y = 448;
	GUN_Sight_MainAxis->figure_tpye = UI_Graph_Line;
}


/**
 
 * @brief          横轴线 1
 * @param[in]      
 * @retval  
 */
void GUN_Sight_LateralAxis_1(ui_interface_line_t *GUN_Sight_LateralAxis_1)
{
	GUN_Sight_LateralAxis_1->figure_name[0] = 0;
	GUN_Sight_LateralAxis_1->figure_name[1] = 1;
	GUN_Sight_LateralAxis_1->figure_name[2] = 2;
	GUN_Sight_LateralAxis_1->operate_tpyel = UI_Graph_ADD;
	GUN_Sight_LateralAxis_1->layer = 0;
	GUN_Sight_LateralAxis_1->color = UI_Color_Green;
	GUN_Sight_LateralAxis_1->width = 1;
	GUN_Sight_LateralAxis_1->start_x = 990;
	GUN_Sight_LateralAxis_1->start_y = 448;
	GUN_Sight_LateralAxis_1->end_x = 990;
	GUN_Sight_LateralAxis_1->end_y = 488;
	GUN_Sight_LateralAxis_1->figure_tpye = UI_Graph_Line;
}

/**
 
 * @brief          横轴线 2
 * @param[in]      
 * @retval  
 */
void GUN_Sight_LateralAxis_2(ui_interface_line_t *GUN_Sight_LateralAxis_2)
{
	GUN_Sight_LateralAxis_2->figure_name[0] = 0;
	GUN_Sight_LateralAxis_2->figure_name[1] = 1;
	GUN_Sight_LateralAxis_2->figure_name[2] = 3;
	GUN_Sight_LateralAxis_2->operate_tpyel = UI_Graph_ADD;
	GUN_Sight_LateralAxis_2->layer = 0;
	GUN_Sight_LateralAxis_2->color = UI_Color_Green;
	GUN_Sight_LateralAxis_2->width = 1;
	GUN_Sight_LateralAxis_2->start_x = 930;
	GUN_Sight_LateralAxis_2->start_y = 488;
	GUN_Sight_LateralAxis_2->end_x = 990;
	GUN_Sight_LateralAxis_2->end_y = 488;
	GUN_Sight_LateralAxis_2->figure_tpye = UI_Graph_Line;
}
  
 /**
 
 * @brief          横轴线 3
 * @param[in]      
 * @retval  
 */
void GUN_Sight_LateralAxis_3(ui_interface_line_t *GUN_Sight_LateralAxis_3)
{
	GUN_Sight_LateralAxis_3->figure_name[0] = 0;
	GUN_Sight_LateralAxis_3->figure_name[1] = 1;
	GUN_Sight_LateralAxis_3->figure_name[2] = 4;
	GUN_Sight_LateralAxis_3->operate_tpyel = UI_Graph_ADD;
	GUN_Sight_LateralAxis_3->layer = 0;
	GUN_Sight_LateralAxis_3->color = UI_Color_Green;
	GUN_Sight_LateralAxis_3->width = 1;
	GUN_Sight_LateralAxis_3->start_x = 930;
	GUN_Sight_LateralAxis_3->start_y = 488;
	GUN_Sight_LateralAxis_3->end_x = 930;
	GUN_Sight_LateralAxis_3->end_y = 448;
	GUN_Sight_LateralAxis_3->figure_tpye = UI_Graph_Line;
}
 
 /**
 
 * @brief          中心弹道线
 * @param[in]      
 * @retval  
 */
void GUN_Sight_Centerline(ui_interface_line_t *GUN_Sight_Centerline)
{
	GUN_Sight_Centerline->figure_name[0] = 0;
	GUN_Sight_Centerline->figure_name[1] = 1;
	GUN_Sight_Centerline->figure_name[2] = 5;
	GUN_Sight_Centerline->operate_tpyel = UI_Graph_ADD;
	GUN_Sight_Centerline->layer = 0;
	GUN_Sight_Centerline->color =  UI_Color_Yellow;
	GUN_Sight_Centerline->width = 2;
	GUN_Sight_Centerline->start_x = 960;
	GUN_Sight_Centerline->start_y = 200;
	GUN_Sight_Centerline->end_x = 960;
	GUN_Sight_Centerline->end_y = 800;
	GUN_Sight_Centerline->figure_tpye = UI_Graph_Line;
} 
 
 /**
 
 * @brief          倍镜中轴线
 * @param[in]      
 * @retval  
 */
void GUN_Mirror_Line(ui_interface_line_t *GUN_Mirror_Line)
{
	GUN_Mirror_Line->figure_name[0] = 0;
	GUN_Mirror_Line->figure_name[1] = 1;
	GUN_Mirror_Line->figure_name[2] = 7;
	GUN_Mirror_Line->operate_tpyel = UI_Graph_ADD;
	GUN_Mirror_Line->layer = 2;
	GUN_Mirror_Line->color = UI_Color_Green;
	GUN_Mirror_Line->width = 2;
	GUN_Mirror_Line->start_x = 900;
	GUN_Mirror_Line->start_y = 570;
	GUN_Mirror_Line->end_x = 900;
	GUN_Mirror_Line->end_y = 700;
	GUN_Mirror_Line->figure_tpye = UI_Graph_Line;
} 
 
 /**
 
 * @brief          落点圆
 * @param[in]      
 * @retval  
 */
void GUN_Down_Circle(ui_interface_round_t *GUN_Down_Circle)
{
	GUN_Down_Circle->figure_name[0] = 0;
	GUN_Down_Circle->figure_name[1] = 1;
	GUN_Down_Circle->figure_name[2] = 6;
	GUN_Down_Circle->operate_tpyel = UI_Graph_ADD;
	GUN_Down_Circle->layer = 0;
	GUN_Down_Circle->color = UI_Color_Green;
	GUN_Down_Circle->width = 1;
	GUN_Down_Circle->start_x = 950;
	GUN_Down_Circle->start_y = 470;
	GUN_Down_Circle->radius = 8;
	GUN_Down_Circle->figure_tpye = UI_Graph_Circle;
}
 
 /**
 
 * @brief          车体线
 * @param[in]      
 * @retval  
 */
void Margin_Line(void)
{
	Margin_L_Line_1(&UI_STAY.Margin_L_Line_1);
	Margin_L_Line_2(&UI_STAY.Margin_L_Line_2);
	Margin_R_Line_1(&UI_STAY.Margin_R_Line_1);
	Margin_R_Line_2(&UI_STAY.Margin_R_Line_2);
	Gimbal_Dire_Circle(&UI_STAY.Gimbal_Dire_Circle);
} 
  
 /**
 
 * @brief          车体左斜线
 * @param[in]      
 * @retval  
 */
void Margin_L_Line_1(ui_interface_line_t *Margin_L_Line_1)
{
	Margin_L_Line_1->figure_name[0] = 0;
	Margin_L_Line_1->figure_name[1] = 2;
	Margin_L_Line_1->figure_name[2] = 1;
	Margin_L_Line_1->operate_tpyel = UI_Graph_ADD;
	Margin_L_Line_1->layer = 0;
	Margin_L_Line_1->color = UI_Color_Black;
	Margin_L_Line_1->width = 4;
	Margin_L_Line_1->start_x = 670;
	Margin_L_Line_1->start_y = 0;
	Margin_L_Line_1->end_x = 700;
	Margin_L_Line_1->end_y = 275;
	Margin_L_Line_1->figure_tpye = UI_Graph_Line;
}
/**
 
 * @brief          车体左横线
 * @param[in]      
 * @retval  
 */
void Margin_L_Line_2(ui_interface_line_t *Margin_L_Line_2)
{
	Margin_L_Line_2->figure_name[0] = 0;
	Margin_L_Line_2->figure_name[1] = 2;
	Margin_L_Line_2->figure_name[2] = 2;
	Margin_L_Line_2->operate_tpyel = UI_Graph_ADD;
	Margin_L_Line_2->layer = 0;
	Margin_L_Line_2->color = UI_Color_Black;
	Margin_L_Line_2->width = 4;
	Margin_L_Line_2->start_x = 700;
	Margin_L_Line_2->start_y = 275;
	Margin_L_Line_2->end_x = 1000;
	Margin_L_Line_2->end_y = 275;
	Margin_L_Line_2->figure_tpye = UI_Graph_Line;
}

/**
 
 * @brief          车体右斜线
 * @param[in]      
 * @retval  
 */
void Margin_R_Line_1(ui_interface_line_t *Margin_R_Line_1)
{
	Margin_R_Line_1->figure_name[0] = 0;
	Margin_R_Line_1->figure_name[1] = 2;
	Margin_R_Line_1->figure_name[2] = 3;
	Margin_R_Line_1->operate_tpyel = UI_Graph_ADD;
	Margin_R_Line_1->layer = 1;
	Margin_R_Line_1->color = UI_Color_Black;
	Margin_R_Line_1->width = 4;
	Margin_R_Line_1->start_x = 1250;
	Margin_R_Line_1->start_y = 0;
	Margin_R_Line_1->end_x = 1220;
	Margin_R_Line_1->end_y = 275;
	Margin_R_Line_1->figure_tpye = UI_Graph_Line;
}

/**
 
 * @brief          车体右横线
 * @param[in]      
 * @retval  
 */
void Margin_R_Line_2(ui_interface_line_t *Margin_R_Line_2)
{
	Margin_R_Line_2->figure_name[0] = 0;
	Margin_R_Line_2->figure_name[1] = 2;
	Margin_R_Line_2->figure_name[2] = 4;
	Margin_R_Line_2->operate_tpyel = UI_Graph_ADD;
	Margin_R_Line_2->layer = 1;
	Margin_R_Line_2->color = UI_Color_Black;
	Margin_R_Line_2->width = 4;
	Margin_R_Line_2->start_x = 1220;
	Margin_R_Line_2->start_y = 275;
	Margin_R_Line_2->end_x = 920;
	Margin_R_Line_2->end_y = 275;
	Margin_R_Line_2->figure_tpye = UI_Graph_Line;
}
/**
 
 * @brief          命中距离线
 * @param[in]      
 * @retval  
 */
void Hit_Line(void)
{
	Hit_Line_1(&UI_STAY.Hit_Line_1);
	Hit_Line_2(&UI_STAY.Hit_Line_2);
	Hit_Line_3(&UI_STAY.Hit_Line_3);
}
/**
 
 * @brief          命中距离线1
 * @param[in]      
 * @retval  
 */
void Hit_Line_1(ui_interface_line_t *Hit_Line_1)
{
	Hit_Line_1->figure_name[0] = 0;
	Hit_Line_1->figure_name[1] = 3;
	Hit_Line_1->figure_name[2] = 1;
	Hit_Line_1->operate_tpyel = UI_Graph_ADD;
	Hit_Line_1->layer = 0;
	Hit_Line_1->color = UI_Color_Black;
	Hit_Line_1->width = 3;
	Hit_Line_1->start_x = 960;
	Hit_Line_1->start_y = 315;
	Hit_Line_1->end_x = 1000;
	Hit_Line_1->end_y = 315;
	Hit_Line_1->figure_tpye = UI_Graph_Line;
}

/**
 
 * @brief          命中距离线2
 * @param[in]      
 * @retval  
 */
void Hit_Line_2(ui_interface_line_t *Hit_Line_2)
{
	Hit_Line_2->figure_name[0] = 0;
	Hit_Line_2->figure_name[1] = 3;
	Hit_Line_2->figure_name[2] = 2;
	Hit_Line_2->operate_tpyel = UI_Graph_ADD;
	Hit_Line_2->layer = 0;
	Hit_Line_2->color = UI_Color_Purplish_red;
	Hit_Line_2->width = 3;
	Hit_Line_2->start_x = 960;
	Hit_Line_2->start_y = 405;
	Hit_Line_2->end_x = 1000;
	Hit_Line_2->end_y = 405;
	Hit_Line_2->figure_tpye = UI_Graph_Line;
}

/**
 
 * @brief          命中距离线3
 * @param[in]      
 * @retval  
 */
void Hit_Line_3(ui_interface_line_t *Hit_Line_3)
{
	Hit_Line_3->figure_name[0] = 0;
	Hit_Line_3->figure_name[1] = 3;
	Hit_Line_3->figure_name[2] = 3;
	Hit_Line_3->operate_tpyel = UI_Graph_ADD;
	Hit_Line_3->layer = 0;
	Hit_Line_3->color = UI_Color_Purplish_red;
	Hit_Line_3->width = 3;
	Hit_Line_3->start_x = 960;
	Hit_Line_3->start_y = 220;
	Hit_Line_3->end_x = 1000;
	Hit_Line_3->end_y = 220;
	Hit_Line_3->figure_tpye = UI_Graph_Line;
}

/**
 
 * @brief          云台方向圆
 * @param[in]      
 * @retval  
 */
void Gimbal_Dire_Circle(ui_interface_round_t *Gimbal_Dire_Circle)
{
	Gimbal_Dire_Circle->figure_name[0] = 6;
	Gimbal_Dire_Circle->figure_name[1] = 1;
	Gimbal_Dire_Circle->figure_name[2] = 0;
	Gimbal_Dire_Circle->operate_tpyel = UI_Graph_ADD;
	Gimbal_Dire_Circle->layer = 7;
	Gimbal_Dire_Circle->color = UI_Color_Black;
	Gimbal_Dire_Circle->width = 4;
	Gimbal_Dire_Circle->start_x = 600;
	Gimbal_Dire_Circle->start_y = 210;
	Gimbal_Dire_Circle->radius = 20;
	Gimbal_Dire_Circle->figure_tpye = UI_Graph_Circle;
}

/**
 
 * @brief          底盘跟随圆
 * @param[in]      
 * @retval  
 */
void UI_Chassis_Follow(ui_interface_round_t *Chassis_Follow)
{
	Chassis_Follow->figure_name[0] = 1;
	Chassis_Follow->figure_name[1] = 1;
	Chassis_Follow->figure_name[2] = 1;
	if(UI_JUDGE == 0)
	{
		Chassis_Follow->operate_tpyel = UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		Chassis_Follow->operate_tpyel = UI_Graph_Change;
	}
	Chassis_Follow->layer = 6;
	if(USART_Rx_data.chassis_mode == 1)
	{
		Chassis_Follow->color = UI_Color_Green;
	}
	else
	{
		Chassis_Follow->color = UI_Color_Orange;
	}
	Chassis_Follow->width = 7;
	Chassis_Follow->start_x = 1800;
	Chassis_Follow->start_y = 800;
	Chassis_Follow->radius = 16;
	Chassis_Follow->figure_tpye = UI_Graph_Circle;
}

/**
 
 * @brief          底盘陀螺圆
 * @param[in]      
 * @retval  
 */
void UI_Chassis_Gyro(ui_interface_round_t *Chassis_Gyro)
{
	Chassis_Gyro->figure_name[0] = 1;
	Chassis_Gyro->figure_name[1] = 1;
	Chassis_Gyro->figure_name[2] = 2;
	if(UI_JUDGE == 0)
	{
		Chassis_Gyro->operate_tpyel = UI_Graph_ADD;
	}
	else
	{
		Chassis_Gyro->operate_tpyel = UI_Graph_Change;
	}
	Chassis_Gyro->layer = 6;
	if(USART_Rx_data.chassis_mode == 2)
	{
		Chassis_Gyro->color = UI_Color_Green;
	}
	else
	{
		Chassis_Gyro->color = UI_Color_Orange;
	}
	Chassis_Gyro->width = 7;
	Chassis_Gyro->start_x = 200;
	Chassis_Gyro->start_y = 800;
	Chassis_Gyro->radius = 16;
	Chassis_Gyro->figure_tpye = UI_Graph_Circle;
}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_If_Pluck(ui_interface_round_t *If_Pluck)
{
	If_Pluck->figure_name[0] = 1; 
	If_Pluck->figure_name[1] = 2;
	If_Pluck->figure_name[2] = 2;
	if(UI_JUDGE == 0)
	{
		If_Pluck->operate_tpyel = UI_Graph_ADD;
	}
	else
	{
		If_Pluck->operate_tpyel = UI_Graph_Change;
	}
	If_Pluck->layer = 1;
	if(USART_Rx_data.if_pluck==1)
	{
		If_Pluck->color = UI_Color_Green;
	}
	else
	{
		If_Pluck->color = UI_Color_Orange;
	}
	If_Pluck->width = 7;
	If_Pluck->start_x = 1800;
	If_Pluck->start_y = 700;
	If_Pluck->radius = 16;
	If_Pluck->figure_tpye = UI_Graph_Circle;
}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_If_HG(ui_interface_round_t *If_HG)
{
	If_HG->figure_name[0] = 1; 
	If_HG->figure_name[1] = 2;
	If_HG->figure_name[2] = 1;
	if(UI_JUDGE == 0)
	{
		If_HG->operate_tpyel = UI_Graph_ADD;
	}
	else
	{
		If_HG->operate_tpyel = UI_Graph_Change;
	}
	If_HG->layer = 6;
	if(USART_Rx_data.if_HG==1)
	{
		If_HG->color = UI_Color_Green;
	}
	else
	{
		If_HG->color = UI_Color_Orange;
	}
	If_HG->width = 7;
	If_HG->start_x = 200;
	If_HG->start_y = 700;
	If_HG->radius = 16;
	If_HG->figure_tpye = UI_Graph_Circle;
}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_If_Fly(ui_interface_round_t *If_Fly)
{
	If_Fly->figure_name[0] = 1; 
	If_Fly->figure_name[1] = 3;
	If_Fly->figure_name[2] = 1;
	if(UI_JUDGE == 0)
	{
		If_Fly->operate_tpyel = UI_Graph_ADD;
	}
	else
	{
		If_Fly->operate_tpyel = UI_Graph_Change;
	}
	If_Fly->layer = 7;
	if(USART_Rx_data.if_fly == 1)
	{
		If_Fly->color = UI_Color_Green;
	}
	else
	{
		If_Fly->color = UI_Color_Orange;
	}
	If_Fly->width = 7;
	If_Fly->start_x = 1200;
	If_Fly->start_y = 800;
	If_Fly->radius = 16;
	If_Fly->figure_tpye = UI_Graph_Circle;
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_If_Shift(ui_interface_round_t *If_Shift)
{
	If_Shift->figure_name[0] = 1; 
	If_Shift->figure_name[1] = 3;
	If_Shift->figure_name[2] = 2;
	if(UI_JUDGE == 0)
	{
		If_Shift->operate_tpyel = UI_Graph_ADD;
	}
	else
	{
		If_Shift->operate_tpyel = UI_Graph_Change;
	}
	If_Shift->layer = 7;
	if(USART_Rx_data.if_accelerate==1)
	{
		If_Shift->color = UI_Color_Green;
	}
	else
	{
		If_Shift->color = UI_Color_Orange;
	}
	If_Shift->width = 7;
	If_Shift->start_x = 700;
	If_Shift->start_y = 800;
	If_Shift->radius = 16;
	If_Shift->figure_tpye = UI_Graph_Circle;
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
//void UI_Gimbal_Vision(ui_interface_round_t *Gimbal_Vision)
//{
//	Gimbal_Vision->figure_name[0] = 1; 
//	Gimbal_Vision->figure_name[1] = 3;
//	Gimbal_Vision->figure_name[2] = 2;
//	if(UI_JUDGE == 0)
//	{
//		Gimbal_Vision->operate_tpyel = UI_Graph_ADD;
//	}
//	else
//	{
//		Gimbal_Vision->operate_tpyel = UI_Graph_Change;
//	}
//	Gimbal_Vision->layer = 7;
//	if(USART_Rx_data.Vision_Mode==1)
//	{
//		Gimbal_Vision->color = UI_Color_Purplish_red;
//	}
//	else
//	{
//		Gimbal_Vision->color = UI_Color_Orange;
//	}
//	Gimbal_Vision->width = 7;
//	Gimbal_Vision->start_x = 1190;
//	Gimbal_Vision->start_y = 540;
//	Gimbal_Vision->radius = 21;
//	Gimbal_Vision->figure_tpye = UI_Graph_Circle;
//}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void Gimbal_Forward_Line(ui_interface_line_t *Gimbal_Forward_Line)
 {
	  Gimbal_Forward_Line->figure_name[0] = 6;
		Gimbal_Forward_Line->figure_name[1] = 1;
		Gimbal_Forward_Line->figure_name[2] = 1;
		if(UI_JUDGE == 0)
		{
			Gimbal_Forward_Line->operate_tpyel = UI_Graph_ADD;
		}
		else
		{
			Gimbal_Forward_Line->operate_tpyel = UI_Graph_Change;
		}
		Gimbal_Forward_Line->layer = 6;
		Gimbal_Forward_Line->color = UI_Color_Purplish_red;
		Gimbal_Forward_Line->width = 4;
		Gimbal_Forward_Line->start_x = 600;
		Gimbal_Forward_Line->start_y = 210;
		if(USART_Rx_data.gimbal_direction == 1)
		{
			Gimbal_Forward_Line->end_x = 600;
			Gimbal_Forward_Line->end_y = 240;
		}
		else
		{
			Gimbal_Forward_Line->end_x = 600;
			Gimbal_Forward_Line->end_y = 180;
		}
		Gimbal_Forward_Line->figure_tpye = UI_Graph_Line;
 }
 /**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void Pitch_Yaw_Data(void)
{
	 if(UI_JUDGE == 0)
	 {
		 Float_Draw(&UI_CHANGE.Pitch_Data,"pib",UI_Graph_ADD,7,UI_Color_Purplish_red,20,2,3,400,700,USART_Rx_data.PITCH);
	 }
	 if(UI_JUDGE == 1)
	 {
		 Float_Draw(&UI_CHANGE.Pitch_Data,"pib",UI_Graph_Change,7,UI_Color_Purplish_red,20,2,3,400,700,USART_Rx_data.PITCH);
	 }
	
	 if(UI_JUDGE == 0)
	 {
		 Float_Draw(&UI_CHANGE.Yaw_Data,"yaw",UI_Graph_ADD,7,UI_Color_Purplish_red,20,2,3,400,600,USART_Rx_data.YAW);
	 }
	 if(UI_JUDGE == 1)
	 {
		 Float_Draw(&UI_CHANGE.Yaw_Data,"yaw",UI_Graph_Change,7,UI_Color_Purplish_red,20,2,3,400,600,USART_Rx_data.YAW);
	 }
}
 /**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
float Last_SC_Vol;
void SC_Vol_Date(void)
{
	if(UI_JUDGE == 0)
	{
		Float_Draw(&UI_CHANGE.SC_Vol_Date, "abc", UI_Graph_ADD, 6,  UI_Color_Cyan , 30, 2, 3, 1200, 900, SuperCAP.C_Vol);
	}
	if(UI_JUDGE == 1)
	{
		Float_Draw(&UI_CHANGE.SC_Vol_Date, "abc", UI_Graph_Change, 6,UI_Color_Cyan, 30, 2, 3, 1200, 900, SuperCAP.C_Vol);
	}
}
 /**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
float CAP_Vol_Angle;
void SC_Vol_Graph(void)
{
	if(UI_JUDGE == 0)
	{
		Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715", UI_Graph_ADD, 6,UI_Color_Green, 5, CAP_Vol_Angle, 135, 960, 540, 390, 390);
	}
	
	CAP_Vol_Angle = 135.0f - SuperCAP.C_Vol/23.0f*90.0f;
	if(CAP_Vol_Angle>=134)
	{
		CAP_Vol_Angle = 134;//等于135时ui会变成一个整圆，防止这种情况
	}
	if(UI_JUDGE == 1)
	{
		if(SuperCAP.C_Vol >= 16)
		{
		  Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715",UI_Graph_Change, 6, UI_Color_Green, 5, CAP_Vol_Angle, 135, 960, 540, 390, 390);
		}
		if(SuperCAP.C_Vol < 16)
		{
		  Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715",UI_Graph_Change, 6, UI_Color_Pink, 5, CAP_Vol_Angle, 135, 960, 540, 390, 390);
		}
	}
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
//float CAP_Vol_Angle;
void Vision_Mode_Graph(void)
{
	if(UI_JUDGE == 0)
	{
		if(USART_Rx_data.Vision_Mode == 1)
		{
		   Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715", UI_Graph_ADD, 6, UI_Color_Purplish_red, 5, 225, 315, 960, 540, 390, 390);
		}
		else Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715", UI_Graph_ADD, 6, UI_Color_Green, 5, 225, 315, 960, 540, 390, 390);
	}
	
//	CAP_Vol_Angle = 135.0f - SuperCAP.C_Vol/23.0f*90.0f;
//	if(CAP_Vol_Angle>=134)
//	{
//		CAP_Vol_Angle = 134;//等于135时ui会变成一个整圆，防止这种情况
//	}
	if(UI_JUDGE == 1)
	{
		if(USART_Rx_data.Vision_Mode == 1)
		{
		   Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715", UI_Graph_Change, 6, UI_Color_Purplish_red, 5, 225, 315, 960, 540, 390, 390);
		}
		else Arc_Draw(&UI_CHANGE.SC_Vol_Graph, "715", UI_Graph_Change, 6, UI_Color_Green, 5, 225, 315, 960, 540, 390, 390);
	}
}
 /**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_Fric_Speed_Data(void)
{
	if(UI_JUDGE == 0)
	{
		Float_Draw(&UI_CHANGE.Set_1,"eyi",UI_Graph_ADD,7, UI_Color_Cyan ,10,0,2,1600,800,USART_Rx_data.fric_1_set);
		Float_Draw(&UI_CHANGE.Set_2,"eer",UI_Graph_ADD,7, UI_Color_Cyan ,10,0,2,1500,700,USART_Rx_data.fric_2_set);
		Float_Draw(&UI_CHANGE.Set_3,"esa",UI_Graph_ADD,7, UI_Color_Cyan ,10,0,2,1700,700,USART_Rx_data.fric_3_set);
		Float_Draw(&UI_CHANGE.Now_1,"nyi",UI_Graph_ADD,7, UI_Color_Cyan ,10,0,2,1600,770,USART_Rx_data.fric_1_now);
		Float_Draw(&UI_CHANGE.Now_2,"ner",UI_Graph_ADD,7, UI_Color_Cyan ,10,0,2,1500,670,USART_Rx_data.fric_2_now);
		Float_Draw(&UI_CHANGE.Now_3,"nsa",UI_Graph_ADD,7, UI_Color_Cyan ,10,0,2,1700,670,USART_Rx_data.fric_3_now);
	}
	if(UI_JUDGE == 1)
	{
		Float_Draw(&UI_CHANGE.Set_1,"eyi",UI_Graph_Change,7, UI_Color_Cyan ,10,0,2,1600,800,USART_Rx_data.fric_1_set);
		Float_Draw(&UI_CHANGE.Set_2,"eer",UI_Graph_Change,7, UI_Color_Cyan ,10,0,2,1500,700,USART_Rx_data.fric_2_set);
		Float_Draw(&UI_CHANGE.Set_3,"esa",UI_Graph_Change,7, UI_Color_Cyan ,10,0,2,1700,700,USART_Rx_data.fric_3_set);
		Float_Draw(&UI_CHANGE.Now_1,"nyi",UI_Graph_Change,7, UI_Color_Cyan ,10,0,2,1600,770,USART_Rx_data.fric_1_now);
		Float_Draw(&UI_CHANGE.Now_2,"ner",UI_Graph_Change,7, UI_Color_Cyan ,10,0,2,1500,670,USART_Rx_data.fric_2_now);
		Float_Draw(&UI_CHANGE.Now_3,"nsa",UI_Graph_Change,7, UI_Color_Cyan ,10,0,2,1700,670,USART_Rx_data.fric_3_now);
	}
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */
void UI_Shoot(void)
{
	if(UI_JUDGE == 0)
	{
		Float_Draw(&UI_CHANGE.Shoot_Speed,"shs",UI_Graph_ADD,7,UI_Color_Purplish_red,15,3,3,1600,600,shoot_data.initial_speed);
		Float_Draw(&UI_CHANGE.Allow_Shoot_Count,"sha",UI_Graph_ADD,7,UI_Color_Purplish_red,15,2,3,1600,575,projectile_allowance.projectile_allowance_42mm);
	}
	if(UI_JUDGE == 1)
	{
		Float_Draw(&UI_CHANGE.Shoot_Speed,"shs",UI_Graph_Change,7,UI_Color_Purplish_red,15,3,3,1600,600,shoot_data.initial_speed);
		Float_Draw(&UI_CHANGE.Allow_Shoot_Count,"sha",UI_Graph_Change,7,UI_Color_Purplish_red,15,2,3,1600,575,projectile_allowance.projectile_allowance_42mm);
	}
}
 /**
 
 * @brief          
 * @param[in]      
 * @retval  
 */  
game_robot_HP_t read_last_blood;
void Blood_Init(void)
{
	read_last_blood.blue_1_robot_HP=game_robot_HP.blue_1_robot_HP;
	read_last_blood.blue_2_robot_HP=game_robot_HP.blue_2_robot_HP;
	read_last_blood.blue_3_robot_HP=game_robot_HP.blue_3_robot_HP;
	read_last_blood.blue_4_robot_HP=game_robot_HP.blue_4_robot_HP;
	read_last_blood.blue_5_robot_HP=game_robot_HP.blue_5_robot_HP;
	read_last_blood.blue_7_robot_HP=game_robot_HP.blue_7_robot_HP;
	read_last_blood.blue_base_HP=game_robot_HP.blue_base_HP;
	read_last_blood.blue_outpost_HP=game_robot_HP.blue_outpost_HP;
	
	read_last_blood.red_1_robot_HP=game_robot_HP.red_1_robot_HP;
	read_last_blood.red_2_robot_HP=game_robot_HP.red_2_robot_HP;
	read_last_blood.red_3_robot_HP=game_robot_HP.red_3_robot_HP;
	read_last_blood.red_4_robot_HP=game_robot_HP.red_4_robot_HP;
	read_last_blood.red_5_robot_HP=game_robot_HP.red_5_robot_HP;
	read_last_blood.red_7_robot_HP=game_robot_HP.red_7_robot_HP;
	read_last_blood.red_base_HP=game_robot_HP.red_base_HP;
	read_last_blood.red_outpost_HP=game_robot_HP.red_outpost_HP;
}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
int blood_judge_flag = 0;
int blood_add = 0;
void Read_Blood(void)
{
	if(robot_status.robot_id==1)
	{
		if(abs(read_last_blood.blue_1_robot_HP-game_robot_HP.blue_1_robot_HP) >= 90 ||
			 abs(read_last_blood.blue_2_robot_HP-game_robot_HP.blue_2_robot_HP) >= 90 ||
			 abs(read_last_blood.blue_3_robot_HP-game_robot_HP.blue_3_robot_HP) >= 90 ||
		   abs(read_last_blood.blue_4_robot_HP-game_robot_HP.blue_4_robot_HP) >= 90 ||
		   abs(read_last_blood.blue_5_robot_HP-game_robot_HP.blue_5_robot_HP) >= 90 ||
		   abs(read_last_blood.blue_7_robot_HP-game_robot_HP.blue_7_robot_HP) >= 90 ||
		   abs(read_last_blood.blue_base_HP-game_robot_HP.blue_base_HP )      >= 90 ||
		   abs(read_last_blood.blue_outpost_HP-game_robot_HP.blue_outpost_HP) >= 90  )
			{
				blood_judge_flag = 1;
			}
		else
		{
			blood_add++;
			if(blood_add > 20)
			{
			   blood_judge_flag = 0;
				 blood_add = 0;
			}
			
		}
	}

	if(robot_status.robot_id==101)
	{
		if(abs(read_last_blood.red_1_robot_HP-game_robot_HP.red_1_robot_HP) >= 90 ||
			 abs(read_last_blood.red_2_robot_HP-game_robot_HP.red_2_robot_HP) >= 90 ||
			 abs(read_last_blood.red_3_robot_HP-game_robot_HP.red_3_robot_HP) >= 90 ||
	     abs(read_last_blood.red_4_robot_HP-game_robot_HP.red_4_robot_HP) >= 90 ||
		   abs(read_last_blood.red_5_robot_HP-game_robot_HP.red_5_robot_HP) >= 90 || 
		   abs(read_last_blood.red_7_robot_HP-game_robot_HP.red_7_robot_HP) >= 90 ||
		   abs(read_last_blood.red_base_HP-game_robot_HP.red_base_HP)       >= 90 || 
		   abs(read_last_blood.red_outpost_HP-game_robot_HP.red_outpost_HP) >= 90  )
			{
				blood_judge_flag = 1;
			}
		else
		{
			blood_add++;
			if(blood_add > 20)
			{
			   blood_judge_flag = 0;
				 blood_add = 0;
			}
			
		}
	}
	
	Blood_Init();
	
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void Shoot_If_Hit(ui_string_frame_t *If_Hit)
{
	if(If_Hit == NULL)
	{
		return;
	}
	
	If_Hit->option.figure_name[0] = '1';
	If_Hit->option.figure_name[1] = '8';
	If_Hit->option.figure_name[2] = '9';
	
	if(UI_JUDGE == 0)
	{
		If_Hit->option.operate_tpyel = UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		If_Hit->option.operate_tpyel = UI_Graph_Change;
	}
    If_Hit->option.figure_tpye = 7;
    If_Hit->option.layer = 1;
    If_Hit->option.font_size = 40;
    If_Hit->option.start_x = 945;
    If_Hit->option.start_y = 711;
	  if(blood_judge_flag == 1)
		{
			If_Hit->option.color = UI_Color_Purplish_red;
		}
		else If_Hit->option.color = UI_Color_White;
	  
	  If_Hit->option.width = 2;
	  If_Hit->option.str_length = 6;
		strcpy(If_Hit->option.string, "H");

		ui_proc_string_frame(If_Hit);
}
/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
void Fire_Ok(ui_interface_line_t *fire_line1, ui_interface_line_t *fire_line2)
{
	Read_Blood();
	fire_line1->figure_name[0] = '7';
	fire_line1->figure_name[1] = '1';
	fire_line1->figure_name[2] = '0';
	if(UI_JUDGE == 0)
	{
		fire_line1->operate_tpyel = UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		fire_line1->operate_tpyel = UI_Graph_Change;
	}
	fire_line1->layer = 7;
	if(blood_judge_flag == 1)
	{
		fire_line1->color = UI_Color_Purplish_red;
	}
	else
	{
		fire_line1->color = UI_Color_White;
	}
	fire_line1->width = 1;
	fire_line1->start_x = 911;
	fire_line1->start_y = 600;
	fire_line1->end_x = 1011;
	fire_line1->end_y = 486;
	fire_line1->figure_tpye = UI_Graph_Line;
	
	fire_line2->figure_name[0] = '7';
	fire_line2->figure_name[1] = '2';
	fire_line2->figure_name[2] = '0';
	if(UI_JUDGE == 0)
	{
		fire_line2->operate_tpyel =  UI_Graph_ADD;
	}
	if(UI_JUDGE == 1)
	{
		fire_line2->operate_tpyel = UI_Graph_Change;
	}
	fire_line2->layer = 7;
	if(blood_judge_flag == 1)
	{
		fire_line2->color = UI_Color_Purplish_red;
	}
	else
	{
		fire_line2->color = UI_Color_White;
	}
	fire_line2->width = 1;
	fire_line2->start_x = 1011;
	fire_line2->start_y = 600;
	fire_line2->end_x = 911;
	fire_line2->end_y = 486;
	fire_line2->figure_tpye = UI_Graph_Line;
	
	ui_proc_image_frame(2,fire_line1,fire_line2);
	  
}


/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 
//void Fire_Ok(ui_interface_round_t *fireok)
//{
//	fireok->figure_name[0] = 7;
//	fireok->figure_name[1] = 1;
//	fireok->figure_name[2] = 0;
//	if(UI_JUDGE == 0)
//	{
//		fireok->operate_tpyel =  UI_Graph_ADD;
//	}
//	if(UI_JUDGE == 1)
//	{
//		fireok->operate_tpyel = UI_Graph_Change;
//	}
//	fireok->layer = 7;
//	if(blood_judge_flag == 1)
//	{
//		fireok->color = UI_Color_Green;
//	}
//	else
//	{
//		fireok->color = UI_Color_White;
//	}
//	fireok->width = 1;
//	fireok->start_x = 960;
//	fireok->start_y = 540;
//	fireok->radius = 40;
//	fireok->figure_tpye = UI_Graph_Circle;
//}


 
 


