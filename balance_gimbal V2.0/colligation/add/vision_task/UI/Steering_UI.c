/*******************************************************************
  * File Name   : Steering_UI
  * Description : 舵轮步兵UI的使用，基于孙老师UI
  * Author      : 刘嘉诚
  * QQ          ：
  * Telephone   : 
********************************************************************
  *
  * Copyright (c) 2022 Nautilus - Wuhan Institute of Technology
  * All rights reserved.
  *

ps: RoboMaster_裁判系统串口协议附录 V1.3
	频率最大为10Hz
*******************************************************************/
#include "Steering_UI.h"
#include "bsp_can.h"
#include "referee.h"
#include "ins_task.h"
#include "remote_control.h"
#include "cmsis_os.h"
#include "pill.h"
#include "vision_task.h"
#include "chassis.h"
#include "shoot.h"
#include "head.h"
#include "mode.h"
#include "config.h"

bool Report_IF_Fric3508_SetSpeed(void);

/*-----------------------------------------控制层-----------------------------------------*/
/**
 * @brief UI发送总函数
 * @note  UI send
 * @param 
 */
 
int UI_cnt;
int aasd=0;
//void UI_Task(void)
//{
//	for(;;)   
//	{	
//		UI_ID_Set();
//		
////		UI_NAUTILUS_LOGO();//放这个位置显示比较流畅
//		
//		if(rc_ctrl.keyboard.key_G == 1)
//		{
//			UI_Reset();				//放在浮点型之后运行,按G手动刷新UI
//		}
//		else 
//		{
//			UI_Cap_Voltage();		//电容电压
//			UI_Cap();				//弧形显示电容电压
//			UI_Pitch_Angle();		//pitch轴角度
//			UI_Action_Mode();		//运动模式标识
//			UI_Shoot_Mode();		//拨弹轮状态
//			UI_Fric_Mode();			//摩擦轮状态
//			UI_Vision_Mode();		//视觉模式
//			UI_Special_ACT();		//特殊运动模式，动态
////			UI_Pitch_Mode();
////		    UI_Shoot_Num();
//			UI_Power_Mode();
//			UI_Ctrl_Mode();
////			UI_DM_Mode();
////			UI_Shift_Mode();
//				UI_SendGraph( 7, Special_ACT_3,Special_ACT_2,Vision_Mode_1,gimbal_UI,shoot_UI,SC_Vol_Arc,SC_Vol_Arc);//放在下一行（连续发7个）的前面就很丝滑，放后面就卡住
//				osDelay(10);
//				UI_SendGraph( 7, SC_Vol, Pitch_Angle, Action_Mode_1, Fric_Mode_1, Shoot_Mode_1,chassis_UI,Ctrl_Mode_1);
//				osDelay(10);
//		}
////			UI_SendGraph( 5, UI_ShootNum_1, UI_ShootNum_3,UI_ShootNum_2,UI_ShootNum_4,UI_ShootNum_5);
////			osDelay(30);
////			UI_SendGraph( 1,Shift_Mode);//放在下一行（连续发7个）的前面就很丝滑，放后面就卡住
////			osDelay(30);
////			UI_SendGraph( 1, DM_Mode);//放在下一行（连续发7个）的前面就很丝滑，放后面就卡住
////		}
//		
////		if(rc_ctrl.keyboard.key_G == 1)
////		{
//////			UI_Reset();				//放在浮点型之后运行,按R手动刷新UI
////			Float_Draw(&Pitch_Angle, "acb", 1, 7, 3, 15, 1, 3, 1050, 540, -INS.Pitch);//PITCH角度//图层7 字号15 小数位数1 线宽3 颜色3(橙色)
////		}
////		else 
////		{
//////			UI_Cap_Voltage();		//电容电压
//////			UI_Cap();				//弧形显示电容电压
////			UI_Pitch_Angle();		//pitch轴角度
//////			UI_Action_Mode();		//运动模式标识
//////			UI_Shoot_Mode();		//拨弹轮状态
//////			UI_Fric_Mode();			//摩擦轮状态
//////			UI_Vision_Mode();		//视觉模式
//////			UI_Special_ACT();		//特殊运动模式，动态
////////			UI_Pitch_Mode();
////////		  UI_Shoot_Num();
//////			UI_Power_Mode();
//////			UI_Ctrl_Mode();
////////			UI_DM_Mode();
////////			UI_Shift_Mode();
//////			UI_SendGraph( 7, Special_ACT_3,Special_ACT_2,Vision_Mode_1,gimbal_UI,shoot_UI,SC_Vol_Arc,SC_Vol_Arc);//放在下一行（连续发7个）的前面就很丝滑，放后面就卡住
//////			osDelay(10);			
//////			UI_SendGraph( 7, SC_Vol, Pitch_Angle, Action_Mode_1, Fric_Mode_1, Shoot_Mode_1,chassis_UI,Ctrl_Mode_1);
//////			osDelay(10);
////////			UI_SendGraph( 5, UI_ShootNum_1, UI_ShootNum_3,UI_ShootNum_2,UI_ShootNum_4,UI_ShootNum_5);
////////			osDelay(30);
////////			UI_SendGraph( 1,Shift_Mode);//放在下一行（连续发7个）的前面就很丝滑，放后面就卡住
////////			osDelay(30);
////////			UI_SendGraph( 1, DM_Mode);//放在下一行（连续发7个）的前面就很丝滑，放后面就卡住
////		}
////		UI_SendGraph(1,Pitch_Angle);
//	}
//}


/**
 * @brief 刷新UI
 * @note  防止浮点型在UI清除之后不显示
 * @param 
 */
void UI_Reset(void)
{
		//静态UI创建操作
		UI_Gun_Sight();			//瞄准镜
		UI_Anticollition();		//防撞提示
	
		UI_SendGraph( 5, Anticollition_4, Anticollition_5, Anticollition_6, Anticollition_7, Anticollition_8);
		vTaskDelay(30);
	
		UI_SendGraph(5, GUN_Sight_MainAxis, GUN_Sight_LateralAxis_2, Vision_Mode_1, Anticollition_1, Anticollition_2);
		vTaskDelay(30);
		//车体状态UI
		Circle_Draw(&chassis_UI, "851", 1, 3, 1, 8, 200, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
		Circle_Draw(&gimbal_UI, "852", 1, 3, 1, 8, 275, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
		Circle_Draw(&shoot_UI, "853", 1, 3, 1, 8, 350, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
		Circle_Draw(&Ctrl_Mode_1, "888", 1, 4, 8, 8, 425, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
//		
		//电容
		Arc_Draw(&SC_Outline_Arc_1, "711", 1, 6, 1, 1, 45, 135, 960, 540, 301, 301);//操作1 创建，图层6，颜色1黄色，线宽1，起始角度，终点角度，圆心（960，540）,xy半径
		Arc_Draw(&SC_Outline_Arc_2, "712", 1, 6, 1, 1, 45, 135, 960, 540, 295, 295);//操作1 创建，图层6，颜色1黄色，线宽1，起始角度，终点角度，圆心（960，540）,xy半径
		Line_Draw(&SC_Outline_Line_1, "713", 1, 6, 1, 1, 1168, (1080-331), 1173, (1080-326) );//操作1 创建，图层6，颜色1黄色，线宽1，
		Line_Draw(&SC_Outline_Line_2, "714", 1, 6, 1, 1, 1168, (1080-747), 1173, (1080-753) );//操作1 创建，图层6，颜色1黄色，线宽1，
		Arc_Draw(&SC_Vol_Arc, "715", 1, 6, 5, 5, 45, 135, 960, 540, 298, 298);//操作1 创建，图层6，颜色5粉色，线宽5，起始角度，终点角度，圆心（960，540）,xy半径
		
		UI_SendGraph( 7, chassis_UI, gimbal_UI, shoot_UI,Vision_Mode_1, Ctrl_Mode_1,SC_Outline_Arc_1,SC_Outline_Arc_2);
		vTaskDelay(30);
		
		//动态UI创建操作
		Float_Draw(&SC_Vol, "abc", 1, 6, 6, 40, 2, 3, 200, 700, SuperCAP.C_Vol);//电容电压//图层6 字号40 线宽3 颜色6(青色)
		
		Float_Draw(&Pitch_Angle, "acb", 1, 7, 3, 15, 1, 3, 1050, 540, -INS.Pitch);//PITCH角度//图层7 字号15 小数位数1 线宽3 颜色3(橙色)
		
		Circle_Draw(&Action_Mode_1, "411", 1, 3, 8, 8, 795, 150, 15);//运动模式//操作1 添加，图层3，颜色1黄色，线宽8，, 半径5
		
		Circle_Draw(&Fric_Mode_1, "511", 1, 4, 8, 8, 905, 150, 15);//摩擦轮状态//操作1 添加，图层4，颜色1黄色，线宽8，, 半径5
		
		Circle_Draw(&Shoot_Mode_1, "611", 1, 5, 8, 8, 1015, 150, 15);//拨弹轮状态//操作1 添加，图层5，颜色1黄色，线宽8，, 半径5
		
		
		
		Circle_Draw(&Vision_Mode_1, "211", 1, 5, 1, 8, 1125, 150, 15);//视觉模式//操作1 添加，图层5，颜色1黄色，线宽8，, 半径5		//默认视觉关闭
		

		UI_SendGraph( 7, SC_Vol, Pitch_Angle, Action_Mode_1, Fric_Mode_1, Shoot_Mode_1,SC_Outline_Line_1,SC_Outline_Line_2);
		vTaskDelay(30);
	
//		
//		Circle_Draw(&UI_ShootNum_1, "971", 1, 4, 0, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
//		Circle_Draw(&UI_ShootNum_2, "972", 1, 4, 0, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
//		Circle_Draw(&UI_ShootNum_3, "973", 1, 4, 0, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
//		Circle_Draw(&UI_ShootNum_4, "974", 1, 4, 0, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
//		Circle_Draw(&UI_ShootNum_5, "975", 1, 4, 0, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
//		UI_SendGraph( 5, UI_ShootNum_1, UI_ShootNum_3,UI_ShootNum_2,UI_ShootNum_4,UI_ShootNum_5);
//		vTaskDelay(40);

//		Circle_Draw(&Pitch_Mode, "814", 1, 4, 6, 8, 955, 75, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5

		// UI_SendGraph( 1, UI_ShootNum);
		// vTaskDelay(20);
		//运动状态
		Line_Draw(&Special_ACT_1, "911", 1, 1, 6, 6, 570, 250, 570, 290 );	//操作1 添加，图层2，颜色0主色，线宽4
		Circle_Draw(&Special_ACT_2, "912", 1, 1, 0, 2, 570, 230, 35);			//操作1 添加，图层1，颜色2绿色，线宽2，半径35
		Arc_Draw(&Special_ACT_3, "913", 1, 2, 6, 6, 135, 225, 570, 230, 35, 35 );	//操作1 添加，图层1，颜色0主色，线宽2，半径35
		UI_SendGraph(5,Special_ACT_2, Special_ACT_3,Special_ACT_1,SC_Vol_Arc,Anticollition_3 );

		vTaskDelay(30);
	
		
}

/*-----------------------------------------功能层-----------------------------------------*/
/**
 * @brief 根据裁判系统信息变更ui发送ID
 * @note  Change send ID
 * @param 
 */
void UI_ID_Set(void)
{
	Robot_ID = robot_status.robot_id;
	Cilent_ID = Robot_ID + 0x0100;
}

/**
 * @brief 1--辅助瞄准
 * @note  auxiliary aim
 * @param 命名方式 第一位表示瞄准线类，第二位表示瞄准线分类（竖线1）（横线2），第三位从上到下，从左到右1234。。
 */
Graph_Data_t GUN_Sight_MainAxis;//瞄准镜中轴
Graph_Data_t GUN_Sight_LateralAxis_1;//横轴线 1
Graph_Data_t GUN_Sight_LateralAxis_2;//横轴线 2
Graph_Data_t GUN_Sight_LateralAxis_3;//横轴线 3
void UI_Gun_Sight(void)
{
	Line_Draw( &GUN_Sight_MainAxis, "111", 1, 0, 1, 2, 960, 800, 960, 280 );//操作1(添加), 图层0, 颜色1(黄色), 线宽2
	//Line_Draw( &GUN_Sight_LateralAxis_1, "121", 1, 0, 1, 2, 960, 625, 1020, 625 );
//	Circle_Draw(&DM_Mode, "858", 1, 5, 8, 8, 1055, 75, 15);//操作2 修改，图层5，颜色5粉色，线宽8，, 半径5
	Line_Draw( &GUN_Sight_LateralAxis_2, "122", 1, 0, 1, 2, 910, 540, 1010, 540 );
	//Line_Draw( &GUN_Sight_LateralAxis_3, "123", 1, 0, 1, 2, 960, 380, 1020, 380 );//三米
	Circle_Draw(&Shift_Mode, "857", 1, 5, 8, 8, 1125, 150, 15);//操作2 修改，图层5，颜色7黑色，线宽8，, 半径5


}

/**
 * @brief 视觉模式显示
 * @note  display VISION_Mode
 * @param 
 */
Graph_Data_t visual_field_4;
Graph_Data_t Vision_Mode_1;	//动态
void UI_Vision_Mode(void)
{
	if(mode.vision ==fan_max)
		Circle_Draw(&Vision_Mode_1, "211", 2, 5, 1, 8, 1125, 150, 15);//操作2 修改，图层5，颜色2绿色，线宽8，, 半径5	//大符模式
	if(mode.vision ==fan_min)
		Circle_Draw(&Vision_Mode_1, "211", 2, 5, 6, 8, 1125, 150, 15);//操作2 修改，图层5，颜色5粉色，线宽8，, 半径5	//小符模式
	if(mode.vision ==armour)
		Circle_Draw(&Vision_Mode_1, "211", 2, 5, 0, 8, 1125, 150, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5	//装甲板模式
	if(mode.vision_switch==close)				
		Circle_Draw(&Vision_Mode_1, "211", 2, 5, 8, 8, 1125, 150, 15);//操作2 修改，图层5，颜色7黑色，线宽8，, 半径5	//关闭
}

/**
 * @brief 弹道落点
 * @note  
 * @param 命名方式 
 */
Graph_Data_t Anticollition_1;//3m弹道框
Graph_Data_t Anticollition_2;
Graph_Data_t Anticollition_3;
Graph_Data_t Anticollition_4;

Graph_Data_t Anticollition_5;//1m弹道框
Graph_Data_t Anticollition_6;
Graph_Data_t Anticollition_7;
Graph_Data_t Anticollition_8;
void UI_Anticollition(void)
{
	
	//3m线-小步兵
//	Line_Draw( &Anticollition_1, "321", 1, 2, 1, 2, 972, 500, 972, 465 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
//	Line_Draw( &Anticollition_2, "322", 1, 2, 1, 2, 936, 500, 936, 465 );
//	Line_Draw( &Anticollition_3, "323", 1, 2, 1, 2, 936, 500, 972, 500 );//3m
//	Line_Draw( &Anticollition_4, "324", 1, 2, 1, 2, 936, 465, 972, 465 );//3m
	//3m线-全向
	Line_Draw( &Anticollition_5, "325", 1, 2, 1, 2, 1005, 470, 1005, 440 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
	Line_Draw( &Anticollition_6, "326", 1, 2, 1, 2, 965, 470, 965, 440 );
	Line_Draw( &Anticollition_7, "327", 1, 2, 1, 2, 965, 470, 1005, 470 );//1m
	Line_Draw( &Anticollition_8, "328", 1, 2, 1, 2, 965, 440, 1005, 440 );
//	
	
	//1m线-小步兵
//	Line_Draw( &Anticollition_5, "325", 1, 2, 1, 2, 1025, 515, 1025, 375 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
//	Line_Draw( &Anticollition_6, "326", 1, 2, 1, 2, 855, 515, 855, 375 );
//	Line_Draw( &Anticollition_7, "327", 1, 2, 1, 2, 855, 515, 1025, 515 );//1m
//	Line_Draw( &Anticollition_8, "328", 1, 2, 1, 2, 855, 375, 1025, 375 );//1m
	//1m线-全向
	Line_Draw( &Anticollition_1, "321", 1, 2, 1, 2, 1035, 495, 1035, 387 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
	Line_Draw( &Anticollition_2, "322", 1, 2, 1, 2, 915, 495, 915, 387 );
	Line_Draw( &Anticollition_3, "323", 1, 2, 1, 2, 915, 495, 1035, 495 );//1m
	Line_Draw( &Anticollition_4, "324", 1, 2, 1, 2, 915, 387, 1035, 387 );//1m


}

/**
 * @brief 电容电压显示
 * @note  display SuperCap voltage
 * @param 
 */
FloInt_Data_t SC_Vol;
float C_Vol_Last;
void UI_Cap_Voltage(void)
{
		if((SuperCAP.C_Vol-C_Vol_Last)<=0.2f || (SuperCAP.C_Vol-C_Vol_Last)>=-0.2f){
			Float_Draw(&SC_Vol, "abc", 2, 6, 6, 40, 2, 3, 200, 700, SuperCAP.C_Vol);//修改
		}
		C_Vol_Last = SuperCAP.C_Vol;
}

/**
 * @brief 发弹量显示
 * @note  display SuperCap voltage
 * @param 
 */
Graph_Data_t UI_ShootNum_1;
Graph_Data_t UI_ShootNum_2;
Graph_Data_t UI_ShootNum_3;
Graph_Data_t UI_ShootNum_4;
Graph_Data_t UI_ShootNum_5;
int32_t ShootNum = 0;
int32_t Last_Num;
void UI_Shoot_Num(void)
{
	ShootNum = Report_Shoot_NUM();
	if(ShootNum <= 100)
	{
		Circle_Draw(&UI_ShootNum_5, "975", 2, 4, 0, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_4, "974", 2, 4, 0, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_3, "973", 2, 4, 0, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_2, "972", 2, 4, 0, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_1, "971", 2, 4, 0, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5

	}
	if(ShootNum <=200 && ShootNum > 100)
	{
		Circle_Draw(&UI_ShootNum_5, "975", 2, 4, 8, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_4, "974", 2, 4, 0, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_3, "973", 2, 4, 0, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_2, "972", 2, 4, 0, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_1, "971", 2, 4, 0, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	}
	else if(ShootNum <=300 && ShootNum > 200)
	{
		Circle_Draw(&UI_ShootNum_5, "975", 2, 4, 8, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_4, "974", 2, 4, 8, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_3, "973", 2, 4, 0, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_2, "972", 2, 4, 0, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_1, "971", 2, 4, 0, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	}
	else if(ShootNum <=400 && ShootNum > 300)
	{
		Circle_Draw(&UI_ShootNum_5, "975", 2, 4, 8, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_4, "974", 2, 4, 8, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_3, "973", 2, 4, 8, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_2, "972", 2, 4, 0, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_1, "971", 2, 4, 0, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	}
	else if(ShootNum <=500 && ShootNum > 400)
	{
		Circle_Draw(&UI_ShootNum_5, "975", 2, 4, 8, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_4, "974", 2, 4, 8, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_3, "973", 2, 4, 8, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_2, "972", 2, 4, 8, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_1, "971", 2, 4, 0, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	}
	else if(ShootNum > 500)
	{
		Circle_Draw(&UI_ShootNum_5, "975", 2, 4, 8, 8, 1655, 750, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_4, "974", 2, 4, 8, 8, 1655, 675, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_3, "973", 2, 4, 8, 8, 1655, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_2, "972", 2, 4, 8, 8, 1655, 525, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
		Circle_Draw(&UI_ShootNum_1, "971", 2, 4, 8, 8, 1655, 450, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	}
	Last_Num = ShootNum;
}

/**
 * @brief Pitch轴角度
 * @note  display Pitch Angle
 * @param 
 */


FloInt_Data_t Pitch_Angle;
double Pitch_Last;
void UI_Pitch_Angle(void)
{
	if((-INS.Roll-Pitch_Last)<=0.1 || (-INS.Roll-Pitch_Last)>=-0.1){
		if(mode.shoot ==close_s)
			Float_Draw(&Pitch_Angle, "acb", 2, 7, 6, 15, 1, 3, 1050, 540, -INS.Roll);//有变化则修改,青色
		else Float_Draw(&Pitch_Angle, "acb", 2, 7, 5, 15, 1, 3, 1050, 540, -INS.Roll);//有变化则修改,粉色
	}

	Pitch_Last = -INS.Roll;
}


/**
 * @brief 底盘运动模式显示
 * @note  display Action Mode
 * @param 
 */
Graph_Data_t Action_Mode_1;
void UI_Action_Mode(void)
{
	if(mode.chassis  == invariant)
		Circle_Draw(&Action_Mode_1, "411", 2, 3, 8, 8, 795, 150, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
	if(mode.chassis  == follow)
		Circle_Draw(&Action_Mode_1, "411", 2, 3, 0, 8, 795, 150, 15);//操作2 修改，图层3，颜色6青色，线宽8，, 半径5
	if(mode.chassis  == top)
		Circle_Draw(&Action_Mode_1, "411", 2, 3, 6, 8, 795, 150, 15);//操作2 修改，图层3，颜色5粉色，线宽8，, 半径5
}





/**
 * @brief power显示
 * @note  display Action Mode
 * @param 
 */
Graph_Data_t shoot_UI;
Graph_Data_t gimbal_UI;
Graph_Data_t chassis_UI;
void UI_Power_Mode(void)
{
	if(Report_IF_Chassis_work() == false)
		Circle_Draw(&chassis_UI, "851", 2, 3, 8, 8, 200, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
	else
		Circle_Draw(&chassis_UI, "852", 2, 3, 0, 8, 200, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
	if(Report_IF_Gimbal_work() == false)
		Circle_Draw(&gimbal_UI, "852", 2, 3, 8, 8, 275, 600, 15);//操作2 修改，图层3，颜色6青色，线宽8，, 半径5
	else
		Circle_Draw(&gimbal_UI, "851", 2, 3, 0, 8, 275, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
	if(Report_IF_ArmorBooster_work() == false)
		Circle_Draw(&shoot_UI, "853", 2, 3, 8, 8, 350, 600, 15);//操作2 修改，图层3，颜色5粉色，线宽8，, 半径5
	else
		Circle_Draw(&shoot_UI, "853", 2, 3, 0, 8, 350, 600, 15);//操作2 修改，图层3，颜色7黑色，线宽8，, 半径5
}
/**
 * @brief 摩擦轮显示
 * @note  display Friction
 * @param 
 */
Graph_Data_t Fric_Mode_1;
void UI_Fric_Mode(void)
{
	if(Report_IF_Fric3508_SetSpeed() == YES && mode.shoot  == start_s)
		Circle_Draw(&Fric_Mode_1, "511", 2, 4, 0, 8, 905, 150, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	if(Report_IF_Fric3508_SetSpeed() == NO || mode.shoot == close_s)
		Circle_Draw(&Fric_Mode_1, "511", 2, 4, 8, 8, 905, 150, 15);//操作2 修改，图层4，颜色7黑色，线宽8，, 半径5
}

/**
 * @brief 控制模式
 * @note  display Friction
 * @param 
 */
Graph_Data_t Ctrl_Mode_1;
void UI_Ctrl_Mode(void)
{
	if(mode.controls == controller)
		Circle_Draw(&Ctrl_Mode_1, "888", 2, 4, 8, 8, 425, 600, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	if(mode.controls == keyboart)
		Circle_Draw(&Ctrl_Mode_1, "888", 2, 4, 0, 8, 425, 600, 15);//操作2 修改，图层4，颜色7黑色，线宽8，, 半径5
}

/**
 * @brief 摩擦轮显示
 * @note  display Friction
 * @param 
 */
Graph_Data_t Pitch_Mode;
void UI_Pitch_Mode(void)
{
	if(flag_change == 0)
		Circle_Draw(&Pitch_Mode, "814", 2, 4, 0, 8, 955, 75, 15);//操作2 修改，图层4，颜色6青色，线宽8，, 半径5
	if(flag_change == 1)
		Circle_Draw(&Pitch_Mode, "814", 2, 4, 8, 8, 955, 75, 15);//操作2 修改，图层4，颜色7黑色，线宽8，, 半径5
}

/**
 * @brief 发弹显示
 * @note  display Shoot
 * @param 
 */
#define SinFire 0	//单发
#define ConFire 1//连发
Graph_Data_t Shoot_Mode_1;
void UI_Shoot_Mode(void)
{
	
	if(rc_ctrl.keyboard.flag_B==0)
		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 0, 8, 1015, 150, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5
	else if(rc_ctrl.keyboard.flag_B==1)
		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 6, 8, 1015, 150, 15);//操作2 修改，图层5，颜色5粉色，线宽8，, 半径5
	if(tire_retreat_current>=100)
		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 1, 8, 1015, 150, 15);//操作2 修改，图层5，颜色7黑色，线宽8，, 半径5
	
	
//	if(mode.pill ==stop)
//		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 8, 8, 1015, 150, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5
//	else if(mode.pill ==odd)
//		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 0, 8, 1015, 150, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5
//	else if(mode.pill ==continuous)
//		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 6, 8, 1015, 150, 15);//操作2 修改，图层5，颜色5粉色，线宽8，, 半径5
//	if(tire_retreat_current>200)
//		Circle_Draw(&Shoot_Mode_1, "611", 2, 5, 1, 8, 1015, 150, 15);//操作2 修改，图层5，颜色7黑色，线宽8，, 半径5
}

/**
 * @brief 加速显示
 * @note  display Shoot
 * @param 
 */
Graph_Data_t Shift_Mode;
void UI_Shift_Mode(void)
{
	if(rc_ctrl.keyboard.key_Shift == 1)
		Circle_Draw(&Shift_Mode, "857", 2, 5, 0, 8, 1125, 150, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5
	if(rc_ctrl.keyboard.key_F == 1)
		Circle_Draw(&Shift_Mode, "857", 2, 5, 6, 8, 1125, 150, 15);//操作2 修改，图层5，颜色5粉色，线宽8，, 半径5
	if(rc_ctrl.keyboard.key_F == 0 && rc_ctrl.keyboard.key_Shift == 0)
		Circle_Draw(&Shift_Mode, "857", 2, 5, 8, 8, 1125, 150, 15);//操作2 修改，图层5，颜色7黑色，线宽8，, 半径5
}

/**
 * @brief pitch使能显示
 * @note  display Shoot
 * @param 
 */
Graph_Data_t DM_Mode;
void UI_DM_Mode(void)
{
	if(rc_ctrl.keyboard.flag_B == 0)
		Circle_Draw(&DM_Mode, "858", 2, 5, 0, 8, 1055, 75, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5
	else
		Circle_Draw(&DM_Mode, "858", 2, 5, 6, 8, 1055, 75, 15);//操作2 修改，图层5，颜色6青色，线宽8，, 半径5
}

/**
 * @brief 电容电压显示
 * @note  display SuperCap voltage
 * @param 
 */
Graph_Data_t SC_Outline_Arc_1;
Graph_Data_t SC_Outline_Arc_2;
Graph_Data_t SC_Outline_Line_1;
Graph_Data_t SC_Outline_Line_2;
Graph_Data_t SC_Vol_Arc;
float CAP_Vol_Angle;
void UI_Cap(void)
{
	
	CAP_Vol_Angle = 135.0f - SuperCAP.C_Vol/23.0f*90.0f;
	if(CAP_Vol_Angle>=134)
		CAP_Vol_Angle = 134;//等于135时ui会变成一个整圆，防止这种情况
	if(SuperCAP.C_Vol>=16)
		Arc_Draw(&SC_Vol_Arc, "715", 2, 6, 6, 5, CAP_Vol_Angle, 135, 960, 540, 298, 298);//操作2 更新，图层6，颜色2绿色，线宽5，起始角度，终点角度，圆心（960，540）,xy半径
	if(SuperCAP.C_Vol<16)
		Arc_Draw(&SC_Vol_Arc, "715", 2, 6, 5, 5, CAP_Vol_Angle, 135, 960, 540, 298, 298);//操作2 更新，图层6，颜色5粉色，线宽5，起始角度，终点角度，圆心（960，540）,xy半径
}
	


/**
 * @brief 特殊运动模式显示
 * @note  Special ACT
 * @param 
 */
Graph_Data_t Special_ACT_1;//云台朝向
Graph_Data_t Special_ACT_2;//边框圆
Graph_Data_t Special_ACT_3;//灯条1/4圆
//以（1350，230）为圆心


void UI_Special_ACT(void)
{
	int angle_1;
	int angle_2;
	double  ref;

	ref=(yaw_motor.Angle+1550+4096)*360/8192;
	if(ref>360) ref-=360;
		if(ref>=0&&ref<=360){// 0<=ref<=180 时
		angle_1 = (int)ref;
		angle_2 = (int)angle_1+90;
		Arc_Draw(&Special_ACT_3, "913", 2, 2, 6, 7, angle_1, angle_2, 570, 230, 35, 35 );	//操作2 更改，图层1，颜色0主色，线宽6，半径35
	}
}



/*-----------------------------------------整活层-----------------------------------------*/
/**
 * @brief NAUTILUS之LOGO显示
 * @note  
 * @param 
 */
int LOGO_cnt;
void UI_NAUTILUS_LOGO(void)
{
	if(rc_ctrl.keyboard.flag_Z == 1)
	{
		if(LOGO_cnt == 6){
			UI_LOGO_1();
			UI_SendGraph(5, LOGO_1_1, LOGO_1_2, LOGO_1_3, LOGO_1_1, LOGO_1_1);
		}
		if(LOGO_cnt == 5){
			UI_LOGO_2();
			UI_SendGraph(5, LOGO_2_1, LOGO_2_2, LOGO_2_3, LOGO_2_4, LOGO_2_1);
		}
		if(LOGO_cnt == 4){
			UI_LOGO_3();
			UI_SendGraph(5, LOGO_3_1, LOGO_3_2, LOGO_3_3, LOGO_3_4, LOGO_3_1);
		}
		if(LOGO_cnt == 3){
			UI_LOGO_4();
			UI_SendGraph(5, LOGO_4_1, LOGO_4_2, LOGO_4_3, LOGO_4_4, LOGO_4_1);
		}
		if(LOGO_cnt == 2){
			UI_LOGO_5();
			UI_SendGraph(5, LOGO_5_1, LOGO_5_2, LOGO_5_3, LOGO_5_4, LOGO_5_1);
		}
		if(LOGO_cnt == 1){
			UI_LOGO_6();
			UI_SendGraph(5, LOGO_6_1, LOGO_6_2, LOGO_6_3, LOGO_6_4, LOGO_6_1);
		}
		if(LOGO_cnt == 0){
			UI_LOGO_7();
			UI_SendGraph(5, LOGO_7_1, LOGO_7_2, LOGO_7_3, LOGO_7_4, LOGO_7_1);
		}
		if(LOGO_cnt == 7){
			UI_LOGO_8();
			UI_SendGraph(1, LOGO_8_1);
		}
		if(LOGO_cnt >= 8){
			UI_LOGO_9();
		}
		LOGO_cnt++;
	}
	else
	{
		UI_Delete( 1, 8 );
		UI_Delete( 1, 9 );
		LOGO_cnt = 0;
	}
}


/**
 * @brief LOGO的第一部分
 * @note  LOGO_1
 * @param 
 */
Graph_Data_t LOGO_1_1;//直线      
Graph_Data_t LOGO_1_2;//直线
Graph_Data_t LOGO_1_3;//直线
void UI_LOGO_1(void)
{
	Line_Draw( &LOGO_1_1, "811", 1, 8, 6, 4, 802, 440, 848, 672 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_1_2, "812", 1, 8, 6, 4, 848, 672, 913, 623 );
	Line_Draw( &LOGO_1_3, "813", 1, 8, 6, 4, 913, 623, 802, 440 );
}

/**
 * @brief LOGO的第二部分
 * @note  LOGO_2
 * @param 
 */
Graph_Data_t LOGO_2_1;//直线
Graph_Data_t LOGO_2_2;//直线
Graph_Data_t LOGO_2_3;//直线
Graph_Data_t LOGO_2_4;//圆弧
void UI_LOGO_2(void)
{
	Line_Draw( &LOGO_2_1, "821", 1, 8, 6, 4, 919, 634, 858, 683 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_2_2, "822", 1, 8, 6, 4, 858, 683, 934, 742 );
	Line_Draw( &LOGO_2_3, "823", 1, 8, 6, 4, 934, 742, 952, 652 );
	Arc_Draw( &LOGO_2_4, "824", 1, 8, 6, 4, 310, 344, 971, 588, 66, 66 );//310度-344度
}

/**
 * @brief LOGO的第三部分
 * @note  LOGO_3
 * @param 
 */
Graph_Data_t LOGO_3_1;//直线
Graph_Data_t LOGO_3_2;//直线
Graph_Data_t LOGO_3_3;//直线
Graph_Data_t LOGO_3_4;//圆弧
void UI_LOGO_3(void)
{
	Line_Draw( &LOGO_3_1, "831", 1, 8, 6, 4, 962, 655, 948, 732 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_3_2, "832", 1, 8, 6, 4, 948, 732, 1047, 730 );
	Line_Draw( &LOGO_3_3, "833", 1, 8, 6, 4, 1047, 730, 1000, 648 );
	Arc_Draw( &LOGO_3_4, "834", 1, 8, 6, 4, 352, 386, 971, 588, 66, 66 );//352, 386
}

/**
 * @brief LOGO的第四部分
 * @note  LOGO_4
 * @param 
 */
Graph_Data_t LOGO_4_1;//直线
Graph_Data_t LOGO_4_2;//直线
Graph_Data_t LOGO_4_3;//直线
Graph_Data_t LOGO_4_4;//圆弧
void UI_LOGO_4(void)
{
	Line_Draw( &LOGO_4_1, "841", 1, 8, 6, 4, 1008, 641, 1049, 709 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_4_2, "842", 1, 8, 6, 4, 1049, 709, 1121, 638 );
	Line_Draw( &LOGO_4_3, "843", 1, 8, 6, 4, 1121, 638, 1030, 613 );
	Arc_Draw( &LOGO_4_4, "844", 1, 8, 6, 4, 34, 68, 971, 588, 66, 66 );//34, 68
}

/**
 * @brief LOGO的第五部分
 * @note  LOGO_5
 * @param 
 */
Graph_Data_t LOGO_5_1;//直线
Graph_Data_t LOGO_5_2;//直线
Graph_Data_t LOGO_5_3;//直线
Graph_Data_t LOGO_5_4;//圆弧
void UI_LOGO_5(void)
{
	Line_Draw( &LOGO_5_1, "851", 1, 8, 6, 4, 1034, 602, 1111, 624 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_5_2, "852", 1, 8, 6, 4, 1111, 624, 1115, 523 );
	Line_Draw( &LOGO_5_3, "853", 1, 8, 6, 4, 1115, 523, 1031, 563 );
	Arc_Draw( &LOGO_5_4, "854", 1, 8, 6, 4, 78, 112, 971, 588, 66, 66 );//78, 112
}

/**
 * @brief LOGO的第六部分
 * @note  LOGO_6
 * @param 
 */
Graph_Data_t LOGO_6_1;//直线
Graph_Data_t LOGO_6_2;//直线
Graph_Data_t LOGO_6_3;//直线
Graph_Data_t LOGO_6_4;//圆弧
void UI_LOGO_6(void)
{
	Line_Draw( &LOGO_6_1, "861", 1, 8, 6, 4, 1025, 554, 1101, 520 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_6_2, "862", 1, 8, 6, 4, 1101, 520, 1037, 440 );
	Line_Draw( &LOGO_6_3, "863", 1, 8, 6, 4, 1037, 440, 999, 529 );
	Arc_Draw( &LOGO_6_4, "864", 1, 8, 6, 4, 122, 155, 971, 588, 66, 66 );//122, 155
}

/**
 * @brief LOGO的第七部分
 * @note  LOGO_7
 * @param 
 */
Graph_Data_t LOGO_7_1;//直线
Graph_Data_t LOGO_7_2;//直线
Graph_Data_t LOGO_7_3;//直线
Graph_Data_t LOGO_7_4;//圆弧
void UI_LOGO_7(void)
{
	Line_Draw( &LOGO_7_1, "871", 1, 8, 6, 4, 991, 524, 1024, 436 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
	Line_Draw( &LOGO_7_2, "872", 1, 8, 6, 4, 1024, 436, 913, 436 );
	Line_Draw( &LOGO_7_3, "873", 1, 8, 6, 4, 913, 436, 965, 522 );
	Arc_Draw( &LOGO_7_4, "874", 1, 8, 6, 4, 164, 186, 971, 588, 66, 66 );//78, 112
}

/**
 * @brief LOGO的第八部分
 * @note  LOGO_8
 * @param 
 */
Graph_Data_t LOGO_8_1;//正圆
void UI_LOGO_8(void)
{
	Circle_Draw( &LOGO_8_1, "881", 1, 8, 6, 4, 971, 588, 53 );//操作1(添加), 图层8, 颜色6(青色), 线宽2
}


/**
 * @brief LOGO的第九部分
 * @note  LOGO_9
 * @param 
 */
String_Data_t LOGO_9_1;
String_Data_t LOGO_9_2;
String_Data_t LOGO_9_3;
String_Data_t LOGO_9_4;
String_Data_t LOGO_9_5;
String_Data_t LOGO_9_6;
String_Data_t LOGO_9_7;
String_Data_t LOGO_9_8;
char *Name;
void UI_LOGO_9(void)
{
	if(LOGO_cnt == 9){
		Name = "N";
		Char_Draw( &LOGO_9_1, "891", 1, 9, 8, 8, 60, 1, 732, 418, Name );
		UI_SendChars(&LOGO_9_1);
	}
	if(LOGO_cnt == 10){
		Name = "A";
		Char_Draw( &LOGO_9_2, "892", 1, 9, 8, 8, 60, 1, 792, 418, Name );
		UI_SendChars(&LOGO_9_2);
	}
	if(LOGO_cnt == 11){
		Name = "U";
		Char_Draw( &LOGO_9_3, "893", 1, 9, 8, 8, 60, 1, 852, 418, Name );
		UI_SendChars(&LOGO_9_3);
	}
	if(LOGO_cnt == 12){
		Name = "T";
		Char_Draw( &LOGO_9_4, "894", 1, 9, 8, 8, 60, 1, 912, 418, Name );
		UI_SendChars(&LOGO_9_4);
	}
	if(LOGO_cnt == 13){
		Name = "I";
		Char_Draw( &LOGO_9_5, "895", 1, 9, 8, 8, 60, 1, 972, 418, Name );
		UI_SendChars(&LOGO_9_5);
	}
	if(LOGO_cnt == 14){
		Name = "L";
		Char_Draw( &LOGO_9_6, "896", 1, 9, 8, 8, 60, 1, 1032, 418, Name );
		UI_SendChars(&LOGO_9_6);
	}
	if(LOGO_cnt == 15){
		Name = "U";
		Char_Draw( &LOGO_9_7, "897", 1, 9, 8, 8, 60, 1, 1092, 418, Name );
		UI_SendChars(&LOGO_9_7);
	}
	if(LOGO_cnt == 16){
		Name = "S";
		Char_Draw( &LOGO_9_8, "898", 1, 9, 8, 8, 60, 1, 1152, 418, Name );
		UI_SendChars(&LOGO_9_8);
		LOGO_cnt = 0;
	}
}







/************************************************************************************UI修改添加层****************************************************************************/

void UI_state_add(void);
void UI_chassis_add(void);
void UI_vision_add(void);
void UI_shoot_add(void);
void UI_supercap_add(void);
void UI_state_update(void);
void UI_chassis_update(void);
void UI_vision_update(void);
void UI_shoot_update(void);
void UI_supercap_update(void);
void UI_bullet_add(void);
void UI_bullet_update(void);
void UI_target_add(void);
void UI_Cap_Voltage_add(void);
void UI_Cap_Voltage_update(void);
void UI_Pitch_add(void);
void UI_Pitch_update(void);
void UI_direction_add(void);
void UI_direction_update(void);
void UI_energy_add(void);
void UI_energy_update(void);
void UI_Cap_add(void);
void UI_Cap_update(void);



uint32_t UI_time;
void UI_Task(void)
{
	for(;;)   
	{	
		UI_time++;
		UI_ID_Set();
		if(rc_ctrl.keyboard.flag_G == 1)
//		if(UI_time%10  == 0)
		{
			UI_state_add();
			UI_chassis_add();
			UI_vision_add();
			UI_shoot_add();
			UI_supercap_add();
			UI_bullet_add();
			UI_target_add();
			UI_Cap_Voltage_add();
			UI_Pitch_add();
			UI_direction_add();
			UI_energy_add();
			UI_Cap_add();
		} else {
			
			if(UI_time>=1000) UI_time=0;
			
			if(UI_time%2==0){
				UI_vision_update();
				UI_shoot_update();
				UI_supercap_update();
				UI_Cap_Voltage_update();
				UI_Pitch_update();
				UI_direction_update();
				UI_Cap_update();
			}
			if(UI_time%4==0){
				UI_state_update();
				UI_chassis_update();
				UI_bullet_update();
				UI_energy_update();
			}
		}
	
	}
}





char *C_state="C";
char *G_state="G";
char *S_state="S";
char *K_state="K";
String_Data_t state_1;
String_Data_t state_2;
String_Data_t state_3;
String_Data_t state_4;
//状态UI，图层1
void UI_state_add(void)
{
	char *C_state="C";
	char *G_state="G";
	char *S_state="S";
	char *K_state="K";
	Char_Draw( &state_1, "101", 1, 1, 8, 5, 35, 1, 187, 607, C_state );
	Char_Draw( &state_2, "102", 1, 1, 8, 5, 35, 1, 255, 607, G_state );
	Char_Draw( &state_3, "103", 1, 1, 8, 5, 35, 1, 323, 607, S_state );
	Char_Draw( &state_4, "104", 1, 1, 8, 5, 35, 1, 391, 607, K_state );
	
	
	UI_SendChars(&state_1);
	osDelay (3);
	UI_SendChars(&state_2);
	osDelay (3);
	UI_SendChars(&state_3);
	osDelay (3);
	UI_SendChars(&state_4);
	osDelay (3);
}

void UI_state_update(void)
{

	if(Report_IF_Chassis_work() == false)
		Char_Draw( &state_1, "101", 2, 1, 8, 5, 35, 1, 187, 607, C_state );
	else
		Char_Draw( &state_1, "101", 2, 1, 0, 5, 35, 1, 187, 607, C_state );
	
	if(Report_IF_Gimbal_work() == false)
		Char_Draw( &state_2, "102", 2, 1, 8, 5, 35, 1, 255, 607, G_state );
	else
		Char_Draw( &state_2, "102", 2, 1, 0, 5, 35, 1, 255, 607, G_state );
	
	if(Report_IF_ArmorBooster_work() == false)
		Char_Draw( &state_3, "103", 2, 1, 8, 5, 35, 1, 323, 607, S_state );
	else
		Char_Draw( &state_3, "103", 2, 1, 0, 5, 35, 1, 323, 607, S_state );
	
	if(mode.controls==controller)
		Char_Draw( &state_4, "104", 2, 1, 8, 5, 35, 1, 391, 607, K_state );
	else
		Char_Draw( &state_4, "104", 2, 1, 0, 5, 35, 1, 391, 607, K_state );
	
	UI_SendChars(&state_1);
	osDelay (3);
	UI_SendChars(&state_2);
	osDelay (3);
	UI_SendChars(&state_3);
	osDelay (3);
	UI_SendChars(&state_4);
	osDelay (3);
	
}





//底盘UI，图层1
Graph_Data_t chassis_1;
Graph_Data_t chassis_2;
Graph_Data_t chassis_3;
Graph_Data_t chassis_4;
Graph_Data_t chassis_5;
Graph_Data_t chassis_6;

void UI_chassis_add(void)
{
	//左前箭头
	Line_Draw( &chassis_1, "111", 1, 1, 8, 4, 1514, 588, 1495, 629 );
	Line_Draw( &chassis_2, "112", 1, 1, 8, 4, 1476, 588, 1495, 629 );
	Line_Draw( &chassis_3, "113", 1, 1, 8, 5, 1495, 540, 1495, 630 );
	
	//右后箭头
	Line_Draw( &chassis_4, "114", 1, 1, 8, 4, 1542, 540, 1561, 581 );
	Line_Draw( &chassis_5, "115", 1, 1, 8, 4, 1542, 540, 1523, 581 );
	Line_Draw( &chassis_6, "116", 1, 1, 8, 4, 1542, 539, 1542, 630 );
	
	UI_SendGraph( 7,chassis_1,chassis_2,chassis_3,chassis_4,chassis_5,chassis_6,chassis_6);
	osDelay (10);
}

void UI_chassis_update(void)
{
	//左前箭头
	Line_Draw( &chassis_1, "111", 2, 1, 0, 4, 1514, 588, 1495, 629 );
	Line_Draw( &chassis_2, "112", 2, 1, 0, 4, 1476, 588, 1495, 629 );
	Line_Draw( &chassis_3, "113", 2, 1, 0, 5, 1495, 540, 1495, 630 );
	
	//右后箭头
	Line_Draw( &chassis_4, "114", 2, 1, 0, 4, 1542, 540, 1561, 581 );
	Line_Draw( &chassis_5, "115", 2, 1, 0, 4, 1542, 540, 1523, 581 );
	Line_Draw( &chassis_6, "116", 2, 1, 0, 4, 1542, 539, 1542, 630 );
	
	if(mode.chassis==top){
		Line_Draw( &chassis_1, "111", 2, 1, 0, 4, 1514, 588, 1495, 629 );
		Line_Draw( &chassis_2, "112", 2, 1, 0, 4, 1476, 588, 1495, 629 );
		Line_Draw( &chassis_3, "113", 2, 1, 0, 5, 1495, 540, 1495, 630 );
		Line_Draw( &chassis_4, "114", 2, 1, 0, 4, 1542, 540, 1561, 581 );
		Line_Draw( &chassis_5, "115", 2, 1, 0, 4, 1542, 540, 1523, 581 );
		Line_Draw( &chassis_6, "116", 2, 1, 0, 4, 1542, 539, 1542, 630 );
	}else {
		if(car_actFLAG.IF_TURN_ROUND == YES){
			Line_Draw( &chassis_1, "111", 2, 1, 8, 4, 1514, 588, 1495, 629 );
			Line_Draw( &chassis_2, "112", 2, 1, 8, 4, 1476, 588, 1495, 629 );
			Line_Draw( &chassis_3, "113", 2, 1, 8, 5, 1495, 540, 1495, 630 );
			Line_Draw( &chassis_4, "114", 2, 1, 0, 4, 1542, 540, 1561, 581 );
			Line_Draw( &chassis_5, "115", 2, 1, 0, 4, 1542, 540, 1523, 581 );
			Line_Draw( &chassis_6, "116", 2, 1, 0, 4, 1542, 539, 1542, 630 );
		}else{
			Line_Draw( &chassis_1, "111", 2, 1, 0, 4, 1514, 588, 1495, 629 );
			Line_Draw( &chassis_2, "112", 2, 1, 0, 4, 1476, 588, 1495, 629 );
			Line_Draw( &chassis_3, "113", 2, 1, 0, 5, 1495, 540, 1495, 630 );
			Line_Draw( &chassis_4, "114", 2, 1, 8, 4, 1542, 540, 1561, 581 );
			Line_Draw( &chassis_5, "115", 2, 1, 8, 4, 1542, 540, 1523, 581 );
			Line_Draw( &chassis_6, "116", 2, 1, 8, 4, 1542, 539, 1542, 630 );
		}
	}
	
	UI_SendGraph( 7,chassis_1,chassis_2,chassis_3,chassis_4,chassis_5,chassis_6,chassis_6);
	osDelay (10);
	
}

//视觉UI，图层1
Graph_Data_t vision_1;
Graph_Data_t vision_2;
Graph_Data_t vision_3;
Graph_Data_t vision_4;

Graph_Data_t vision_5;

Graph_Data_t vision_6;
Graph_Data_t vision_7;

void UI_vision_add(void)
{
	Line_Draw( &vision_1, "121", 1, 1, 0, 5, 1600, 582, 1665, 631 );
	Line_Draw( &vision_2, "122", 1, 1, 0, 5, 1600, 583, 1665, 534 );
	Line_Draw( &vision_3, "123", 1, 1, 0, 5, 1725, 582, 1664, 631 );
	Line_Draw( &vision_4, "124", 1, 1, 0, 5, 1725, 583, 1664, 534 );
	
	Rectangle_Draw(&vision_5,"125",1, 2, 8, 3, 1638, 558, 1690, 610 );
	
	Line_Draw( &vision_6, "126", 1, 0, 8, 5, 1640, 586, 1688, 586 );//横
	Line_Draw( &vision_7, "127", 1, 0, 8, 5, 1665, 560, 1665, 608 );//竖	
	
	UI_SendGraph( 7,vision_1,vision_2,vision_3,vision_4,vision_5,vision_6,vision_7);
	osDelay (10);
	
}

void UI_vision_update(void)
{
	if(chassis_motor[FL].motor_measure.ecd==0)  Line_Draw( &vision_1, "121", 1, 1, 8, 5, 1600, 582, 1665, 631 );
	else  Line_Draw( &vision_1, "121", 2, 1, 0, 5, 1600, 582, 1665, 631 );
	
	if(chassis_motor[FR].motor_measure.ecd==0)  Line_Draw( &vision_2, "122", 1, 1, 8, 5, 1600, 583, 1665, 534 );
	else  Line_Draw( &vision_2, "122", 2, 1, 0, 5, 1600, 583, 1665, 534 );
	
	if(chassis_motor[BL].motor_measure.ecd==0)  Line_Draw( &vision_3, "123", 1, 1, 8, 5, 1725, 582, 1664, 631 );
	else  Line_Draw( &vision_3, "123", 2, 1, 0, 5, 1725, 582, 1664, 631 );
	
	if(chassis_motor[BR].motor_measure.ecd==0)  Line_Draw( &vision_4, "124", 1, 1, 8, 5, 1725, 583, 1664, 534 );
	else  Line_Draw( &vision_4, "124", 2, 1, 0, 5, 1725, 583, 1664, 534 );
	
	
	if(mode.vision_switch==start)  Rectangle_Draw(&vision_5,"125",2, 2, 7, 3, 1638, 558, 1690, 610 );
	else Rectangle_Draw(&vision_5,"125",2, 2, 8, 3, 1638, 558, 1690, 610 );
	
	if(mode.vision==armour){
		Line_Draw( &vision_6, "126", 2, 0, 8, 5, 1640, 586, 1688, 586 );//横
		Line_Draw( &vision_7, "127", 2, 0, 8, 5, 1665, 560, 1665, 608 );//竖	
	}else if(mode.vision==fan_min){
		Line_Draw( &vision_6, "126", 2, 0, 0, 5, 1640, 586, 1688, 586 );//横
		Line_Draw( &vision_7, "127", 2, 0, 8, 5, 1665, 560, 1665, 608 );//竖	
	}else if(mode.vision==fan_max){
		Line_Draw( &vision_6, "126", 2, 0, 0, 5, 1640, 586, 1688, 586 );//横
		Line_Draw( &vision_7, "127", 2, 0, 0, 5, 1665, 560, 1665, 608 );//竖	
	}
	
	UI_SendGraph( 7,vision_1,vision_2,vision_3,vision_4,vision_5,vision_6,vision_7);
	osDelay (10);
}

//发射UI，图层1
Graph_Data_t shoot_1;
Graph_Data_t shoot_2;
Graph_Data_t shoot_3;
Graph_Data_t shoot_4;
Graph_Data_t shoot_5;

void UI_shoot_add(void)
{
	Line_Draw( &shoot_1, "131", 1, 1, 8, 5, 1480, 462, 1578, 462 );//上
	Line_Draw( &shoot_2, "132", 1, 1, 8, 5, 1480, 392, 1578, 392 );//下
	
	Line_Draw( &shoot_3, "133", 1, 1, 8, 4, 1530, 461, 1530, 392 );//中
	
	Line_Draw( &shoot_4, "134", 1, 1, 8, 4, 1529, 461, 1480, 392 );//左
	Line_Draw( &shoot_5, "135", 1, 1, 8, 4, 1530, 461, 1579, 392 );//右
	
	UI_SendGraph( 5,shoot_1,shoot_2,shoot_3,shoot_4,shoot_5);
	osDelay (7);
}

void UI_shoot_update(void)
{
	if(mode.tunnel_flag==up)
		Line_Draw( &shoot_1, "131", 2, 1, 8, 5, 1480, 462, 1578, 462 );//上--平头模式
	else 
		Line_Draw( &shoot_1, "131", 2, 1, 0, 5, 1480, 462, 1578, 462 );//上--平头模式
	
	//卡弹
	if(tire_retreat_current>200)
		Line_Draw( &shoot_2, "132", 2, 1, 8, 5, 1480, 392, 1578, 392 );//下
	else
		Line_Draw( &shoot_2, "132", 2, 1, 0, 5, 1480, 392, 1578, 392 );//下
	
	if(mode.pill==rollback)
		Line_Draw( &shoot_3, "133", 2, 1, 7, 4, 1530, 461, 1530, 392 );//中
	else if(rc_ctrl.keyboard.flag_V==1)
		Line_Draw( &shoot_3, "133", 2, 1, 0, 4, 1530, 461, 1530, 392 );//中
	else 
		Line_Draw( &shoot_3, "133", 2, 1, 8, 4, 1530, 461, 1530, 392 );//中
	
	if(shoot_motor[LEFT].motor_measure.speed_rpm>6000)
		Line_Draw( &shoot_4, "134", 2, 1, 0, 4, 1529, 461, 1480, 392 );//左
	else 
		Line_Draw( &shoot_4, "134", 2, 1, 8, 4, 1529, 461, 1480, 392 );//左
	
	if(-shoot_motor[RIGHT].motor_measure.speed_rpm>6000)
		Line_Draw( &shoot_5, "135", 2, 1, 0, 4, 1530, 461, 1579, 392 );//右
	else
		Line_Draw( &shoot_5, "135", 2, 1, 8, 4, 1530, 461, 1579, 392 );//右
	
	UI_SendGraph( 5,shoot_1,shoot_2,shoot_3,shoot_4,shoot_5);
	osDelay (7);
}

//电容UI，图层1
Graph_Data_t supercap_1;
Graph_Data_t supercap_2;
Graph_Data_t supercap_3;
Graph_Data_t supercap_4;

void UI_supercap_add(void)
{
	Line_Draw( &supercap_1, "141", 1, 1, 8, 5, 1618, 437, 1652, 486 );
	Line_Draw( &supercap_2, "142", 1, 1, 8, 5, 1641, 378, 1680, 438 );
	Line_Draw( &supercap_3, "143", 1, 1, 8, 5, 1619, 436, 1679, 436 );
	
	Line_Draw( &supercap_4, "144", 1, 2, 8, 5, 1684, 380, 1609, 486 );//划线
	
	UI_SendGraph( 5,supercap_1,supercap_2,supercap_3,supercap_4,supercap_4);
	osDelay (7);
}

void UI_supercap_update(void)
{
	if(SuperCAP.Mode_C==0&&SuperCAP.C_Vol>=7.0f){
		Line_Draw( &supercap_1, "141", 2, 1, 0, 5, 1618, 437, 1652, 486 );
		Line_Draw( &supercap_2, "142", 2, 1, 0, 5, 1641, 378, 1680, 438 );
		Line_Draw( &supercap_3, "143", 2, 1, 0, 5, 1619, 436, 1679, 436 );
	}else{
		Line_Draw( &supercap_1, "141", 2, 1, 8, 5, 1618, 437, 1652, 486 );
		Line_Draw( &supercap_2, "142", 2, 1, 8, 5, 1641, 378, 1680, 438 );
		Line_Draw( &supercap_3, "143", 2, 1, 8, 5, 1619, 436, 1679, 436 );	
	}
	
	if(rc_ctrl.keyboard.key_Shift==0&&rc_ctrl.keyboard.key_F==0)
		Line_Draw( &supercap_4, "144", 2, 2, 8, 5, 1684, 380, 1609, 486 );//划线
	else
		Line_Draw( &supercap_4, "144", 2, 2, 0, 5, 1684, 380, 1609, 486 );//划线
	
	UI_SendGraph( 5,supercap_1,supercap_2,supercap_3,supercap_4,supercap_4);
	osDelay (7);
}

//剩余弹丸UI层，图层1
FloInt_Data_t bullet_1;
FloInt_Data_t bullet_2;
FloInt_Data_t bullet_3;
FloInt_Data_t bullet_4;

void UI_bullet_add(void)
{
	Int32_Draw(&bullet_1, "151",1,1,7,25,3,1296,80,0);
	Int32_Draw(&bullet_2, "152",1,1,7,25,3,1321,80,0);
	Int32_Draw(&bullet_3, "153",1,1,7,25,3,1346,80,0);
	Int32_Draw(&bullet_4, "154",1,1,7,25,3,1371,80,0);
	
	UI_SendGraph( 5,bullet_1,bullet_2,bullet_3,bullet_4,bullet_4);
	osDelay (7);
	
}

int32_t integer,integer_lost;
int32_t gw,sw,bw,qw;
void UI_bullet_update(void)
{
	if(integer_lost!=integer){
		integer=Report_Shoot_NUM();
		qw=integer/1000;
		bw=integer%1000/100;
		sw=integer%100/10;
		gw=integer%10;
		
		Int32_Draw(&bullet_1, "151",2,1,7,25,3,1296,80,qw);
		Int32_Draw(&bullet_2, "152",2,1,7,25,3,1321,80,bw);
		Int32_Draw(&bullet_3, "153",2,1,7,25,3,1346,80,sw);
		Int32_Draw(&bullet_4, "154",2,1,7,25,3,1371,80,gw);
		
		UI_SendGraph( 5,bullet_1,bullet_2,bullet_3,bullet_4,bullet_4);
		osDelay (7);
	}
	integer_lost=integer;
}


//弹道落点
Graph_Data_t target_1;//3m弹道框
Graph_Data_t target_2;
Graph_Data_t target_3;
Graph_Data_t target_4;

Graph_Data_t target_5;//1m弹道框
Graph_Data_t target_6;
Graph_Data_t target_7;
Graph_Data_t target_8;
void UI_target_add(void)
{
	
	//3m线-小步兵
//	Line_Draw( &target_1, "161", 1, 2, 1, 2, 972, 500, 972, 465 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
//	Line_Draw( &target_2, "162", 1, 2, 1, 2, 936, 500, 936, 465 );
//	Line_Draw( &target_3, "163", 1, 2, 1, 2, 936, 500, 972, 500 );//3m
//	Line_Draw( &target_4, "164", 1, 2, 1, 2, 936, 465, 972, 465 );//3m
	
	//3m线-全向
	Line_Draw( &target_1, "161", 1, 2, 1, 2, 1005, 470, 1005, 440 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
	Line_Draw( &target_2, "162", 1, 2, 1, 2, 965, 470, 965, 440 );
	Line_Draw( &target_3, "163", 1, 2, 1, 2, 965, 470, 1005, 470 );//1m
	Line_Draw( &target_4, "164", 1, 2, 1, 2, 965, 440, 1005, 440 );
	
	//1m线-小步兵
//	Line_Draw( &target_5, "165", 1, 2, 1, 2, 1025, 515, 1025, 375 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
//	Line_Draw( &target_6, "166", 1, 2, 1, 2, 855, 515, 855, 375 );
//	Line_Draw( &target_7, "167", 1, 2, 1, 2, 855, 515, 1025, 515 );//1m
//	Line_Draw( &target_8, "168", 1, 2, 1, 2, 855, 375, 1025, 375 );//1m
	
	//1m线-全向
	Line_Draw( &target_5, "165", 1, 2, 1, 2, 1035, 495, 1035, 387 );//操作1(添加), 图层2, 颜色1(黄色), 线宽2
	Line_Draw( &target_6, "166", 1, 2, 1, 2, 915, 495, 915, 387 );
	Line_Draw( &target_7, "167", 1, 2, 1, 2, 915, 495, 1035, 495 );//1m
	Line_Draw( &target_8, "168", 1, 2, 1, 2, 915, 387, 1035, 387 );//1m
	
	UI_SendGraph( 7,target_1,target_2,target_3,target_4,target_5,target_6,target_7);
	osDelay (10);
	UI_SendGraph( 1,target_8);
	osDelay (3);
	
}

//电容电压显示
FloInt_Data_t SC_Vol;
float C_Vol_Last;
void UI_Cap_Voltage_add(void)
{
	Float_Draw(&SC_Vol, "171", 1, 6, 6, 40, 2, 3, 200, 700, SuperCAP.C_Vol);//电容电压//图层6 字号40 线宽3 颜色6(青色
	UI_SendGraph( 1,SC_Vol);
	osDelay (3);
}

void UI_Cap_Voltage_update(void)
{
	if((SuperCAP.C_Vol-C_Vol_Last)<=0.2f || (SuperCAP.C_Vol-C_Vol_Last)>=-0.2f){
		Float_Draw(&SC_Vol, "171", 2, 6, 6, 40, 2, 3, 200, 700, SuperCAP.C_Vol);//修改
		UI_SendGraph( 1,SC_Vol);
		osDelay (3);
	}
	C_Vol_Last = SuperCAP.C_Vol;
}


//pitch角度
FloInt_Data_t Pitch_Angle_1;
double Pitch_last;
void UI_Pitch_add(void)
{
	Float_Draw(&Pitch_Angle_1, "181", 1, 7, 3, 15, 1, 3, 1050, 540, -INS.Pitch);//PITCH角度//图层7 字号15 小数位数1 线宽3 颜色3(橙色)
	UI_SendGraph( 1,Pitch_Angle_1);
	osDelay (3);
}



void UI_Pitch_update(void)
{
	if((-INS.Roll-Pitch_last)<=0.1 || (-INS.Roll-Pitch_last)>=-0.1){
		if(mode.shoot ==close_s)
			Float_Draw(&Pitch_Angle_1, "181", 2, 7, 6, 15, 1, 3, 1050, 540, -INS.Roll);//有变化则修改,青色
		else Float_Draw(&Pitch_Angle_1, "181", 2, 7, 5, 15, 1, 3, 1050, 540, -INS.Roll);//有变化则修改,粉色
	}
	UI_SendGraph( 1,Pitch_Angle_1);
	osDelay (3);
	
	Pitch_last = -INS.Roll;
}


/**
 * @brief 特殊运动模式显示
 * @note  Special ACT
 * @param 
 */
Graph_Data_t direction_1;//云台朝向
Graph_Data_t direction_2;//边框圆
Graph_Data_t direction_3;//灯条1/4圆
//以（1350，230）为圆心

void UI_direction_add(void)
{
		Line_Draw(&direction_1, "911", 1, 1, 6, 6, 570, 250, 570, 290 );	//操作1 添加，图层2，颜色0主色，线宽4
		Circle_Draw(&direction_2, "912", 1, 1, 0, 2, 570, 230, 35);			//操作1 添加，图层1，颜色2绿色，线宽2，半径35
		Arc_Draw(&direction_3, "913", 1, 2, 6, 6, 135, 225, 570, 230, 35, 35 );	//操作1 添加，图层1，颜色0主色，线宽2，半径35
	
		UI_SendGraph(5,direction_1, direction_2,direction_3,direction_3,direction_3 );
		osDelay (7);
}

void UI_direction_update(void)
{
	int angle_1;
	int angle_2;
	double  ref;

	ref=yaw_motor.Angle+SPECIAL_ACT_FRONT_ECD;
	if(ref<0) ref+=360;
	if(ref>360) ref-=360;
		if(ref>=0&&ref<=360){// 0<=ref<=180 时
		angle_1 = (int)ref;
		angle_2 = (int)angle_1+90;
		Arc_Draw(&direction_3, "913", 2, 2, 6, 7, angle_1, angle_2, 570, 230, 35, 35 );	//操作2 更改，图层1，颜色0主色，线宽6，半径35
	}
		
	UI_SendGraph(1,direction_3 );
	osDelay (3);
}


//剩余能量
FloInt_Data_t energy_1;

void UI_energy_add(void)
{
	Int32_Draw(&energy_1, "191",1,1,7,25,3,530,136,0);
	UI_SendGraph(1,energy_1 );
	osDelay (3);
}

void UI_energy_update(void)
{

	int32_t energy,energy_lost;
	energy=Report_Remaining_Energy();
	if(energy!=energy_lost){
		Int32_Draw(&energy_1, "191",2,1,0,25,3,530,136,energy);	
		UI_SendGraph(1,energy_1 );
		osDelay (3);
	}
	
	energy_lost=energy;
}






/**
 * @brief 电容能量显示
 * @note  display SuperCap voltage
 * @param 
 */
Graph_Data_t SC_Outline_Arc_1;
Graph_Data_t SC_Outline_Arc_2;
Graph_Data_t SC_Outline_Line_1;
Graph_Data_t SC_Outline_Line_2;
Graph_Data_t SC_Vol_Arc;



void UI_Cap_add(void)
{
	Arc_Draw(&SC_Outline_Arc_1, "711", 1, 6, 1, 1, 45, 135, 960, 540, 301, 301);//操作1 创建，图层6，颜色1黄色，线宽1，起始角度，终点角度，圆心（960，540）,xy半径
	Arc_Draw(&SC_Outline_Arc_2, "712", 1, 6, 1, 1, 45, 135, 960, 540, 295, 295);//操作1 创建，图层6，颜色1黄色，线宽1，起始角度，终点角度，圆心（960，540）,xy半径
	Line_Draw(&SC_Outline_Line_1, "713", 1, 6, 1, 1, 1168, (1080-331), 1173, (1080-326) );//操作1 创建，图层6，颜色1黄色，线宽1，
	Line_Draw(&SC_Outline_Line_2, "714", 1, 6, 1, 1, 1168, (1080-747), 1173, (1080-753) );//操作1 创建，图层6，颜色1黄色，线宽1，
	Arc_Draw(&SC_Vol_Arc, "715", 1, 6, 5, 5, 45, 135, 960, 540, 298, 298);//操作1 创建，图层6，颜色5粉色，线宽5，起始角度，终点角度，圆心（960，540）,xy半径
	
	UI_SendGraph(5,SC_Outline_Arc_1,SC_Outline_Arc_2,SC_Outline_Line_2,SC_Vol_Arc);
	osDelay (7);
}
void UI_Cap_update(void)
{
	float CAP_Vol_Angle;
	CAP_Vol_Angle = 135.0f - SuperCAP.C_Vol*SuperCAP.C_Vol*0.17f;//0.5f*7.9f/2090.0f=0.00189f-----0.00189f*90.0f=0.17f  //容值为7.9f，2090为总能量
	if(CAP_Vol_Angle>=134)
		CAP_Vol_Angle = 134;//等于135时ui会变成一个整圆，防止这种情况
	if(SuperCAP.C_Vol>=16)
		Arc_Draw(&SC_Vol_Arc, "715", 2, 6, 6, 5, CAP_Vol_Angle, 135, 960, 540, 298, 298);//操作2 更新，图层6，颜色2绿色，线宽5，起始角度，终点角度，圆心（960，540）,xy半径
	if(SuperCAP.C_Vol<16)
		Arc_Draw(&SC_Vol_Arc, "715", 2, 6, 5, 5, CAP_Vol_Angle, 135, 960, 540, 298, 298);//操作2 更新，图层6，颜色5粉色，线宽5，起始角度，终点角度，圆心（960，540）,xy半径
	
	UI_SendGraph(1,SC_Vol_Arc);
	osDelay (3);
}
