#ifndef _PILL_H
#define _PILL_H

#include "mode.h"
#include "pill.h"
#include "shoot.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "CAN_receive.h"
#include "bsp_pid.h"
#include "math.h"

/*单发一格的角度*/
#define SINGLE_ANGLE   32768

#define MOTOR_1RPS_SPEED     2160          //60*36一秒转一圈1RPM*60 *36(1：36减速比)= 1RPS
#define GRID_NUM    9    //格子数
#define MOTOR_1GPS_SPEED   (MOTOR_1RPS_SPEED/GRID_NUM)//一秒转一格GPS: Grid Per Second 

/*连发拨盘的转速*/
//#define CONTIN_FREQ_30  30  //机械结构不允许
#define CONTIN_FREQ_30  30
#define CONTIN_FREQ_25  25
#define CONTIN_FREQ_20  20
#define CONTIN_FREQ_15  15
#define CONTIN_FREQ_12  12
#define CONTIN_FREQ_10  10  //射频  （发/秒）
#define CONTIN_FREQ_07   7
#define CONTIN_FREQ_05   5
#define CONTIN_FREQ_04   4
#define CONTIN_FREQ_03   3
#define CONTIN_FREQ_02   2
#define CONTIN_FREQ_01   1
#define CONTIN_FREQ_00   0


typedef struct
{
	int cnt;//卡单时间累积
	int cmt;//回转时间累积
	int odd_float;
	int rotation;//键盘回转标志，0为正常，1为卡弹
	float turn;
	float turn_lost;
	float turn1;
	float turn1_lost;
	float turn2;
}Block_t;

extern Block_t Block;
extern 	float flag_retreat;//0为不卡弹，1为回转，2为禁止转动
extern	float tire_retreat;//卡弹时间累积
extern	float tire_retreat_current;//电流累积
extern float flag_retreat1;
extern double  turn1;
extern int flag_turn1;




#endif
