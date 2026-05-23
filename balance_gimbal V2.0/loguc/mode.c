#include "main.h"
#include "mode.h"
#include "cmsis_os.h"
#include "CAN_transmit.h"
#include "referee.h"
#include "remote_control.h"
#include "freertos.h"
#include "signal.h"
#include "ins_task.h"
#include "CAN_receive.h"
#include "detect.h"
#include "Nautilus_Vision.h"
#include "pill.h"


mode_t mode = 
{
	.controls=controller,
	.chassis=invariant,
	.pill=stop,
	.ML_state=zero,
	.PL_state=zero,
	.vision=armour,
	.vision_switch=close,
	.shoot=close_s,
	.superelectric=DJI,
	.magazine=close_m,
};

//uint32_t REMOTE_Time;
uint32_t TOTAL_Time;
float flag_ML=0;
float flag_PL=0;
float flag_dd=0;
float pitch_4310=0;
float pitch_zero=0;
int shoot=0;


void Mode_Initialize(void);
void Mode_Source(void);
void Mode_controls(void);
void Mode_chassis(void);
void Mode_friction(void);
void Mode_Pellet(void);
void MOUSE_L(void);
void Pulley_L(void);
void Mode_protect(void);
void Mode_4310(void);
void Mode_vision_switch(void);
void Mode_vision(void);
void Mode_superelectric(void);
void Mode_flat(void);
void Mode_communication(void);
 

void Mode(void const * argument)
{
	
//	for(int i=0; i<20;i++)
//					{		
//						dm_motor_START(dm_pitch);
//					}
	Mode_Initialize();
  for(;;)
  {
	Mode_controls();
	Mode_friction();
	Mode_Pellet();
	Mode_chassis();
	communite_state_get();
	Mode_protect();
	Mode_vision_switch();
	Mode_vision();
	Mode_superelectric();
	Mode_flat();
	Mode_communication();
	if(mode.chassis==invariant) Mode_Initialize();

	  
    osDelay(10);
  }
 
}


/*模式初始化*/
void Mode_Initialize(void)
{
	mode.controls=controller;
	mode.chassis=invariant;
	mode.pill=stop;
	mode.ML_state=zero;
	mode.PL_state=zero;
	mode.vision=armour;
	mode.vision_switch=close;
	mode.shoot=close_s;
	mode.superelectric=DJI;
	mode.magazine=close_m;
	mode.tunnel_flag=up;
	gyro_time=0;
}



/*操作模式确定*/
void Mode_controls(void)
{
	 if(mode.controls==controller&&rc_ctrl.rc.wheel<-500) mode.controls=keyboart;
	else if(mode.controls==keyboart&&rc_ctrl.rc.wheel>500)  mode.controls=controller;
}

/*底盘模式确定*/
void Mode_chassis(void)
{
	if(rc_ctrl.rc.s_l!=2&&pitch_motor.ERR==0){
		pitch_zero=0;
		dm_motor_START(dm_pitch);
	}
		if(mode.controls==controller)
		{
			if(rc_ctrl.rc.s_l==1) mode.chassis=top;
			if(rc_ctrl.rc.s_l==3) {
				if(mode.chassis==invariant){
					mode.chassis=follow;
				}else{mode.chassis=follow;
					//pitch回零
					if(INS.Roll<-3) pitch_4310=INS.Roll+3;
					if(INS.Roll>3) pitch_4310=INS.Roll-3;
					if((INS.Roll>=-3&&INS.Roll<=3)&&INS.Roll!=0) pitch_4310=0;
					if(INS.Roll<1&&INS.Roll>-1) pitch_zero=1;
				}
			}
			if(rc_ctrl.rc.s_l==2) {
				if(mode.chassis!=invariant){
					#ifdef GIMBAL
					dm_motor_STOP(dm_pitch);
					#endif
					pitch_zero=0;
					mode.chassis=invariant;}
			};
		}else if(mode.controls==keyboart){
//			if(rc_ctrl.keyboard.key_CTRL==1&&mode.chassis==top) mode.chassis=t_f;
//			if(rc_ctrl.keyboard.key_CTRL==1&&mode.chassis==follow) mode.chassis=f_t;
//			if(rc_ctrl.keyboard.key_CTRL==0&&mode.chassis==t_f) mode.chassis=follow ;
//			if(rc_ctrl.keyboard.key_CTRL==0&&mode.chassis==f_t) mode.chassis=top;
			if(rc_ctrl.keyboard.key_CTRL==1) mode.chassis=top;
			if(rc_ctrl.keyboard.key_CTRL==0) mode.chassis=follow;
			if(rc_ctrl.rc.s_l==2) {
				if(mode.chassis!=invariant){
					#ifdef GIMBAL
					dm_motor_STOP(dm_pitch);
					#endif
					pitch_zero=0;
					mode.chassis=invariant;
				}
			}
		}
}

/*发射模式*/
void Mode_Pellet(void)
{
		if(mode.controls==controller)
		{	
			Pulley_L();
		
			if(mode.PL_state==zero) mode.pill=stop;
			if(mode.PL_state==once) mode.pill=odd;
			if(mode.PL_state==repeatedly) mode.pill=continuous;
			
		}else if(mode.controls==keyboart){
			
			if(rc_ctrl.keyboard.flag_B==0){
				MOUSE_L();
				if(mode.ML_state==zero) mode.pill=stop;
				if(mode.ML_state==once) mode.pill=odd;
				if(mode.ML_state==repeatedly) mode.pill=continuous;
			}else if(rc_ctrl.keyboard.flag_B==1){
				if(rc_ctrl.mouse.press_l==1) mode.pill=continuous;
				else mode.pill=stop;
			}
		}
		if(mode.shoot==start_s&&mode.vision_switch==start&&Rx_Vision_Message.Vision_Flag_Fire==YES)
	{
//		//mode.pill=continuous;
//		mode.pill=stop;
//		if(flag_turn1==0) {
//			mode.pill=odd;
//			flag_turn1=1;
//		}
	}
}

/*遥控器断电保护*/
void Mode_protect(void)
{
	 TOTAL_Time = HAL_GetTick();//记录总时间
	if(TOTAL_Time-REMOTE_Time>100&&flag_dd==1) 
	{
		mode.chassis=invariant;
		rc_ctrl.rc.s_l=2;
		flag_dd=0;
	}else if(TOTAL_Time-REMOTE_Time<10) flag_dd=1;
}


/*视觉模式切换*/
void Mode_vision(void)
{
		if(mode.controls==controller)
		{
			mode.vision=armour;
		}else if(mode.controls==keyboart){
			if(rc_ctrl.keyboard.key_E==1) mode.vision=fan_min;
			else if(rc_ctrl.keyboard.key_R==1) mode.vision=fan_max;
			else mode.vision=armour;
			
		}
}

/*视觉开关模式*/
void Mode_vision_switch(void)
{
	if(mode.controls==controller)
	{
		if(rc_ctrl.rc.s_r==1) mode.vision_switch=start;
		if(rc_ctrl.rc.s_r==3||rc_ctrl.rc.s_r==2) mode.vision_switch=close;
	}else if(mode.controls==keyboart){
		if(rc_ctrl.mouse.press_r==1) mode.vision_switch=start;
		if(rc_ctrl.mouse.press_r==0) mode.vision_switch=close;
		
	}
}

/*鼠标L状态检测*/
void MOUSE_L(void)
{
	if(rc_ctrl.mouse.press_l==1) flag_ML++;
	if(rc_ctrl.mouse.press_l==0) flag_ML=-1;
	if(flag_ML>20){
		mode.ML_state=repeatedly;
		if(flag_ML>30) flag_ML=30;
	}
	if(flag_ML<20){
		mode.ML_state=once;
		if(flag_ML<=0) {
			mode.ML_state=zero;
			flag_ML=0;
		}
	}
}

/*遥控器左滑轮状态检测*/
void Pulley_L(void)
{
	if(rc_ctrl.rc.wheel>400) flag_PL++;
	if(rc_ctrl.rc.wheel<50&&rc_ctrl.rc.wheel>=0) flag_PL=0;
	if(flag_PL>=40){
		mode.PL_state=repeatedly;
		if(flag_PL>40) flag_PL=40;
	}
	if(flag_PL<40){
		mode.PL_state=once;
		if(flag_PL<=0) {
			mode.PL_state=zero;
			flag_PL=0;
		}
	}
}


/*超电模式检测*/
void Mode_superelectric(void)
{
		if(mode.controls==controller)
		{
			mode.superelectric =DJI;

		}else if(mode.controls==keyboart){
			mode.superelectric =DJI;
//			if(rc_ctrl.keyboard.flag_CTRL==1&&mode.superelectric==DJI) mode.superelectric=D_S;
//			if(rc_ctrl.keyboard.flag_CTRL==1&&mode.superelectric==SUPERCU) mode.superelectric=S_D;
//			if(rc_ctrl.keyboard.flag_CTRL==0&&mode.superelectric==D_S) mode.superelectric=SUPERCU ;
//			if(rc_ctrl.keyboard.flag_CTRL==0&&mode.superelectric==S_D) mode.superelectric=DJI;
		}
}

/*摩擦轮模式*/
void Mode_friction(void)
{
	if(mode.controls==controller)
		{
			if(rc_ctrl.rc.s_r==1||rc_ctrl.rc.s_r==3) mode.shoot=start_s;
			if(rc_ctrl.rc.s_r==2) mode.shoot=close_s;
		}else if(mode.controls==keyboart){
			if(rc_ctrl.keyboard.key_Q==1&&mode.shoot==close_s) mode.shoot=c_s;
			if(rc_ctrl.keyboard.key_Q==1&&mode.shoot==start_s) mode.shoot=s_c;
			if(rc_ctrl.keyboard.key_Q==0&&mode.shoot==c_s) mode.shoot=start_s ;
			if(rc_ctrl.keyboard.key_Q==0&&mode.shoot==s_c) mode.shoot=close_s;
	}
}



/*平头检测*/
void Mode_flat(void)
{
	if(mode.controls==keyboart){
		if(rc_ctrl.keyboard.key_C==1){
			mode.tunnel_flag=down;
		}else if(rc_ctrl.keyboard.key_C==0){
			mode.tunnel_flag=up;
		}
	}
}

	


/**
 * @description: 通信状态检测
 * @return {*}
 */
communite_state_t communite_state_get(void)
{
	communite_state_t communite_state;

	if (true == toe_is_error(DBUS_TOE))
	{
		communite_state = STATE_ERROR;
	}
	else 
	{
		communite_state = STATE_NORMAL;
	}

	return communite_state;
}

void Mode_communication(void){
	if(communite_state_get() == STATE_ERROR) mode.chassis =invariant;
}






/*弹仓模式*/
//void Mode_magazine(void)
//{
//	if(mode.controls==controller)
//		{
//			if(rc_ctrl.rc.s_r==1||rc_ctrl.rc.s_r==3) 
//			{
//				mode.magazine=close_m;
//			}else if(rc_ctrl.rc.s_r==2) 
//			{
//				mode.magazine=start_m;
//				
//			}	
//		}else if(mode.controls==keyboart){
//			if(rc_ctrl.keyboard.flag_G==1&&mode.magazine==close_m) mode.magazine=c_s_m;
//			if(rc_ctrl.keyboard.flag_G==1&&mode.magazine==start_m) mode.magazine=s_c_m;
//			if(rc_ctrl.keyboard.flag_G==0&&mode.magazine==c_s_m) 	mode.magazine=start_m;
//			if(rc_ctrl.keyboard.flag_G==0&&mode.magazine==s_c_m) 	mode.magazine=close_m;			
//		}
//}
