#include "main.h"
#include "shoot.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "mode.h"
#include "signal.h"
#include "referee.h"
#include "bsp_pid.h"
#include "config.h"


 pid_struct_t pid_rubL;//摩擦轮
 pid_struct_t pid_rubR;

	float fix_num=0;
	float TEMP_fix_num=0;
	int shoot_ff=0;
	float lost_shoot_1=0;
	float lost_shoot_2=0;
	float lost_shoot_3=0;
	
	void Shoot_Initialize(void);
	void Friction_speedfix(void);
	void Shoot_ASSIGN(void);
	bool Report_IF_Fric3508_SetSpeed(void);
//	void Pellet_stir(void);
//	void STIR_ASSIGN(void);
//	void Pellet_rub(void);
//	void RUB_JUDGE(void);
//	void Pellet_recall(void);
//	void Location_Judgging(void);
//	void Location_Init(void);

int ppp=0;
void Shoot(void const * argument)
{

	Shoot_Initialize();
	
  for(;;)
  {
	  if(mode.shoot==start_s||(shoot_motor[0].motor_measure.speed_rpm!=0&&shoot_motor[1].motor_measure.speed_rpm!=0)){
		  shoot_ff=1;
	  }else{
			shoot_ff=0;
	  }
		Friction_speedfix();
		Shoot_ASSIGN();
	  ppp++;
	  
    osDelay(1);
  }

}
//射击初始化
void Shoot_Initialize(void)
{
	pid_init( &pid_rubL ,PID_SHOOT_KP, PID_SHOOT_KI, PID_SHOOT_KD, PID_SHOOT_IMAX, PID_SHOOT_MAX);   
	pid_init( &pid_rubR ,PID_SHOOT_KP, PID_SHOOT_KI, PID_SHOOT_KD, PID_SHOOT_IMAX, PID_SHOOT_MAX);  
}




//弹速调整
//uint8_t SpeedErr_cnt=0;
//void SpeedAdapt(float real_S , float min_S, float max_S,float *fix , float up_num , float down_num)
//{
//  if(real_S < min_S && real_S > 8)
//    SpeedErr_cnt++;
//  else if(real_S >= min_S && real_S <= max_S )SpeedErr_cnt = 0;
//  if(SpeedErr_cnt == 1)//射速偏低
//  {
//    SpeedErr_cnt = 0;
//    *fix += up_num;
//  }
//  if(real_S > max_S)//射速偏高
//    *fix -= down_num;
//}


//弹速调整（杂弹过滤）
int SpeedErr_cnt=0;
void SpeedAdapt(float real_S , float min_S, float max_S,float *fix , float up_num , float down_num)
{
	if(real_S!=0&&real_S!=lost_shoot_1) {
		lost_shoot_3=lost_shoot_2;
		lost_shoot_2=lost_shoot_1;
		lost_shoot_1=real_S;
	}
	if(lost_shoot_1<min_S&&lost_shoot_2<min_S&&lost_shoot_3<min_S&&lost_shoot_1>10&&lost_shoot_2>10&&lost_shoot_3>10){ SpeedErr_cnt++;}
	else if(lost_shoot_1>max_S&&lost_shoot_2>max_S&&lost_shoot_3>max_S) {SpeedErr_cnt--;}
	else {SpeedErr_cnt=0;}

  if(SpeedErr_cnt == 1)//射速偏低
  {
    SpeedErr_cnt = 0;
    *fix += up_num;
  }else if(SpeedErr_cnt == -1)//射速偏高
  {
	SpeedErr_cnt = 0;
    *fix -= down_num;
  }

	
}


/**
 * @brief 检查射速
 * @note  摩擦轮变速，动态调节转速
 */
void Temp_Fix_30S(void)
{
  float temp_scope = 35;//假设变化范围为35摄氏度
  float temp_low = 35;//初始温度设定为35摄氏度
  float res = 0;
  float temp_real;
  
  temp_real = ((float)shoot_motor[0].motor_measure.temperate + 
               (float)shoot_motor[1].motor_measure.temperate)/2;//平均温度
//  temp_real = (float)Shoot.Friction.moto_Fric[1].temp;

  if(temp_real >= temp_low)
    res = (temp_real - temp_low)/temp_scope * (-168);
  if(temp_real < temp_low)
    res = 0;
  if(temp_real > temp_low + temp_scope)
    res = -168;
  
  TEMP_fix_num = res;
}



uint32_t prev_Shoot_num = 0;
bool IF_SpeedUpdate = NO;
void Friction_speedfix(void)
{
  float realspeed = Report_RealShootSpeed();
  if(prev_Shoot_num != Report_Shoot_NUM())
  {
    //用打弹数量的更新来判断射速速度是否更新
    prev_Shoot_num = Report_Shoot_NUM();
    IF_SpeedUpdate = YES;
  }
	else 
	{
		IF_SpeedUpdate = NO;
  }
  if(IF_SpeedUpdate)
	{
		SpeedAdapt(realspeed , 27.7 , 28.3 , &fix_num , 15 ,15);
//        Temp_Fix_30S();//3508电机温度会影响射速，温度越高射速越大，越打越大，最后抬头都打不准，加上之后速度贼稳
    }
 }  
	




//射击赋值
float speed_set=0;
void Shoot_ASSIGN(void)
{
	
	speed_set = FRICTION_SPEED + fix_num + TEMP_fix_num;
	if(mode.shoot==start_s)	{
		shoot_motor[0].motor_tar.set_current = pid_calc(&pid_rubR,shoot_motor[0].motor_measure.speed_rpm ,-speed_set);
		shoot_motor[1].motor_tar.set_current = pid_calc(&pid_rubL,shoot_motor[1].motor_measure.speed_rpm ,speed_set);
	}else if(mode.shoot==close_s||mode.chassis ==invariant ){
		shoot_motor[0].motor_tar.set_current = pid_calc(&pid_rubR,shoot_motor[0].motor_measure.speed_rpm ,0 );
		shoot_motor[1].motor_tar.set_current = pid_calc(&pid_rubL,shoot_motor[1].motor_measure.speed_rpm ,0 );
	}
}


//反馈3508电机是否达到目标转速
bool Report_IF_Fric3508_SetSpeed(void)
{
  bool res = NO;
  if((shoot_motor[0].motor_measure.speed_rpm  < 100&& shoot_motor[1].motor_measure.speed_rpm  > -100)&& (shoot_motor[1].motor_measure.speed_rpm  < 100&&shoot_motor[1].motor_measure.speed_rpm  >-100))
  {
		res = NO;
	}
  else 
	{
		res = YES;
	}
  return res;
}











///**
// * @brief 弹仓盖总控
// * @note  由于是中到上跳变时开关，所以用一个总控控制开关 
// */
//void Clip_control(void)
//{
//	switch(Shoot.Clip.IF_CLIP_OPEN)
//	{
//		case YES:
//		{
//			HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
////	    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
//	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,345);//180度
////	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,250);//90度  ();
//		  break;
//		}
//		case NO: 
//		{
//			HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
////	    HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
//	  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,98);//180度
//	//	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,250);//90度  
//		  break;
//		}
//	}
//}
