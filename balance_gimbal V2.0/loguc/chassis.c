#include "main.h"
#include "stdlib.h"
#include "stdio.h"
#include "chassis.h"
#include "mode.h"
#include "head.h"
#include "signal.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "referee.h"
#include "controller.h"
#include "config.h"







pid_struct_t buffer_pid;
pid_struct_t chassis_follow_pid;
pid_struct_t chassis_sp_pid[4];
chassis_move_t chassis_move;
CAR_ACT_FLAG_t car_actFLAG;
feedforward_control_t chassis_ff;//前馈
Power_Limit_t Power_Limit;

	float V1,V2,V3,V4=0;
	float Vx2,Vy2=0;
	double crd=0;
	double p=3.1415926/180;
	fp32 speed_rate = 0.0f;
	fp32 fast_rate = 0.0f;
	float last_in=0;
	float SPEED_KP;//按键速度参数
	int asa=0;
	int direction_top=0;
	int direction=0;

	void chassis_init(void);
	void Chassis_control(void);
	void Chassis_Assign(void);
	void Chassis_count(void);
	void Acceleration_Limiter(void);
	int16_t Limit_Add_Speed(int16_t cur_speed, int16_t speed_ref);
	void chassis_current_calc(void);
	float forwardfeed(float in);
	void chassis_pc_tar(void);
	void Special_ACT_Control_KEY(void);
	void Chassis_Power_Limit(void);
	void chassis_power_control(void);
	void Chassis_Power_Limit_Addition(void);
	
void Chassis(void const * argument)
{
  /* USER CODE BEGIN DiPan */
	chassis_init();
  /* Infinite loop */
  for(;;)
  {
	  Special_ACT_Control_KEY();
	  Chassis_control();
	  Chassis_Assign();
	  Chassis_count();
	  chassis_current_calc();
//	  Chassis_Power_Limit_Addition();
	  Chassis_Power_Limit();
	  
	osDelay(1);
  }
  /* USER CODE END DiPan */
}



/*底盘pid初始化*/
void chassis_init(void)
{
	chassis_move.move_sen = 0;
	chassis_move.Vx = 0;
	chassis_move.Vy = 0;
	chassis_move.Vz = 0;
	chassis_move.wheel_speed[FR] = 0;
	chassis_move.wheel_speed[FL] = 0;
	chassis_move.wheel_speed[BR] = 0;
	chassis_move.wheel_speed[BL] = 0;
	pid_init(&chassis_sp_pid[FR],PID_CHASSIS_FR_KP,PID_CHASSIS_FR_KI,PID_CHASSIS_FR_KD,PID_CHASSIS_FR_IMAX,PID_CHASSIS_FR_MAX);
	pid_init(&chassis_sp_pid[FL],PID_CHASSIS_FL_KP,PID_CHASSIS_FL_KI,PID_CHASSIS_FL_KD,PID_CHASSIS_FL_IMAX,PID_CHASSIS_FL_MAX);
	pid_init(&chassis_sp_pid[BR],PID_CHASSIS_BR_KP,PID_CHASSIS_BR_KI,PID_CHASSIS_BR_KD,PID_CHASSIS_BR_IMAX,PID_CHASSIS_BR_MAX);
	pid_init(&chassis_sp_pid[BL],PID_CHASSIS_BL_KP,PID_CHASSIS_BL_KI,PID_CHASSIS_BL_KD,PID_CHASSIS_BL_IMAX,PID_CHASSIS_BL_MAX);
	pid_init(&buffer_pid,PID_CHASSIS_BUFFER_KP,PID_CHASSIS_BUFFER_KI,PID_CHASSIS_BUFFER_KD,PID_CHASSIS_BUFFER_IMAX,PID_CHASSIS_BUFFER_MAX);
	pid_init(&chassis_follow_pid,PID_CHASSIS_FOLLOW_KP,PID_CHASSIS_FOLLOW_KI,PID_CHASSIS_FOLLOW_KD,PID_CHASSIS_FOLLOW_IMAX,PID_CHASSIS_FOLLOW_MAX);
	feedforward_control_init(&chassis_ff,CHASSIS_FOLLOW_ALPHA,CHASSIS_FOLLOW_BELTA,CHASSIS_FOLLOW_OUTMAX);
}

/*底盘控制*/
void Chassis_control(void)
{
		if(mode.controls==controller)
		{
			Vx2=rc_ctrl.rc.ch1*5;
			Vy2=rc_ctrl.rc.ch0*5;
		}else if(mode.controls==keyboart){
			chassis_pc_tar();
		}
	if (car_actFLAG.IF_TURN_ROUND == NO){
		crd = (float)(yaw_motor.motor_measure.ecd - SPECIAL_ACT_FRONT_ECD) / 8191 * 2 *3.1415926f;
	}else if (car_actFLAG.IF_TURN_ROUND == YES){
		crd = (float)(yaw_motor.motor_measure.ecd - SPECIAL_ACT_BACK_ECD) / 8191 * 2 *3.1415926f;
	}
}

/*底盘赋值*/
int aadd=-300;
void Chassis_Assign(void)
{
	if(mode.chassis==invariant) {
		chassis_move.Vz=0;
		direction_top=0;
	}
	if(mode.chassis==top) {
		if(direction_top==0) direction_top=1;
		else if(direction_top==2) direction_top=3;
#ifndef JUDGE_TETS
/*裁判系统数据不存在*/
		chassis_move.Vz=500;
		
/*裁判系统数据存在*/
#else 
			
		if(robot_status.chassis_power_limit==45){
			chassis_move.Vz=2400-aadd;
		}else if(robot_status.chassis_power_limit==50){
			chassis_move.Vz=2600-aadd;
		}else if(robot_status.chassis_power_limit==55){
			chassis_move.Vz=2800-aadd;
		}else if(robot_status.chassis_power_limit==60){
			chassis_move.Vz=3000-aadd;
		}else if(robot_status.chassis_power_limit==65){
			chassis_move.Vz=3200-aadd;
		}else if(robot_status.chassis_power_limit==70){
			chassis_move.Vz=3400-aadd;
		}else if(robot_status.chassis_power_limit==75){
			chassis_move.Vz=3600-aadd;
		}else if(robot_status.chassis_power_limit==80){
			chassis_move.Vz=3800-aadd;
		}else if(robot_status.chassis_power_limit==85){
			chassis_move.Vz=4000-aadd;
		}else if(robot_status.chassis_power_limit==90){
			chassis_move.Vz=4200-aadd;
		}else if(robot_status.chassis_power_limit==95){
			chassis_move.Vz=4400-aadd;
		}else if(robot_status.chassis_power_limit==100){
			chassis_move.Vz=4600-aadd;
		}else if(robot_status.chassis_power_limit==120){
			chassis_move.Vz=4600-aadd;
		}else {
			chassis_move.Vz=4600-aadd;
		}
#endif
		
		if(rc_ctrl.keyboard.key_Shift == 1){
			chassis_move.Vz*=1.2f;
		}
		if(mode.controls==controller&&direction_top==3) chassis_move.Vz=-chassis_move.Vz;
		
	}
	if(mode.chassis==follow ){
		chassis_move.Vz=pid_calc(&chassis_follow_pid, car_actFLAG.yaw_diff, 0)- feedforward_control_calc(&chassis_ff,Gimbal.Yaw_tar);
		
		if(direction_top==1) direction_top=2;
		else if(direction_top==3) direction_top=0;
	}
	
	
//全向轮底盘	
//	double crda=0;
//	double crdb=0;
//	double crdc=0;
//	crda = (3.1415926f/3 + crd); 
//	crdb = (3.1415926f/3 - crd); 
//	crdc = (crda - crdb)*0.5f;//c = (0 + ang_motion)*angle_to_radian;
	
//	V1=-Vx2*crdc-Vy2*crdc+chassis_move.Vz;//br
//	V2=-Vx2*crdb+Vy2*crdb+chassis_move.Vz;//fr
//	V4=Vx2*crda+Vy2*crda+chassis_move.Vz;//fl
//	V3=Vx2*crdb-Vy2*crdb+chassis_move.Vz;//bl
	
//麦轮底盘
	chassis_move.Vx=(Vx2*cos(crd)+Vy2*sin(crd));
	chassis_move.Vy=(Vy2*cos(crd)-Vx2*sin(crd));

	V1=-chassis_move.Vx-chassis_move.Vy+chassis_move.Vz;//br
	V2=-chassis_move.Vx+chassis_move.Vy+chassis_move.Vz;//fr
	V4=chassis_move.Vx+chassis_move.Vy+chassis_move.Vz;//fl
	V3=chassis_move.Vx-chassis_move.Vy+chassis_move.Vz;//bl
}  

/*底盘pid计算*/

void Chassis_count(void)
{
	chassis_motor[FR].motor_tar.set_current=V2;//V1;
	//chassis_motor[FR].motor_measure.speed_rpm;
	chassis_motor[FL].motor_tar.set_current=V4;//V2;
	//chassis_motor[FL].motor_measure.speed_rpm;
	chassis_motor[BR].motor_tar.set_current=V1;//V3;
	//chassis_motor[BR].motor_measure.speed_rpm;
	chassis_motor[BL].motor_tar.set_current=V3;//V4;
	//chassis_motor[BL].motor_measure.speed_rpm;
	if(mode.chassis==invariant){
		chassis_motor[FR].motor_tar.set_current =chassis_motor[FR].motor_measure.speed_rpm;
		chassis_motor[FL].motor_tar.set_current =chassis_motor[FL].motor_measure.speed_rpm;
		chassis_motor[BR].motor_tar.set_current =chassis_motor[BR].motor_measure.speed_rpm;
		chassis_motor[BL].motor_tar.set_current =chassis_motor[BL].motor_measure.speed_rpm;	
	}
	
}





//功率限制
Power_Limit_t Power_Limit;
void Chassis_Power_Limit(void)
{
	asa++;
//	Power_Limit.Max_PowerBuffer = CONST__MAX_POWERBUFFER;//最大缓冲能量、飞坡成功后为250J
//	
//	Power_Limit.Real_PowerBuffer = power_heat_data.buffer_energy ;//当前缓冲能量值
	
	Power_Limit.Max_PowerBuffer = CONST__MAX_POWERBUFFER;//最大缓冲能量、飞坡成功后为250J
	
	Power_Limit.Real_PowerBuffer = (SuperCAP.C_Vol-4)*3.53f ;//当前缓冲能量值
	
	if( Power_Limit.Real_PowerBuffer >= Power_Limit.Max_PowerBuffer )	//忽略了飞坡
		Power_Limit.Real_PowerBuffer = Power_Limit.Max_PowerBuffer;
	
	Power_Limit.Limit_k = Power_Limit.Real_PowerBuffer / Power_Limit.Max_PowerBuffer;
	
	if( Power_Limit.Real_PowerBuffer < CONST__POWERBUFFER_Urgent)//缓冲能量低于18J
		Power_Limit.Limit_k = pow(Power_Limit.Limit_k,2.25);
	else
		Power_Limit.Limit_k = pow(Power_Limit.Limit_k,2.2); // Power_Limit.Limit_k * Power_Limit.Limit_k * Power_Limit.Limit_k;
	
	if( Power_Limit.Real_PowerBuffer < Power_Limit.Max_PowerBuffer )
		Power_Limit.CHAS_LimitOutput = Power_Limit.Limit_k * CONST__CHASSIS_TOTAL_OUTPUT_MAX;
	else
		Power_Limit.CHAS_LimitOutput = CONST__CHASSIS_TOTAL_OUTPUT_MAX;
	
	Power_Limit.CHAS_TotalOutput = abs(chassis_motor[FR].motor_tar.sp_tar)+
                                   abs(chassis_motor[FL].motor_tar.sp_tar)+
								   abs(chassis_motor[BR].motor_tar.sp_tar)+
                                   abs(chassis_motor[BL].motor_tar.sp_tar);
	
	if( Power_Limit.CHAS_TotalOutput >= Power_Limit.CHAS_LimitOutput )
	{
		chassis_motor[FR].motor_tar.sp_tar = (int16_t)(chassis_motor[FR].motor_tar.sp_tar / Power_Limit.CHAS_TotalOutput * Power_Limit.CHAS_LimitOutput);
		chassis_motor[FL].motor_tar.sp_tar = (int16_t)(chassis_motor[FL].motor_tar.sp_tar / Power_Limit.CHAS_TotalOutput * Power_Limit.CHAS_LimitOutput);
		chassis_motor[BR].motor_tar.sp_tar = (int16_t)(chassis_motor[BR].motor_tar.sp_tar / Power_Limit.CHAS_TotalOutput * Power_Limit.CHAS_LimitOutput);
		chassis_motor[BL].motor_tar.sp_tar = (int16_t)(chassis_motor[BL].motor_tar.sp_tar / Power_Limit.CHAS_TotalOutput * Power_Limit.CHAS_LimitOutput);
	}
	
}


/*底盘电机电流计算*/

void chassis_current_calc(void)
{
	pid_calc(&chassis_sp_pid[FR],chassis_motor[FR].motor_measure.speed_rpm,chassis_motor[FR].motor_tar.set_current);
	pid_calc(&chassis_sp_pid[FL],chassis_motor[FL].motor_measure.speed_rpm,chassis_motor[FL].motor_tar.set_current);
	pid_calc(&chassis_sp_pid[BR],chassis_motor[BR].motor_measure.speed_rpm,chassis_motor[BR].motor_tar.set_current);
	pid_calc(&chassis_sp_pid[BL],chassis_motor[BL].motor_measure.speed_rpm,chassis_motor[BL].motor_tar.set_current);
//	chassis_power_control();
	chassis_motor[FR].motor_tar.sp_tar = chassis_sp_pid[FR].output;
	chassis_motor[FL].motor_tar.sp_tar = chassis_sp_pid[FL].output;
	chassis_motor[BR].motor_tar.sp_tar = chassis_sp_pid[BR].output;
	chassis_motor[BL].motor_tar.sp_tar = chassis_sp_pid[BL].output;
//	if(car_actFLAG.Resolve_FOLLOW_Alowd==0){
//		chassis_motor[FR].motor_tar.sp_tar = pid_calc(&chassis_sp_pid[FR],chassis_motor[FR].motor_measure.speed_rpm,0.0);
//		chassis_motor[FL].motor_tar.sp_tar = pid_calc(&chassis_sp_pid[FL],chassis_motor[FL].motor_measure.speed_rpm,0.0);
//		chassis_motor[BR].motor_tar.sp_tar = pid_calc(&chassis_sp_pid[BR],chassis_motor[BR].motor_measure.speed_rpm,0.0);
//		chassis_motor[BL].motor_tar.sp_tar = pid_calc(&chassis_sp_pid[BL],chassis_motor[BL].motor_measure.speed_rpm,0.0);
//	}
}




//void Printf_Task(void const * argument)
//{

//	for(;;)
//	{
//		//底盘
//		  printf("%f,%f\n",(float)chassis_motor[FR].motor_measure.speed_rpm,(float)chassis_motor[FR].motor_tar.set_current);
//		osDelay(5);
//	}
//}

/*加速度限制*/

float Limit_SpeedAdd;
int16_t Limit_Add_Speed(int16_t cur_speed, int16_t speed_ref)
{
	if(abs(cur_speed - speed_ref) >= Limit_SpeedAdd)
	{
		if(speed_ref!=0){
			if (cur_speed > speed_ref)
			{
				speed_ref = cur_speed - Limit_SpeedAdd;
			}
			if (cur_speed < speed_ref)
			{
				speed_ref = cur_speed + Limit_SpeedAdd;
			}
	}else if(speed_ref==0) speed_ref=0;
	}
	return speed_ref;
}







/**
 * @brief 键鼠控制底盘目标值设置
 * @param 
 */
float flag_w=0;
float key0,key1=0;
void chassis_pc_tar(void)
{
//	float key0,key1=0;
	//根据 shift 设置加速度限制及速度系数
	if( rc_ctrl.keyboard.key_Shift == 1 )//加速移动
	{
		Limit_SpeedAdd = SPEED_ADD_SHIFT;
		SPEED_KP = SHIFT_SPEED;
	}
	if(rc_ctrl.keyboard .key_F == 1)
	{
		Limit_SpeedAdd = SPEED_ADD_FLY;
		SPEED_KP = FLY_SPEED;
	}
	else if( rc_ctrl.keyboard.key_Shift == 0 && rc_ctrl.keyboard .key_F == 0)//普通速度移动
	{
		Limit_SpeedAdd = SPEED_ADD_NORMAL;
		switch(robot_status.chassis_power_limit)
		{
			case 45:
				SPEED_KP = SPEED_45W;
				break;
			case 50:
				SPEED_KP = SPEED_50W;
				break;
			case 55:
				SPEED_KP = SPEED_55W;
				break;
			case 60:
				SPEED_KP = SPEED_60W;
				break;
			case 65:
				SPEED_KP = SPEED_65W;
				break;
			case 70:
				SPEED_KP = SPEED_70W;
				break;
			case 75:
				SPEED_KP = SPEED_75W;
				break;
			case 80:
				SPEED_KP = SPEED_80W;
				break;
			case 85:
				SPEED_KP = SPEED_85W;
				break;
			case 90:
				SPEED_KP = SPEED_90W;
				break;
			case 95:
				SPEED_KP = SPEED_95W;
				break;
			case 100:
				SPEED_KP = SPEED_100W;
				break;
			case 120:
				SPEED_KP = SPEED_120W;
				break;
			default:
				SPEED_KP = SPEED_DEFAULT_W;
				break;
		}
	}
			
	//键盘输入，后面幅值给System.Sys_Ctrl.CH_0 System.Sys_Ctrl.CH_1
//	if(rc_ctrl.keyboard.key_W==1) flag_w+=0.01;
//	else{flag_w=0;}
//	if(flag_w >=1) flag_w=1;
	key1 = (rc_ctrl.keyboard.key_W-rc_ctrl.keyboard.key_S)*SPEED_KP;//前后
	key0 = (rc_ctrl.keyboard.key_D-rc_ctrl.keyboard.key_A)*SPEED_KP;//左右
		
	switch(mode.chassis)
	{
	  //停机模式
		case invariant:
		{
			Vx2 = 0;//前后
			Vy2 = 0;//左右
		}
		//底盘跟随模式
		case follow:
		{	
			if(car_actFLAG.IF_TURN_ROUND == NO)
			{	
				Vx2 = Limit_Add_Speed(Vx2, key1);//前后
				Vy2 = Limit_Add_Speed(Vy2, key0);//左右
			}
			else if(car_actFLAG.IF_TURN_ROUND == YES)
			{
				Vx2 = Limit_Add_Speed(Vx2, -key1);//前后
				Vy2 = Limit_Add_Speed(Vy2, -key0);//左右
			}
			
		}
		//小陀螺模式
		case top:
		{
			if(car_actFLAG.IF_TURN_ROUND == NO)
			{
				Vx2 = Limit_Add_Speed(Vx2, key1);//前后
				Vy2 = Limit_Add_Speed(Vy2, key0);//左右
			}
			else if(car_actFLAG.IF_TURN_ROUND == YES)
			{
				Vx2 = Limit_Add_Speed(Vx2, -key1);//前后
				Vy2 = Limit_Add_Speed(Vy2, -key0);//左右
			}
		}
		default:
				break;
	}
}

/* ------------------------------------- 特殊运动模式控制层 ------------------------------------- */
/**
 * @brief 特殊运动模式控制
 * @param 
 */
/**
 * @brief 获取底盘目前朝向相对于云台夹角，取-180到180
 * @param 电机由于是倒置的，云台摆正的时候angle为0，云台向左转为0-（-180），云台右转为0-180
 */
float angle;
float Resolve_GetOrientation(void)
{	
	float Angle;
	float Yaw_diff;
	
	//对编码器坐标系进行调整，调整后正云台朝正面Gimbal.yaw_diff为0
	if (yaw_motor.motor_measure.ecd <= SPECIAL_ACT_FRONT_ECD)	
	{
		Angle = (float)(SPECIAL_ACT_FRONT_ECD-yaw_motor.motor_measure.ecd)/8192.0f*360.0f;
	}
	else if (yaw_motor.motor_measure.ecd > SPECIAL_ACT_FRONT_ECD)
	{
		Angle = (float)(SPECIAL_ACT_FRONT_ECD+8192-yaw_motor.motor_measure.ecd)/8192.0f*360.0f;
	}
	angle = Angle;
	if (Angle>=180 && Angle<=360)	//yaw_diff计算
	{
		Angle = Angle-360.0f;
	}
	else if(Angle<180 && Angle>=0)
	{
		Angle = Angle;
	}
	
	
	if (Angle>=180 && Angle<=360)	//yaw_diff计算
	{
		Gimbal.yaw_diff = Angle-360.0f;
	}
	else if(Angle<180 && Angle>=0)
	{
		Gimbal.yaw_diff = Angle;
	}
	
	Angle = -Angle;
	//根据特殊模式对 Yaw_diff 进行处理 获得 System.yaw_diff，，，，System.yaw_diff用于底盘跟随
	if(car_actFLAG.IF_TURN_ROUND==NO)//不掉头
		Yaw_diff = Angle;
	else if(car_actFLAG.IF_TURN_ROUND==YES)//掉头
	{
		if(Angle>=0)//0-180
		{
			Yaw_diff = Angle - 180.0f;
			
		}
		else if(Angle<0)//0-(-180)
		{
			Yaw_diff = 180.0f + Angle;
		}
	}
	return Yaw_diff;
}
 
//在进行掉头模式时要关闭底盘跟随的旋转速度,提升掉头的准确度，等待云台到达目标值（+180度）附近时再重新开启
bool IF_trurn_over;
void Special_ACT_Control_KEY(void)
{
	
//1.在键盘模式下进行切换
//	System.car_actFLAG.Last_IF_TURN_ROUND = System.car_actFLAG.IF_TURN_ROUND;

	if(mode.controls==keyboart && mode.chassis != invariant)
	{
		
		//2.根据按键指令切换
		if( rc_ctrl.keyboard.flag_Z )//按G掉头7
		{
			car_actFLAG.IF_TURN_ROUND = YES;
		}
		else 
		{
			car_actFLAG.IF_TURN_ROUND = NO;
		}
	}else if(mode.controls==controller&&car_actFLAG.IF_TURN_ROUND == YES){
		car_actFLAG.IF_TURN_ROUND = NO;
	}
	else//不满足条件则
	{
		if(car_actFLAG.IF_TURN_ROUND == YES)
		{
			rc_ctrl.keyboard.flag_Z = 1;
		}
		else 
		{
			rc_ctrl.keyboard.flag_Z = 0;
		}
	}
	
	//4.根据模式，将云台的夹角值转换为对应的yaw_diff值
	car_actFLAG.yaw_diff = Resolve_GetOrientation();
	
	//5.判断是否开启底盘跟随，切换中途将速度指令清零,底盘跟随模式下需进行判断来清零切换中途的指令
		//在gimbal.c中判断赋值
}




/********************************************************功率控制层***************************************************************/


float Klimit=1;
float Plimit=0;


double Chassis_pidout;

double Scaling1=0,Scaling2=0,Scaling3=0,Scaling4=0;
static double Scaling1,Scaling2,Scaling3,Scaling4;

	static uint16_t  Power_Max;
	static float Power,Power_Buffer;

 float Chassis_pidout_max;


void get_power_and_buffer(float *power, float *buffer,uint16_t *powmax)
{
    *power = power_heat_data.chassis_power;
    *buffer = (float)power_heat_data.buffer_energy;
	*powmax = robot_status.chassis_power_limit;
}


void Chassis_VAL_LIMIT(int z)
{
		VAL_LIMIT(chassis_motor[FR].motor_tar.sp_tar,-z,z);		
		VAL_LIMIT(chassis_motor[FR].motor_tar.sp_tar,-z,z);		
		VAL_LIMIT(chassis_motor[FR].motor_tar.sp_tar,-z,z);
		VAL_LIMIT(chassis_motor[FR].motor_tar.sp_tar,-z,z);	
}

void Chassis_Power_Limit_Addition(void)
{	
	
	get_power_and_buffer(&Power, &Power_Buffer, &Power_Max);

		Chassis_pidout_max=61536;//32768，40，960//15384*4=61536，单满载16384
	
	
	if(Power>960)	Chassis_VAL_LIMIT(4096);//5*4*24=960w*0.1-60*0.1=90j		//buff>=60-90>=-30j 至多扣40血
	else{
//	else if(Power_Buffer<=55){
		Chassis_pidout=(
						abs(chassis_motor[FR].motor_tar.set_current-chassis_motor[FR].motor_measure.speed_rpm)+
						abs(chassis_motor[FL].motor_tar.set_current-chassis_motor[FL].motor_measure.speed_rpm)+
						abs(chassis_motor[BR].motor_tar.set_current-chassis_motor[BR].motor_measure.speed_rpm)+
						abs(chassis_motor[BL].motor_tar.set_current-chassis_motor[BL].motor_measure.speed_rpm));
		/*期望偏滞后占比环，个体增益加速度*/
		Scaling1=(chassis_motor[FR].motor_tar.set_current-chassis_motor[FR].motor_measure.speed_rpm)/Chassis_pidout;	
		Scaling2=(chassis_motor[FL].motor_tar.set_current-chassis_motor[FL].motor_measure.speed_rpm)/Chassis_pidout;
		Scaling3=(chassis_motor[BR].motor_tar.set_current-chassis_motor[BR].motor_measure.speed_rpm)/Chassis_pidout;	
		Scaling4=(chassis_motor[BL].motor_tar.set_current-chassis_motor[BL].motor_measure.speed_rpm)/Chassis_pidout;
		
		/*功率满输出占比环，车总增益加速度*/
		Klimit=Chassis_pidout/1500;//375*4=1500//375m/s为电机结算数据
		VAL_LIMIT(Klimit,-1,1);

		/*缓冲能量占比环，总体约束*/
		if(Power_Buffer<50&&Power_Buffer>=40)	Plimit=0.9;//15
		else if(Power_Buffer<40&&Power_Buffer>=35)	Plimit=0.75;
		else if(Power_Buffer<35&&Power_Buffer>=30)	Plimit=0.5;
		else if(Power_Buffer<30&&Power_Buffer>=20)	Plimit=0.25;
		else if(Power_Buffer<20&&Power_Buffer>=10)	Plimit=0.125;
		else if(Power_Buffer<10&&Power_Buffer>=0)	Plimit=0.05;
		else if(Power_Buffer==60)					Plimit=1;
		chassis_motor[FR].motor_tar.sp_tar =Scaling1*Chassis_pidout_max*Klimit*Plimit;
		chassis_motor[FL].motor_tar.sp_tar=Scaling2*Chassis_pidout_max*Klimit*Plimit;
		chassis_motor[BR].motor_tar.sp_tar=Scaling3*Chassis_pidout_max*Klimit*Plimit;
		chassis_motor[BL].motor_tar.sp_tar=Scaling4*Chassis_pidout_max*Klimit*Plimit;/*同比缩放电流*/


		}	
}









//void chassis_pc_cpntrol(void)
//{
//	/*模式设置*/
//	if(communite_state_get() == STATE_NORMAL && rc_ctrl.rc.s_l != 2 && Report_IF_Chassis_work())//不在底盘锁定模式，且裁判系统底盘有供电
//	{
//		/*掉头控制*/
//		Special_ACT_Control_KEY();
//			
//		/*底盘总运动模式读取*/
//		if(car_actFLAG.LAST_action_mode == SYS_ACT_STAY)//上一次是停机模式,设置为底盘跟随模式
//		{
//			rc_ctrl.keyboard.key_Q = 0;//将flag_Q设置为0，即取消小陀螺
//		}
//		
//		switch (rc_ctrl.keyboard.key_Q)//没有视觉的话可以改成右键小陀螺
//		{
//			case 0://初始是底盘跟随
//			{
//				if(car_actFLAG.LAST_action_mode == SYS_ACT_SPIRAL)//如果是从陀螺模式切换到底盘跟随模式，需判断底盘转到与云台夹角较小时才停
//				{
//					if((car_actFLAG.yaw_diff)<=45.0f && (car_actFLAG.yaw_diff)>=0.0f)
//					{
//						System.action_mode = SYS_ACT_FOLLOW;
//					}
//					else 
//					{
//						System.action_mode = SYS_ACT_SPIRAL;
//					}
//				}
//				else
//				{
//					System.action_mode = SYS_ACT_FOLLOW;
//				}
//				break;
//			}
//			case 1:
//			{
//				System.action_mode = SYS_ACT_SPIRAL;
//				break;
//			}
//	  }
//  }
//	else 
//	{
//		System.action_mode = SYS_ACT_STAY;
//	}	
//	
//  chassis_pc_tar();
//}

