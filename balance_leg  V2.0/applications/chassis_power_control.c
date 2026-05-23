#include "chassis_task.h"
#include "referee.h"
#include "arm_math.h"
#include "ins_task.h"
#include "CAN_receive.h"
#include "chassis_power_control.h"
#include "config.h"
#include "mode_task.h"
#include "math.h"

#define CAP_C 7.56  //超级电容组的容值，能量/电压 e=1/2*c*v*v    


void powerlimit_control_xj(void);
Power_Limit_type powerlimit;
pid_struct_t buffer_pid;
                 
 PowerState_control_t PowerState_control=HalCAP;
//电机拟合参数定义
//Power_fit_factor_t Power_fit_factor=
//{
//	.k1=-0.614f,
//	.k2=-0.0029f,
//	.constant=-1.193f,
//};

Power_fit_factor_t Power_fit_factor=
{
	.k1[0]=3.0870e-07f,
	.k2[0]=2.4918e-07f,
	.constant[0]=0.74325f,
	
	.k1[1]=2.9022e-07f,
	.k2[1]=2.6756e-07f,
	.constant[1]=0.74325f,
};


//功率控制参数定义
Power_Limit_type powerlimit={
	.set_superpower=20.0f,//充电功率
	.No_limited_Power=230,	//没有限制时跑的功率（起步，加速度）
	.Min_capVol = 9.0f,		//V  最低电容保留能量
	.Midum_capVol = 15.0f,  //V 中间电容保留能量
	.Add_HalfCAP_Power = 35,			//W 被动电容多跑的功率
	.Min_remainEnergy = 30,	        //最低缓存能量
	.Midum_remainEnergy = 40,      //中间缓存能量
};

void chassis_power_control_xj(void)
{
	PowerState_up();
	cal_powerSet(&powerlimit,PowerState_control);
	powerlimit_control_xj();
}

void PowerState_up(void)
{
	if(mode.controls_state == keyboart&&(chassis.remote.rc_ctrl_key_shift == 1 || if_start() == 1)) 
		PowerState_control=FullCAP;
	else if(mode.controls_state == keyboart&&(chassis.remote.rc_ctrl_key_shift == 0))
		PowerState_control=HalCAP ;
	
	if((if_start() == 1 || chassis.remote.rc_ctrl_sr==3) && mode.controls_state == controller) 
		PowerState_control=FullCAP;
	else if(chassis.remote.rc_ctrl_sr!=3 && mode.controls_state == controller)
		PowerState_control=HalCAP ;
}

void cal_powerSet(Power_Limit_type *power_limit,PowerState_control_t PowerState_control) 
{
	power_limit->capEnergy=0.5*CAP_C*(SuperCAP.cap_v*SuperCAP.cap_v);                   //计算当前电容能量
	
	powerlimit.Min_capEnergy = 0.5*CAP_C*(powerlimit.Min_capVol*powerlimit.Min_capVol);	//计算最小电容能量
	
	powerlimit.Midum_capEnergy = 0.5*CAP_C*(powerlimit.Midum_capVol*powerlimit.Midum_capVol);	//计算中间电容能量
	
	powerlimit.referee_max_power=robot_status.chassis_power_limit;                      //裁判系统最大功率
	
	powerlimit.remainEnergy=power_heat_data.buffer_energy;                              //更新裁判系统剩余缓存能量
	// 根据当前功率选择目标功率
	if(PowerState_control == HalCAP )
	{
	  powerlimit.P_capEngry = power_limit->referee_max_power/(0.5*23.0*23.0*CAP_C - powerlimit.Midum_capEnergy) + 0.1;//如果电容控不到最低电压，也可以手调，差不多0.15左右
	  powerlimit.P_remainEngry = power_limit->referee_max_power/(60 - power_limit->Midum_remainEnergy);//缓冲能量保留系数，也可以手调，差不多1.8左右
	}
	else
	{
		powerlimit.P_capEngry = power_limit->referee_max_power/(0.5*23.0*23.0*CAP_C - powerlimit.Min_capEnergy) + 0.1;//如果电容控不到最低电压，也可以手调，差不多0.15左右
	  powerlimit.P_remainEngry = power_limit->referee_max_power/(60 - power_limit->Min_remainEnergy);//缓冲能量保留系数，也可以手调，差不多1.8左右
	}

	// 动态最大功率
	switch(PowerState_control){//电容模式
		case FullCAP:
#ifdef CAP	
			power_limit->set_power = power_limit->referee_max_power + 0.08f*(power_limit->capEnergy - power_limit->Min_capEnergy); //capEnergy-电容能量;Min_capEnergy-最小电容能量
#endif  
#ifdef BAT      
  		power_limit->set_power = power_limit->referee_max_power + 0.3f*(power_limit->remainEnergy - power_limit->Min_remainEnergy); //P_remainEngry-缓冲能量利用系数
#endif
			break;
		
		case HalCAP:
#ifdef CAP			
			power_limit->set_power = power_limit->referee_max_power + 0.08f*(power_limit->capEnergy - power_limit->Midum_capEnergy); 
#endif
#ifdef BAT
  		power_limit->set_power = power_limit->referee_max_power +	0.3f*(power_limit->remainEnergy - power_limit->Midum_remainEnergy);	//P_remainEngry-缓冲能量利用系数		
#endif
			break;
	}

	if(power_heat_data.buffer_energy <= 30 || (SuperCAP.cap_wrong_code == 1 || SuperCAP.cap_wrong_code == 2 || SuperCAP.cap_wrong_code == 3 || SuperCAP.cap_wrong_code == 4) || (chassis.remote.rc_ctrl_sl ==3 && chassis.remote.rc_ctrl_sr == 1 && mode.controls_state == keyboart))
	{
		power_limit->set_power = power_limit->referee_max_power - 5;
		chassis.chassis_flag.if_super_warning = 1;
	}
	else chassis.chassis_flag.if_super_warning = 0;
	
	if(power_limit->set_power <= 35.0f)
		power_limit->set_power = 35.0f;
	
}

//是否处于起步
bool if_start(void)
{
 	// 根据当前功率选择目标功率
//	if(powerlimit.remainEnergy >= 40.0f && powerlimit.referee_max_power>40 && fabs(chassis.chassis_v)<1.0f)    //剩余能量大于40J，相当于判断为起步，全功率跑
//	 return 1;
//	else
	 return 0;
}


	float initial_give_power[2]={0},aea1=0,aea2=0,aea3=0;   // 计算的初始功率
void powerlimit_control_xj(void)
{
	float chassis_max_power = 0;

	float toque_coefficient = 1.99688994e-6f; // (20/16384)*(0.3)*(187/3591)/9.55
  float toque_coefficient_1 = 0.00030063479f;//0.000150318830931f;
	chassis_max_power = powerlimit.set_power ;
	  powerlimit.Current_set[0] = motor[0].given_current;
	  powerlimit.Current_set[1] = motor[1].given_current;
		powerlimit.Speed_Now[0]=motor[0].speed_rpm;
		powerlimit.Speed_Now[1]=motor[1].speed_rpm;
	for(int i=0;i<2;i++){

		initial_give_power[i]=(1.99688994e-6f*powerlimit.Current_set[i]*powerlimit.Speed_Now[i]+Power_fit_factor.k1[i]*powerlimit.Speed_Now[i]*powerlimit.Speed_Now[i]+Power_fit_factor.k2[i]*powerlimit.Current_set[i]*powerlimit.Current_set[i]+Power_fit_factor.constant[i]);
		
		if (initial_give_power[i] < 0) // 不包括负功率（暂时性）negative power not included (transitory)
		{
			initial_give_power[i] = 0;
//		  continue;
		}
	}

	powerlimit.initial_total_power = initial_give_power[0] + initial_give_power[1];
	
  float T_Speed = (left_leg.T_wheel_speed + right_leg.T_wheel_speed)/2.0f;
	float T_Yaw  =  (left_leg.T_wheel_yaw - right_leg.T_wheel_yaw)/2.0f;
	float limit_T_Yaw =0;
	float constrain_k=T_Speed/T_Yaw;          //T_speed/T_yaw约束比例
	
	if (powerlimit.initial_total_power > chassis_max_power) // 判断是否大于最大功率determine if larger than max power
	{	
		float a = ( Power_fit_factor.k2[0]*((constrain_k+1)*(constrain_k+1)) + Power_fit_factor.k2[1]*((constrain_k-1)*(constrain_k-1)) )/(toque_coefficient_1*toque_coefficient_1);		
		float b = (toque_coefficient*toque_coefficient_1*((constrain_k+1)*powerlimit.Speed_Now[0] - (constrain_k-1)*powerlimit.Speed_Now[1])  
		         + 2*Power_fit_factor.k2[0]*(constrain_k+1)*left_leg.T_wheel_balance + 2*Power_fit_factor.k2[1]*(constrain_k-1)*right_leg.T_wheel_balance)/(toque_coefficient_1*toque_coefficient_1);
		float c = toque_coefficient/toque_coefficient_1*(powerlimit.Speed_Now[0]*left_leg.T_wheel_balance - powerlimit.Speed_Now[1]*right_leg.T_wheel_balance) 
		         + Power_fit_factor.k2[0]/(toque_coefficient_1*toque_coefficient_1)*(left_leg.T_wheel_balance*left_leg.T_wheel_balance) + Power_fit_factor.k2[1]/(toque_coefficient_1*toque_coefficient_1)*(right_leg.T_wheel_balance*right_leg.T_wheel_balance) 
		         + Power_fit_factor.k1[0]*(powerlimit.Speed_Now[0]*powerlimit.Speed_Now[0]) + Power_fit_factor.k1[1]*(powerlimit.Speed_Now[1]*powerlimit.Speed_Now[1]) + Power_fit_factor.constant[0]*2 -  chassis_max_power;                                 
		float temp = b*b - 4*a*c; //判断根的有无
		float x1=0,x2=0;
	
			if(temp > 0)   //有根
			{
				x1 = (-b + sqrt(temp))/(2*a);
				x2 = (-b - sqrt(temp))/(2*a);
				if(x1*T_Yaw >=0 || x2*T_Yaw >=0)
				{
				 if(x1*T_Yaw >= 0 && x2*T_Yaw >= 0) //x1和x2均同向，选取绝对值较大的那个
				 {
						if(fabs(x1) >= fabs(x2)) 
						{
							limit_T_Yaw = x1;
						}
						else
						{
							limit_T_Yaw = x2;
						}
					}
					else if(x1*T_Yaw >= 0)  //x2同向
					{
						limit_T_Yaw = x1;
					}
					else if(x2*T_Yaw >= 0) //x1同向
					{ 
						limit_T_Yaw = x2;
					}			
				}
				else if(x1*T_Yaw <0 && x2*T_Yaw <0)  //x1和x2均步不同向，则为0
				{
					limit_T_Yaw = 0; 
				}
			}
			else if(temp <=0)  //无根
			{
				x1 = (-b)/(2*a);  //选取实域中最接近的解
				if(x1*T_Yaw >= 0)  //同向取值
				{
					limit_T_Yaw = x1;
				}
				else               //不同向为0
					limit_T_Yaw = 0;
			}

	  powerlimit.T_Yaw_factor = limit_function((limit_T_Yaw/T_Yaw),0,1);
	  powerlimit.T_Speed_factor = limit_function((constrain_k*limit_T_Yaw/T_Speed),0,1);
  }
	else //实际功率小于限制功率
	{
		powerlimit.T_Yaw_factor =  1;
	  powerlimit.T_Speed_factor = 1;
	}
	
//	left_leg.T_wheel  = left_leg.T_wheel_yaw*powerlimit.T_Yaw_factor  + left_leg.T_wheel_speed*powerlimit.T_Speed_factor  + left_leg.T_wheel_balance; 
//	right_leg.T_wheel = right_leg.T_wheel_yaw*powerlimit.T_Yaw_factor + right_leg.T_wheel_speed*powerlimit.T_Speed_factor + right_leg.T_wheel_balance;
//	left_leg.T_hip    = left_leg.T_joint_yaw*powerlimit.T_Yaw_factor  + left_leg.T_joint_speed*powerlimit.T_Speed_factor  + left_leg.T_joint_balance;
//	right_leg.T_hip   = right_leg.T_joint_yaw*powerlimit.T_Yaw_factor + right_leg.T_joint_speed*powerlimit.T_Speed_factor + right_leg.T_joint_balance;
//	
//	left_leg.T_wheel  = 0; 
//	right_leg.T_wheel =0;
//	left_leg.T_hip    = 0;
//	right_leg.T_hip   = 0;
	

//	left_leg.T_wheel  = left_leg.T_wheel_yaw  + left_leg.T_wheel_speed  + left_leg.T_wheel_balance; 
//	right_leg.T_wheel = right_leg.T_wheel_yaw + right_leg.T_wheel_speed + right_leg.T_wheel_balance;
//	left_leg.T_hip    = left_leg.T_joint_yaw  + left_leg.T_joint_speed  + left_leg.T_joint_balance;
//	right_leg.T_hip   = right_leg.T_joint_yaw + right_leg.T_joint_speed + right_leg.T_joint_balance;


}



//void powerlimit_control_xj(void);
//Power_Limit_type powerlimit;
//pid_struct_t buffer_pid;
//                 
// PowerState_control_t PowerState_control=HalCAP;
////电机拟合参数定义
////Power_fit_factor_t Power_fit_factor=
////{
////	.k1=-0.614f,
////	.k2=-0.0029f,
////	.constant=-1.193f,
////};

//Power_fit_factor_t Power_fit_factor=
//{
//	.k1[0]=3.0870e-07f,
//	.k2[0]=2.4918e-07f,
//	.constant[0]=0.74325f,
//	
//	.k1[1]=2.9022e-07f,
//	.k2[1]=2.6756e-07f,
//	.constant[1]=0.74325f,
//};


////功率控制参数定义
//Power_Limit_type powerlimit={
//	.set_superpower=20.0f,//充电功率
//	.No_limited_Power=230,	//没有限制时跑的功率（起步，加速度）
//	.Min_capVol = 11.0f,		//V  最低电容保留能量
//	.Add_HalfCAP_Power = 35,			//W 被动电容多跑的功率
//	.Min_remainEnergy=30,	        //最低缓存能量
//};

//void chassis_power_control_xj(void)
//{
//	PowerState_up();
//	cal_powerSet(&powerlimit,PowerState_control);
//	powerlimit_control_xj();
//}

//void PowerState_up(void)
//{
//	if(mode.controls_state == keyboart&&(chassis.remote.rc_ctrl_key_shift==1||chassis.remote.rc_ctrl_key_e || if_start() == 1)) 
//		PowerState_control=FullCAP;
//	else if(mode.controls_state == keyboart&&(chassis.remote.rc_ctrl_key_shift==0&&chassis.remote.rc_ctrl_key_e==0))
//		PowerState_control=HalCAP ;
//	
//	if((if_start() == 1 || chassis.remote.rc_ctrl_sr==3) && mode.controls_state == controller) 
//		PowerState_control=FullCAP;
//	else if(chassis.remote.rc_ctrl_sr!=3 && mode.controls_state == controller)
//		PowerState_control=HalCAP ;
//}

//void cal_powerSet(Power_Limit_type *power_limit,PowerState_control_t PowerState_control) 
//{
//	power_limit->capEnergy=0.5*CAP_C*(SuperCAP.cap_v*SuperCAP.cap_v);                   //计算当前电容能量
//	
//	powerlimit.Min_capEnergy = 0.5*CAP_C*(powerlimit.Min_capVol*powerlimit.Min_capVol);	//计算最小电容能量
//	
//	powerlimit.referee_max_power=robot_status.chassis_power_limit;                      //裁判系统最大功率
//	
//	powerlimit.remainEnergy=power_heat_data.buffer_energy;                              //更新裁判系统剩余缓存能量
//	// 根据当前功率选择目标功率
//	powerlimit.P_capEngry = power_limit->referee_max_power/(0.5*23.0*23.0*CAP_C - powerlimit.Min_capEnergy) + 0.1;//如果电容控不到最低电压，也可以手调，差不多0.15左右
//	powerlimit.P_remainEngry = power_limit->referee_max_power/(60 - power_limit->Min_remainEnergy);//缓冲能量保留系数，也可以手调，差不多1.8左右
//	

//	// 动态最大功率
//	switch(PowerState_control){//电容模式
//		case FullCAP:
//#ifdef CAP
//		if (power_limit->capEnergy < power_limit->Min_capEnergy*1.2f){	//最小阈值之前都是恒功率		
//			power_limit->set_power = power_limit->referee_max_power + power_limit->P_capEngry*(power_limit->capEnergy - power_limit->Min_capEnergy); //capEnergy-电容能量;Min_capEnergy-最小电容能量
//			}else{
//			power_limit->set_power = power_limit->No_limited_Power;  //HalfCAP_Power 半电容功率
//		}
//#endif  
//#ifdef BAT      
//		if (power_limit->remainEnergy < power_limit->Min_remainEnergy*1.3f){	//最小阈值之前都是恒功率	//remainEnergy-裁判系统剩余能量;Min_remainEnergy-最小裁判系统剩余能量
//		power_limit->set_power = power_limit->referee_max_power + power_limit->P_remainEngry*(power_limit->remainEnergy - power_limit->Min_remainEnergy); //P_remainEngry-缓冲能量利用系数
//		}else{
//			power_limit->set_power = power_limit->referee_max_power + 60;	
//		}
//#endif
//			break;
//		
//		case HalCAP:
//#ifdef CAP			
//		if (power_limit->capEnergy < power_limit->Min_capEnergy*1.2f){	//最小阈值之前都是恒功率		
//			power_limit->set_power = power_limit->referee_max_power + power_limit->P_capEngry*(power_limit->capEnergy - power_limit->Min_capEnergy); 
//			}else{
//			power_limit->set_power = power_limit->referee_max_power + power_limit->Add_HalfCAP_Power;
//		}
//#endif
//#ifdef BAT
//			if (power_limit->remainEnergy < power_limit->Min_remainEnergy*1.2f){	//最小阈值之前都是恒功率		
//				power_limit->set_power = power_limit->referee_max_power +	power_limit->P_remainEngry*(power_limit->remainEnergy - power_limit->Min_remainEnergy);	//P_remainEngry-缓冲能量利用系数
//			}else{
//				power_limit->set_power = power_limit->HalfCAP_Power - 10;	
//			}			
//#endif
//			break;
//	}

//	if(power_limit->set_power <= 35.0f)
//		power_limit->set_power = 35.0f;
//}

////是否处于起步
//bool if_start(void)
//{
// 	// 根据当前功率选择目标功率
////	if(powerlimit.remainEnergy >= 40.0f && powerlimit.referee_max_power>40 && fabs(chassis.chassis_v)<1.0f)    //剩余能量大于40J，相当于判断为起步，全功率跑
////	 return 1;
////	else
//	 return 0;
//}


//	float initial_give_power[2]={0},aea1=0,aea2=0,aea3=0;   // 计算的初始功率
//void powerlimit_control_xj(void)
//{
//	float chassis_max_power = 0;

//	float toque_coefficient = 1.99688994e-6f; // (20/16384)*(0.3)*(187/3591)/9.55
//  float toque_coefficient_1 = 0.00030063479f;//0.000150318830931f;
//	chassis_max_power = powerlimit.set_power ;
//	  powerlimit.Current_set[0] = motor[0].given_current;
//	  powerlimit.Current_set[1] = motor[1].given_current;
//		powerlimit.Speed_Now[0]=motor[0].speed_rpm;
//		powerlimit.Speed_Now[1]=motor[1].speed_rpm;
//	for(int i=0;i<2;i++){

//		initial_give_power[i]=(1.99688994e-6f*powerlimit.Current_set[i]*powerlimit.Speed_Now[i]+Power_fit_factor.k1[i]*powerlimit.Speed_Now[i]*powerlimit.Speed_Now[i]+Power_fit_factor.k2[i]*powerlimit.Current_set[i]*powerlimit.Current_set[i]+Power_fit_factor.constant[i]);
//		
//		if (initial_give_power[i] < 0) // 不包括负功率（暂时性）negative power not included (transitory)
//		{
//			initial_give_power[i] = 0;
////		  continue;
//		}
//	}

//	powerlimit.initial_total_power = initial_give_power[0] + initial_give_power[1];
//	
//  float T_Speed = (left_leg.T_wheel_speed + right_leg.T_wheel_speed)/2.0f;
//	float T_Yaw  =  (left_leg.T_wheel_yaw - right_leg.T_wheel_yaw)/2.0f;
//	float limit_T_Yaw =0;
//	float constrain_k=T_Speed/T_Yaw;          //T_speed/T_yaw约束比例
//	
//	if (powerlimit.initial_total_power > chassis_max_power) // 判断是否大于最大功率determine if larger than max power
//	{	
//		float a = ( Power_fit_factor.k2[0]*((constrain_k+1)*(constrain_k+1)) + Power_fit_factor.k2[1]*((constrain_k-1)*(constrain_k-1)) )/(toque_coefficient_1*toque_coefficient_1);		
//		float b = (toque_coefficient*toque_coefficient_1*((constrain_k+1)*powerlimit.Speed_Now[0] - (constrain_k-1)*powerlimit.Speed_Now[1])  
//		         + 2*Power_fit_factor.k2[0]*(constrain_k+1)*left_leg.T_wheel_balance + 2*Power_fit_factor.k2[1]*(constrain_k-1)*right_leg.T_wheel_balance)/(toque_coefficient_1*toque_coefficient_1);
//		float c = toque_coefficient/toque_coefficient_1*(powerlimit.Speed_Now[0]*left_leg.T_wheel_balance - powerlimit.Speed_Now[1]*right_leg.T_wheel_balance) 
//		         + Power_fit_factor.k2[0]/(toque_coefficient_1*toque_coefficient_1)*(left_leg.T_wheel_balance*left_leg.T_wheel_balance) + Power_fit_factor.k2[1]/(toque_coefficient_1*toque_coefficient_1)*(right_leg.T_wheel_balance*right_leg.T_wheel_balance) 
//		         + Power_fit_factor.k1[0]*(powerlimit.Speed_Now[0]*powerlimit.Speed_Now[0]) + Power_fit_factor.k1[1]*(powerlimit.Speed_Now[1]*powerlimit.Speed_Now[1]) + Power_fit_factor.constant[0]*2 -  chassis_max_power;                                 
//		float temp = b*b - 4*a*c; //判断根的有无
//		float x1=0,x2=0;
//	
//			if(temp > 0)   //有根
//			{
//				x1 = (-b + sqrt(temp))/(2*a);
//				x2 = (-b - sqrt(temp))/(2*a);
//				if(x1*T_Yaw >=0 || x2*T_Yaw >=0)
//				{
//				 if(x1*T_Yaw >= 0 && x2*T_Yaw >= 0) //x1和x2均同向，选取绝对值较大的那个
//				 {
//						if(fabs(x1) >= fabs(x2)) 
//						{
//							limit_T_Yaw = x1;
//						}
//						else
//						{
//							limit_T_Yaw = x2;
//						}
//					}
//					else if(x1*T_Yaw >= 0)  //x2同向
//					{
//						limit_T_Yaw = x1;
//					}
//					else if(x2*T_Yaw >= 0) //x1同向
//					{ 
//						limit_T_Yaw = x2;
//					}			
//				}
//				else if(x1*T_Yaw <0 && x2*T_Yaw <0)  //x1和x2均步不同向，则为0
//				{
//					limit_T_Yaw = 0; 
//				}
//			}
//			else if(temp <=0)  //无根
//			{
//				x1 = (-b)/(2*a);  //选取实域中最接近的解
//				if(x1*T_Yaw >= 0)  //同向取值
//				{
//					limit_T_Yaw = x1;
//				}
//				else               //不同向为0
//					limit_T_Yaw = 0;
//			}

//	  powerlimit.T_Yaw_factor = limit_function((limit_T_Yaw/T_Yaw),0,1);
//	  powerlimit.T_Speed_factor = limit_function((constrain_k*limit_T_Yaw/T_Speed),0,1);
//  }
//	else //实际功率小于限制功率
//	{
//		powerlimit.T_Yaw_factor =  1;
//	  powerlimit.T_Speed_factor = 1;
//	}
//	
//	left_leg.T_wheel  = left_leg.T_wheel_yaw*powerlimit.T_Yaw_factor  + left_leg.T_wheel_speed*powerlimit.T_Speed_factor  + left_leg.T_wheel_balance; 
//	right_leg.T_wheel = right_leg.T_wheel_yaw*powerlimit.T_Yaw_factor + right_leg.T_wheel_speed*powerlimit.T_Speed_factor + right_leg.T_wheel_balance;
//	left_leg.T_hip    = left_leg.T_joint_yaw*powerlimit.T_Yaw_factor  + left_leg.T_joint_speed*powerlimit.T_Speed_factor  + left_leg.T_joint_balance;
//	right_leg.T_hip   = right_leg.T_joint_yaw*powerlimit.T_Yaw_factor + right_leg.T_joint_speed*powerlimit.T_Speed_factor + right_leg.T_joint_balance;
////	
////	left_leg.T_wheel  = 0; 
////	right_leg.T_wheel =0;
////	left_leg.T_hip    = 0;
////	right_leg.T_hip   = 0;
//	

////	left_leg.T_wheel  = left_leg.T_wheel_yaw  + left_leg.T_wheel_speed  + left_leg.T_wheel_balance; 
////	right_leg.T_wheel = right_leg.T_wheel_yaw + right_leg.T_wheel_speed + right_leg.T_wheel_balance;
////	left_leg.T_hip    = left_leg.T_joint_yaw  + left_leg.T_joint_speed  + left_leg.T_joint_balance;
////	right_leg.T_hip   = right_leg.T_joint_yaw + right_leg.T_joint_speed + right_leg.T_joint_balance;


//}
