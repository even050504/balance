#include "main.h"
#include "bsp_pid.h"
#include "CAN_receive.h"
#include "controller.h"
#include "vision_task.h"
#include "chassis_task.h"
#include "chassis_control_power.h" 
//控制函数
void chassis_power_control(void)
{
	fp32 chassis_max_power = robot_status.chassis_power_limit;//0.0f;
	float initial_give_power[4]; // initial power from PID calculationPID 计算的初始功率
	float initial_total_power = 0; //计算的总工具
	fp32 scaled_give_power[4];//缩放初始功率

	fp32 toque_coefficient =2.7921e-6f; 				// (20/16384)*(0.3)*(1/13.733)/9.55				//1.99688994e-6f; // (20/16384)*(0.3)*(187/3591)/9.55   //力矩电流系数(Ct)=Kt*20/16384
	fp32 a = 1.23e-07;						 // k1
	fp32 k2 = 1.453e-07;					 // k2
	fp32 constant = 4.081f;
	
	for (uint8_t i = 0; i < 4; i++) // 先得到所有的初始电机功率和电机总功率first get all the initial motor power and total motor power
	{
		initial_give_power[i] = speed[i].output * toque_coefficient * motor[i].speed_rpm+
								k2 * motor[i].speed_rpm * motor[i].speed_rpm +
								a * speed[i].output * speed[i].output + constant;

		if (initial_give_power[i] < 0) // 不包括负功率（暂时性）negative power not included (transitory)
			continue;
		initial_total_power += initial_give_power[i];
	}


	if (initial_total_power > chassis_max_power) // 判断是否大于最大功率determine if larger than max power
	{
		fp32 power_scale = chassis_max_power / initial_total_power;  //缩放系数
		for (uint8_t i = 0; i < 4; i++)
		{
			scaled_give_power[i] = initial_give_power[i] * power_scale; // 获得可扩展的功率get scaled power
			
			if (scaled_give_power[i] < 0)
			{
				continue;
			}

			fp32 b = toque_coefficient * motor[i].speed_rpm;
			fp32 c = k2 * motor[i].speed_rpm * motor[i].speed_rpm - scaled_give_power[i] + constant;

			if (speed[i].output > 0) // 根据原始力矩的方向选择计算公式Selection of the calculation formula according to the direction of the original moment
			{
				fp32 temp = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);
				if (temp > 16000)
				{
					speed[i].output = 16000;
				}
				else
					speed[i].output = temp;
			}
			else
			{
				fp32 temp = (-b - sqrt(b * b - 4 * a * c)) / (2 * a);
				if (temp < -16000)
				{
					speed[i].output = -16000;
				}
				else
					speed[i].output = temp;
			}
		}
	}
}

