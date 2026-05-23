#include "chassis.h"
#include "referee.h"
#include "arm_math.h"
#include "ins_task.h"
#include "remote_control.h"
#include "bsp_pid.h"
#include "SuperCAP.h"
#include "CAN_receive.h"



uint8_t cap_state = 0;





//控制函数
void chassis_power_control(void)
{

	uint16_t max_power_limit = 40;
	fp32 chassis_max_power = 0;
	float input_power = 0;		 // input power from battery (referee system)来自电池的输入电源（裁判系统）
	float initial_give_power[4]; // initial power from PID calculationPID 计算的初始功率
	float initial_total_power = 0; //计算的总工具
	fp32 scaled_give_power[4];//缩放初始功率

//	fp32 chassis_power = 0.0f;
	fp32 chassis_power_buffer = 0.0f;//底盘功率缓存

	fp32 toque_coefficient = 1.99688994e-6f; // (20/16384)*(0.3)*(187/3591)/9.55
	fp32 a = 1.23e-07;						 // k1
	fp32 k2 = 1.453e-07;					 // k2
	fp32 constant = 4.081f;

//	chassis_power=power_heat_data.chassis_power;
	chassis_power_buffer=power_heat_data.buffer_energy;
	pid_calc(&buffer_pid, chassis_power_buffer, 30);
	max_power_limit=robot_status.chassis_power_limit;
	input_power = max_power_limit -buffer_pid.output; // Input power floating at maximum power输入功率在最大功率下浮动

	if (rc_ctrl.keyboard.flag_V==0)
	{
		cap_state = 0;
	}
	if (rc_ctrl.keyboard.flag_V==1)
	{
		cap_state = 1;
	}

	if (SuperCAP.C_Power > 5)
	{
		if (cap_state == 0)
		{
			chassis_max_power = input_power + 5; // 略大于最大功率，避免电容器一直充满，提高能量利用率Slightly greater than the maximum power, avoiding the capacitor being full all the time and improving energy utilization
		}
		else
		{
			chassis_max_power = input_power + 200;
		}
	}
	else
	{
		chassis_max_power = input_power;
	}

	for (uint8_t i = 0; i < 4; i++) // 先得到所有的初始电机功率和电机总功率first get all the initial motor power and total motor power
	{
		initial_give_power[i] = chassis_sp_pid[i].output * toque_coefficient * chassis_move.wheel_speed[i]+
								k2 * chassis_move.wheel_speed[i]*chassis_move.wheel_speed[i] +
								a * chassis_sp_pid[i].output * chassis_sp_pid[i].output + constant;

		if (initial_give_power < 0) // 不包括负功率（暂时性）negative power not included (transitory)
			continue;
		initial_total_power += initial_give_power[i];
	}

	if (initial_total_power > chassis_max_power) // 判断是否大于最大功率determine if larger than max power
	{
		fp32 power_scale = chassis_max_power / initial_total_power;
		for (uint8_t i = 0; i < 4; i++)
		{
			scaled_give_power[i] = initial_give_power[i] * power_scale; // 获得可扩展的功率get scaled power
			if (scaled_give_power[i] < 0)
			{
				continue;
			}

			fp32 b = toque_coefficient * chassis_move.wheel_speed[i];
			fp32 c = k2 * chassis_move.wheel_speed[i] * chassis_move.wheel_speed[i] - scaled_give_power[i] + constant;

			if (chassis_sp_pid[i].output > 0) // 根据原始力矩的方向选择计算公式Selection of the calculation formula according to the direction of the original moment
			{
				fp32 temp = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);
				if (temp > 16000)
				{
					chassis_sp_pid[i].output = 16000;
				}
				else
					chassis_sp_pid[i].output = temp;
			}
			else
			{
				fp32 temp = (-b - sqrt(b * b - 4 * a * c)) / (2 * a);
				if (temp < -16000)
				{
					chassis_sp_pid[i].output = -16000;
				}
				else
					chassis_sp_pid[i].output = temp;
			}
		}
	}
}
