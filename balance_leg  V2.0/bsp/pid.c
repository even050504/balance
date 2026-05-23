#include "pid.h"
#include "main.h"
#include "CAN_receive.h"
#include "string.h"
#include "math.h"

void pid_init(pid_struct_t *pid,
	              float kp,
                float ki,
	              float kd,
                float iband,
                float i_max,
                float out_max)
{ 
	pid->kp      = kp;
	pid->ki      = ki;
	pid->kd      = kd;
	pid->i_max   = i_max;
	pid->out_max = out_max;
	pid->iband   = iband;
}

static void abs_limit(float *a, float ABS_MAX)
{
	if(*a > ABS_MAX)
		*a = ABS_MAX;
	if(*a < -ABS_MAX)
    *a = -ABS_MAX;
}

float pid_calc(pid_struct_t *pid, float get, float set)
{
  pid->get = get;
	pid->set = set;
  
	pid->err[NOW] = set - get;
	pid->p_out = pid->kp * pid->err[NOW];
	pid->i_out += pid->ki * pid->err[NOW];
	pid->d_out = pid->kd * (pid->err[NOW] - pid->err[LAST]);
	
	abs_limit(&(pid->i_out) , pid->i_max);
	pid->output = pid->p_out + pid->i_out + pid->d_out;
	abs_limit(&(pid->output) , pid->out_max);
	
	pid->err[LAST] = pid->err[NOW];
	
	return pid->output;
}

#define LimitMax(input , max)       \
    {                               \
		    if(input > max)             \
				 {                          \
				   input = max;             \
				 }                          \
				else if (input < -max)      \
				 {                          \
					input = -max;             \
				 }                          \
		}

		
		
		
		
		
		
		
				
		
		
void pid_add_init(pid_add_struct_t *pid,
	              float kp,
                float ki,
	              float kd,
                float iband,
                float i_max,
                float out_max)
{ 
	pid->kp      = kp;
	pid->ki      = ki;
	pid->kd      = kd;
	pid->i_max   = i_max;
	pid->out_max = out_max;
	pid->iband   = iband;
}


float pid_add_calc(pid_add_struct_t *pid, float get, float set)
{
  pid->get = get;
	pid->set = set;
  
	pid->err[0] = set - get;
	pid->p_out = pid->kp * (pid->err[0] -pid->err[1]);
	pid->i_out += pid->ki * pid->err[0];
	pid->d_out = pid->kd * (pid->err[0] - 2*pid->err[1] + pid->err[2]);
	
	abs_limit(&(pid->i_out) , pid->i_max);
	pid->output = pid->p_out + pid->i_out + pid->d_out;
	abs_limit(&(pid->output) , pid->out_max);
	
	pid->err[2] = pid->err[1];
	pid->err[1] = pid->err[0];

	
	return pid->output;
}


void feedforward_control_init(feedforward_control_t *str, float alpha, float belta, float outmax)
{
    memset(str, 0, sizeof(feedforward_control_t));
    str->alpha = alpha;
    str->belta = belta;
		str->outmax = outmax;
}



float feedforward_control_calc(feedforward_control_t *str, float disturb)
{
    str->disturb = disturb;
    str->output = str->alpha * (str->disturb - str->last_disturb) +
                  str->belta * (str->disturb - 2 * str->last_disturb + str->pre_disturb);
    LimitMax(str->output, str->outmax);
    str->pre_disturb = str->last_disturb;
    str->last_disturb = str->disturb;
    return str->output; 
}









