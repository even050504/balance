#ifndef BSP_PID_H
#define BSP_PID_H

typedef struct _pid_struct_t
{
	float kp;
	float ki;
	float kd;
	float i_max;
	float out_max;
	
	float ref;          
	float fdb;
	float err[2];
   
  float set;
	float get;
	
	float iband;
	
	float p_out;
	float i_out;
	float d_out;
	float output;
}pid_struct_t;

	typedef struct 
{
    /* data */
    float disturb;       //????
    float last_disturb;  //????
    float pre_disturb;   //????
    float alpha;         //a
    float belta;         //b
    float output;
    float outmax;
}feedforward_control_t;
void feedforward_control_init(feedforward_control_t *str, float alpha, float belta, float outmax);
float feedforward_control_calc(feedforward_control_t *str, float disturb);
enum
{
   LAST = 0,
	 NOW = 1,
};

void pid_init(pid_struct_t *pid,
	            float kp,
              float ki,
	            float kd,
              float iband,
              float i_max,
              float out_max);
							
float pid_calc(pid_struct_t *pid, float get, float set);

/**************************************************************************************************************************************************************/

							
typedef struct _pid_add_struct_t
{
	float kp;
	float ki;
	float kd;
	float i_max;
	float out_max;
	
	float ref;          
	float fdb;
	float err[3];
   
  float set;
	float get;
	
	float iband;
	
	float p_out;
	float i_out;
	float d_out;
	float output;
}pid_add_struct_t;


void pid_add_init(pid_add_struct_t *pid,
	              float kp,
                float ki,
	              float kd,
                float iband,
                float i_max,
                float out_max);
							
float pid_add_calc(pid_add_struct_t *pid, float get, float set);	


/*********************************************************************************************************************************************************/
	typedef struct 
{
    /* data */
    float disturb;       //????
    float last_disturb;  //????
    float pre_disturb;   //????
    float alpha;         //a
    float belta;         //b
    float output;
    float outmax;
}vision_feedforward_control_t;
void vision_feedforward_control_init(vision_feedforward_control_t *str, float alpha, float belta, float outmax);
float vision_feedforward_control_calc(vision_feedforward_control_t *str, float disturb);
void abs_limit(float *a, float ABS_MAX);


#endif
