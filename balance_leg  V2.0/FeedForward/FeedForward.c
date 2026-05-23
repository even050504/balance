/*
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2023-05-27 20:13:57
 * @LastEditors: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @LastEditTime: 2023-05-27 20:45:04
 * @FilePath: \MDK-ARMe:\RoboMaster\23 Project\Sentry\wsk-Sentry\Sentry\algorithm\FeedForward\FeedForward.c
 * @Description: 
 * 
 * Copyright (c) 2023 by ${git_name_email}, All Rights Reserved. 
 */
#include "FeedForward.h"

/**
 * @description: 前馈算法-初始化
 * @param {FeedForward_t} *FF
 * @param {float} Kv
 * @param {float} Ka
 * @param {float} Max_Out
 * @return {*}
 */
void FeedForward_Init(FeedForward_t *FF,float Kv,float Ka,float Max_Out)
{
    if (FF == NULL)
    {
        return ;
    }

    FF->Kv = Kv;
    FF->Ka = Ka;
    FF->Last_Disturbance = 0;
    FF->Max_Out = Max_Out;
}

/**
 * @description: 前馈算法-计算
 * @param {FeedForward_t} *FF
 * @param {float} dist
 * @return {*}
 */
float FeedForward_Cal(FeedForward_t *FF,float dist)
{
    if (FF == NULL)
    {
        return 0;
    }

    FF->Now_Disturbance = dist;
	float Out = FF->Now_Disturbance * FF->Kv + (FF->Now_Disturbance - FF->Last_Disturbance) * FF->Ka;

    if(Out < -FF->Max_Out)
        FF->Out = -FF->Max_Out;
	else if(Out > FF->Max_Out)
        FF->Out =  FF->Max_Out;
	else
		FF->Out = Out;
	
    FF->Last_Disturbance = FF->Now_Disturbance;
	
	return FF->Out;
}

