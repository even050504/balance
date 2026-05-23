#include "main.h"
#include "CAN_transmit.h"
#include "CAN_receive.h"
#include "struct_typedef.h"

int mm=0, nn=0,kk=0;

set_ID_t can1_200 = {.hcan = &hfdcan1,
	                   .Tx_StdId = 0x200,};
set_ID_t can1_1FF = {.hcan = &hfdcan1,
	                   .Tx_StdId = 0x1FF,};	
set_ID_t can2_200 = {.hcan = &hfdcan2,
	                   .Tx_StdId = 0x200,};
set_ID_t can2_1FF = {.hcan = &hfdcan2,
	                   .Tx_StdId = 0x1FF,};
set_ID_t can3_200 = {.hcan = &hfdcan3,
	                   .Tx_StdId = 0x200,};
set_ID_t can3_1FF = {.hcan = &hfdcan3,
	                   .Tx_StdId = 0x1FF,};
									 
set_ID_t dm_left_joint4 = {.hcan = &hfdcan1,
	                   .Tx_StdId = 0x03};
set_ID_t dm_left_joint1 = {.hcan = &hfdcan1,
	                   .Tx_StdId = 0x01};

set_ID_t dm_right_joint4 = {.hcan = &hfdcan2,
	                   .Tx_StdId = 0x03};
set_ID_t dm_right_joint1 = {.hcan = &hfdcan2,
	                   .Tx_StdId = 0x01};
set_ID_t H7_to_C = {.hcan = &hfdcan3,
	                   .Tx_StdId = 0x321};								 

										 
/**
 * @description: CAN发送
 * @param {set_ID_t} set_ID
 * @param {int16_t} Motor_ID_1
 * @param {int16_t} Motor_ID_2
 * @param {int16_t} Motor_ID_3
 * @param {int16_t} Motor_ID_4
 * @return none
 */
int8_t aaa =0;
void set_motor_current(set_ID_t set_ID,int16_t Motor_ID_1,int16_t Motor_ID_2,int16_t Motor_ID_3,int16_t Motor_ID_4)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0]=(Motor_ID_1>>8)&0xff;
	tx_data[1]=(Motor_ID_1)&0xff;
	tx_data[2]=(Motor_ID_2>>8)&0xff;
	tx_data[3]=(Motor_ID_2)&0xff;
	tx_data[4]=(Motor_ID_3>>8)&0xff;
	tx_data[5]=(Motor_ID_3)&0xff;
	tx_data[6]=(Motor_ID_4>>8)&0xff;
	tx_data[7]=(Motor_ID_4)&0xff;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);

}

/*************************************** 4310电机发送 **************************************/
/**
 * @brief 转换函数 int-float
 * @note  需要先确定两个等比例转换的最大最小值
 */
int float_to_uint(float x, float x_min, float x_max, int bits){mm++;
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
    }
/**
 * @brief 转换函数 float-int
 * @note  需要先确定两个等比例转换的最大最小值
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits){nn++;
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
    }

/**
 * @brief 4310绝对位置解析
如下所示零点边左半圈逆时针旋转为0-180度
			  右半圈顺时针旋转为0-(-180)度
			0
	
	        +
	
		180    -180
 * @note  达妙科技电调,GM4310
 */
float Absolute_angle_Solve(float output_Position)
{
	float res;
	int n;
	res = (output_Position*57.29577f);
	n = res/180;//计算转过180度的个数
	if(n%2 == 0)//偶数圈，保留Position正负号
		res = res - n*180.0f;
	else{		//奇数圈，与Position正负号相反
		if(n>=0)
			res = res - (n+1)*180.0f;
		else res = res - (n-1)*180.0f;
	}
	return res;
}
	
/**
 * @brief MIT模式电机控制
 * @note  达妙科技电调,GM4310
 */
void dm_motor_Ctrl(set_ID_t set_ID, float _pos, float _vel, float _KP, float _KD, float _torq)
{
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	pos_tmp = float_to_uint(_pos, P_MIN, P_MAX, 16);
	vel_tmp = float_to_uint(_vel, V_MIN, V_MAX, 12);
	kp_tmp  = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
	tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);
	
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = (pos_tmp >> 8);
	tx_data[1] = pos_tmp;
	tx_data[2] = (vel_tmp >> 4);
	tx_data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	tx_data[4] = kp_tmp;
	tx_data[5] = (kd_tmp >> 4);
	tx_data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	tx_data[7] = tor_tmp;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
//	tx_header.BitRateSwitch = FDCAN_BRS_ON;
//	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
 HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	

/**
 * @brief 进入电机模式
 * @note  达妙科技电调,GM4310
 */
void dm_motor_START(set_ID_t set_ID)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFC;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	

/**
 * @brief 退出电机模式
 * @note  达妙科技电调,GM4310
 */
void dm_motor_STOP(set_ID_t set_ID)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFD;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}

/**
 * @brief 设置电机零点
 * @note  达妙科技电调,GM4310
 */
void dm_motor_SetZERO(set_ID_t set_ID)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFE;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	

/**
 * @brief 清除电机错误状态
 * @note  达妙科技电调,GM4310
 */
void dm_motor_ClearState(set_ID_t set_ID)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFB;
	  
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	


float Absolute_angle_Solve_1(float Position){
	float Angle=0;
	Angle=(float)Position*57.2958f;
	return Angle;
}

void get_dm4310_motor_measure(DM_motor_measure_t *ptr, uint8_t rx_data[])
 {kk++;
  ptr->ERR = (rx_data[0] >> 4);
	ptr->Position_int = (rx_data[1] << 8) | rx_data[2];
	ptr->Velocity_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
	ptr->Torque_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];
	ptr->Position = uint_to_float(ptr->Position_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
	ptr->Velocity = uint_to_float(ptr->Velocity_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
	ptr->Torque = uint_to_float(ptr->Torque_int, T_MIN, T_MAX, 12);
	ptr->Angle = ptr->Position_int;
	ptr->Angle = Absolute_angle_Solve_1(ptr->Position);
	 
 }
 
 /********************************************************************************麦塔智能通信***************************************************************************************/
// MT_7025_motor_measure_t *ptr, uint8_t rx_data[]
 
 void get_mt7025_motor_measure(MT_7025_motor_measure_t *ptr, uint8_t rx_data[])
 {
   ptr->temperature  = rx_data[1];
	 ptr->Torque_int   = rx_data[2] | (rx_data[3]<<8);
   ptr->Velocity_int = rx_data[4] | (rx_data[5]<<8);
	 ptr->Angle_int    = rx_data[6] | (rx_data[7]<<8);
	 
	 ptr->Torque =  (int)(ptr->Torque_int)*100; 
	 ptr->Angle = (int)(ptr->Angle_int);
	 ptr->Velocity = (int)(ptr->Velocity_int);
 }
 
 void get_mt7025_mode_motor_measure(MT_7025_motor_measure_t *ptr, uint8_t rx_data[])
 {
   ptr->mode = (int8_t)(rx_data[3]);
	 ptr->err_state = (int16_t)(rx_data[6]|(rx_data[7]<<8));
 }
 
 int iok=0;
 //发送获取状态指令
 void sent_get_mt7025_motor_measure(set_ID_t set_ID)
 {
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0x9C;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
 
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
 }
 
 //获取电机模式
 void sent_get_mode_mt7025_motor_measure(set_ID_t set_ID)
 {
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0x70;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
 
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
 }
 
int wee=0;
uint8_t  tx_data_m[8];
 //力矩闭环控制命令
void mt_motor_Ctrl(set_ID_t set_ID, int  _torq)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;

	
	tx_data[0] = 0xA1;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = (uint8_t)(_torq);
	tx_data[5] = (uint8_t)(_torq>>8);
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
	
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	
 

//电机关闭命令
void mt_motor_Stop(set_ID_t set_ID)
{

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0x80;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	

//电机抱闸释放指令
void mt_motor_Release(set_ID_t set_ID)
{

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0x77;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	


//电机波特率设置指令
void mt_motor_Frequency_Set(set_ID_t set_ID)
{

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xB4;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x01;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	

//读取多圈编码器原始位置数据命令
void mt_motor_get_ecd(set_ID_t set_ID)
{

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0x61;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	


//主动回复读取状态指令
void mt_motor_active_get(set_ID_t set_ID , uint8_t cmd)
{

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xB6;
	tx_data[1] = cmd;
	tx_data[2] = 0x01;
	tx_data[3] = 0x01;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x00;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	


//更改电机id
void mt_motor_change_id(set_ID_t set_ID)
{

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	

	tx_header.Identifier = set_ID.Tx_StdId;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0x79;
	tx_data[1] = 0x00;
	tx_data[2] = 0x00;
	tx_data[3] = 0x00;
	tx_data[4] = 0x00;
	tx_data[5] = 0x00;
	tx_data[6] = 0x00;
	tx_data[7] = 0x04;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(set_ID.hcan, &tx_header, tx_data);
}	

