#include "super_cap.h"
#include "pid.h"
#include "fdcan.h"
#include "referee.h"

/**
 * @brief �󽮵�����ͺ���?
* @param 
*/



pid_cap_t pid_buff =
{  
   .mode = PID_POSITION,
   .Kp = 0.5,
   .Ki = 0.01,
   .Kd = 0,
   .max_out = 10,
   .max_iout = 5,
   .min_out = -10,
   .min_iout = -5,
};

uint16_t limit,limit_100 ;
uint16_t Power_Buffer,Power_Buffer_100 ;

int asdas=0;

void Send_SupPower(FDCAN_HandleTypeDef *hfdcan)     
{
	asdas++;
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t sendbuf[8];
	
	// uint32_t	pTxMailbox;

    limit = (robot_status.chassis_power_limit - 5);	//����ϵͳ��������

    Power_Buffer = limit - PID_cap_calc(&pid_buff,power_heat_data.buffer_energy,30);

    limit_100 = limit * 100; 
    Power_Buffer_100 = Power_Buffer * 100; 
    sendbuf[0] = limit_100 >> 8 ;//����ģʽ
		sendbuf[1] = limit_100 ;
    sendbuf[2] = Power_Buffer_100 >> 8 ;//����ϵͳ���ƹ���
		sendbuf[3] = Power_Buffer_100 ;
    // sendbuf[4] = Power_Buffer >> 8 ;//����ϵͳ�����ĵ�ǰ����������
		// sendbuf[5] = Power_Buffer ;
    

		
		tx_header.Identifier  = 0x210;
    tx_header.IdType      = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
	  tx_header.DataLength  = 8;
		
		tx_header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch=FDCAN_BRS_ON;
    tx_header.FDFormat=FDCAN_FD_CAN;
    tx_header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker=0;
	
	  HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, sendbuf);
}



/*******************************************************************
  * Function : �ж��Ƿ�����������
*******************************************************************/
//uint8_t IF_SupPower_ON_OR_OFF = NO;     // TODO
//uint8_t SupPower_ON_OR_OFF = YES;

//void SupPower_Mode_Change(void)
//{
//		Send_SupPower(&hcan1);  // ����
//}

#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }


float PID_cap_calc(pid_cap_t *pid, float ref, float set) {
    if (pid == 0) {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;
    if (pid->mode == PID_POSITION) {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    } else if (pid->mode == PID_DELTA) {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

//uint16_t limit ;
//uint16_t Power_Buffer ;
///*����ݷ���ָ��?/
///*   V 2.0.0   */
//void Send_SupPower(CAN_HandleTypeDef *hcan, uint16_t Mode)     
//{
//	CAN_TxHeaderTypeDef tx_header;
//	uint8_t sendbuf[8];
//	
//	uint32_t	pTxMailbox;
//	
//    Mode *= 100;										//����ģʽ
//    limit = (robot_status.chassis_power_limit - 5)*100 ;	//���ƹ���
//	Power_Buffer = power_heat_data.buffer_energy*100;	//��������
//	
//    sendbuf[0] = Mode >> 8 ;//����ģʽ
//		sendbuf[1] = Mode ;
//    sendbuf[2] = limit >> 8 ;//����ϵͳ���ƹ���
//		sendbuf[3] = limit ;
//    sendbuf[4] = Power_Buffer >> 8 ;//����ϵͳ�����ĵ�ǰ����������
//		sendbuf[5] = Power_Buffer ;
//    
//	tx_header.StdId = 0x210;
//    tx_header.IDE   = CAN_ID_STD;
//    tx_header.RTR   = CAN_RTR_DATA;
//    tx_header.DLC   = 8;
//	
//	HAL_CAN_AddTxMessage(hcan, &tx_header, sendbuf,&pTxMailbox);
//}


