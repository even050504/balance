#include "bsp_can.h"
#include "gpio.h"
#include "mode_task.h"
//#include "referee.h"
CAN_FilterTypeDef can_filter_st;
//uint16_t ChassisPower,Power_Buffer,limit;
void can_filter_init(void)
{    
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
      can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);



//        
    can_filter_st.FilterBank = 14;
      can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO1;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}


int C_PIN=0;
void JUDGE_LED (void)
{
	HAL_GPIO_WritePin(GPIOH,LED_B_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,GPIO_PIN_SET);
	C_PIN = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_8);
}

//void set_motor_current( CAN_HandleTypeDef *hcan,uint32_t id_range, int16_t v1, int16_t v2, int16_t v3, int16_t v4 )
//{
//	
//  CAN_TxHeaderTypeDef tx_header;
//  uint8_t             tx_data[8];
//    
//  tx_header.StdId = id_range;
//  tx_header.IDE   = CAN_ID_STD;
//  tx_header.RTR   = CAN_RTR_DATA;
//  tx_header.DLC   = 8;

//  tx_data[0] = (v1>>8)&0xff;
//  tx_data[1] =    (v1)&0xff;
//  tx_data[2] = (v2>>8)&0xff;
//  tx_data[3] =    (v2)&0xff;
//  tx_data[4] = (v3>>8)&0xff;
//  tx_data[5] =    (v3)&0xff;
//  tx_data[6] = (v4>>8)&0xff;
//  tx_data[7] =    (v4)&0xff;
//	
//	
//  HAL_CAN_AddTxMessage(hcan, &tx_header, tx_data,(uint32_t*)CAN_TX_MAILBOX0); 
//}

