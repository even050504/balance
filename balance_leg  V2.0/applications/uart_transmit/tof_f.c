#include "FreeRTOS.h"
#include "controller.h"
#include "cmsis_os.h"
#include "main.h"
#include "tof_f.h"
#include "nlink_tofsense_frame0.h"
#include "usart.h"
#define mode_flag  1 		//0:主动输出模式   1:查询输出模式    2:级联模式

uint8_t TOF_ID = 0;			
uint8_t u_tx_buf[8] = { 0x57,0x10,0xff,0xff,0x00,0xff,0xff,0x63};  //查询命令
uint8_t u_rx_buf[400];

uint32_t TOF_data_length=0;		//DMA接收数据长度

Tofsense TOF[8];

void Tof_Unpack_Data()
{
	uint8_t tof_flag,tof_id;

	tof_flag = g_nts_frame0.UnpackData(u_rx_buf,TOF_data_length);		//获取解包标志位
	tof_id = g_nts_frame0.result.id;									//获取该帧数据的模块ID
	if(tof_flag == 1){													//解包成功
		TOF[tof_id].ID = tof_id;
		TOF[tof_id].dis = g_nts_frame0.result.dis*100;
		TOF[tof_id].status = g_nts_frame0.result.dis_status;
		TOF[tof_id].signal_strength = g_nts_frame0.result.signal_strength;
	}
}
	int aaa123=0;
void TOFTask(void)
{aaa123++;
	
//   while (1)
//  {
				if(mode_flag == 0)													//主动输出模式
			{
			}
			else if(mode_flag == 1)												//查询输出模式
			{
				HAL_UART_Transmit_DMA(&huart10,u_tx_buf,sizeof(u_tx_buf));
				vTaskDelay(5);
			}
			else if(mode_flag == 2)												//级联模式
			{
				HAL_UART_Transmit_DMA(&huart10,u_tx_buf,sizeof(u_tx_buf));
				HAL_Delay(5);
				TOF_ID++;
				if(TOF_ID >= 8)
				{
					TOF_ID = 0;
				}
					u_tx_buf[4] = TOF_ID;										//更新ID
					u_tx_buf[7] = TOF_ID + 0x63;								//更新校验和
			}

//  }
}
