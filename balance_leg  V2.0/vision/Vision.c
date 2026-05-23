//#include "Vision.h"
//#include "cmsis_os.h"
//#include "kalman.h"
//#include "bsp_transmit.h"
//#include "ins_task.h"
//#include "usbd_cdc_if.h"
//#include "Config.h"
//#include "gimbal_task.h"

//Rx_Vision_Data_t Rx_Vision_Data;
//Tx_Vision_Data_t Tx_Vision_Data;
//unsigned char Vision_Tx_buff[18] = {0};
//Vision_imformation_t Vision_imformation;

///**
//  * @Name    Vision_TASK
//  * @brief   视觉接受发送数据任务
//  * @param   None
//  * @Data    2025-01-04
//*/
//int rrrrr = 0;
//void Vision_TASK(void const * argument)
//{
//  Vision_Kalman_Init();
//		for(;;)
//		{
//			rrrrr++;
//		  Vision_Send_Data();
//			Kalman_End_Handle();
//			vTaskDelay(1);
//		}
//  
//}

///**
//  * @Name    Vision_Kalman_Init
//  * @brief   卡门滤波初始化
//  * @param   buff: [输入/出] 
//  * @Data    2025-01-04
//*/ 
//void Vision_Kalman_Init(void)
//{
//	KalmanCreate(&test_yaw,0.07,30.0f);
//	KalmanCreate(&test_pitch,0.1f,35.0f);
//}
///**
//  * @Name    Vision_RX_Data_Handle
//  * @brief   视觉接受数据处理
//  * @param   buff: [输入/出] 
//  * @Data    2025-01-04
//*/
//int vvddrr=0;
//void Vision_RX_Data_Handle(uint8_t *buff)
//{
//	if(buff[0] == CONST__HEAD_1 && buff[12] == CONST__TAIL)
//	{
//		vvddrr++;
//		 //PITCH、YAW接受数据联合体
//			Vision_Data_float   Rx_Vision_Pitch;
//			Vision_Data_float   Rx_Vision_Yaw;

//			Rx_Vision_Pitch.data[0] = buff[1];
//			Rx_Vision_Pitch.data[1] = buff[2];
//			Rx_Vision_Pitch.data[2] = buff[3];
//			Rx_Vision_Pitch.data[3] = buff[4];
//			
//			
//			Rx_Vision_Yaw.data[0] = buff[5];
//			Rx_Vision_Yaw.data[1] = buff[6];
//			Rx_Vision_Yaw.data[2] = buff[7];
//			Rx_Vision_Yaw.data[3] = buff[8];
//			
//			Rx_Vision_Data.Vision_Pitch_Angle = Rx_Vision_Pitch.d / 1000.0f;
//			Rx_Vision_Data.Vision_Yaw_Angle   = Rx_Vision_Yaw.d / 1000.0f;
//			
//			
//			Rx_Vision_Data.Vision_Flag_Found = buff[9];
//		
//		//未使用
//			Rx_Vision_Data.Vision_Flag_Fire = buff[10];
//			Rx_Vision_Data.ready = buff[11];
//	}
//}
///**
//  * @Name    Vision_TX_Data_Handle
//  * @brief   视觉发送数据处理
//  * @param   data: [输入/出] 
//  * @Data    2025-01-04
//*/
//void Vision_TX_Data_Handle(Tx_Vision_Data_t *data)
//{
//	
//	data->head = CONST__HEAD_1;
//	if(USART_Rx_data.Robot_ID <= 9)
//	{
//		data->MyColor = CONST__RED;
//	}
//	else if( USART_Rx_data.Robot_ID >= 101 )
//	{
//			data->MyColor = CONST__BLUE;
//	}
//	else
//	{
//			data->MyColor = CONST__UNKNOWN;
//	}
//	data->VisionMode = 1;
//	data->PITCH.d = -((float)INS.Roll)*1000;
//	data->YAW.d = ((float)INS.Yaw)*1000;
//	data->ROLL.d = ((float)INS.Pitch)*1000;
////	data->PITCH.d = 1;
////	data->YAW.d = 2;
////	data->ROLL.d = 3;
//	
//	data->reset = 0;
//	data->sentry = 0;
////	data->VisionMode = 
//	
//	data->tail = CONST__TAIL;
//	
//	

//}
///**
//  * @Name    Vision_Send_Data
//  * @brief   视觉数据发送
//  * @param   data: [输入/出] 
//  * @Data    2025-01-04
//*/ 

//void Vision_Send_Data(void)
//{
//	Vision_TX_Data_Handle(&Tx_Vision_Data);
//	
//	Vision_Tx_buff[0] = Tx_Vision_Data.head;
//	Vision_Tx_buff[1] = Tx_Vision_Data.MyColor;
//	Vision_Tx_buff[2] = Tx_Vision_Data.VisionMode;
////	Vision_Tx_buff[2] = Tx_Vision_Data.VisionMode;
//	Vision_Tx_buff[3] = Tx_Vision_Data.reset;
//	for(int i=0;i<4;i++)
//	{
//		Vision_Tx_buff[i+4] = Tx_Vision_Data.ROLL.data[i];
//	}
//	for(int i=0;i<4;i++)
//	{
//		Vision_Tx_buff[i+8] = Tx_Vision_Data.PITCH.data[i];
//	}
//	for(int i=0;i<4;i++)
//	{
//		Vision_Tx_buff[i+12] = Tx_Vision_Data.YAW.data[i];
//	}
//	Vision_Tx_buff[16] = Tx_Vision_Data.sentry;
//	Vision_Tx_buff[17] = Tx_Vision_Data.tail;
//	
//	CDC_Transmit_FS(Vision_Tx_buff,18);//usb发送
//}

///**
// 
// * @brief          
// * @param[in]      
// * @retval  
// */  
//void Kalman_End_Handle(void)
//{
//	
//	if(Rx_Vision_Data.Vision_Flag_Found==1)
//	{
//			Vision_imformation.vision_yaw_add = Rx_Vision_Data.Vision_Yaw_Angle - INS.Yaw;
//			if(Vision_imformation.vision_yaw_add > 180.0f)
//			{
//				Vision_imformation.vision_yaw_add -= 360.0f;
//			}
//			if(Vision_imformation.vision_yaw_add < -180.0f)
//			{
//				Vision_imformation.vision_yaw_add += 360.0f;
//			}
//			Vision_imformation.vision_yaw = (Vision_imformation.vision_yaw_add  + INS.YawTotalAngle);
//			Vision_imformation.vision_pitch = -Rx_Vision_Data.Vision_Pitch_Angle;
////			Vision_imformation.vision_pitch = INS.Roll;
////		Vision_imformation.vision_yaw = Rx_Vision_Data.Vision_Yaw_Angle ;
////		if(Vision_imformation.vision_yaw >180)
////		{
////			Vision_imformation.vision_yaw-=360;
////		}
////		if(Vision_imformation.vision_yaw <-180)
////		{
////			Vision_imformation.vision_yaw+=360;
////		}
//			if(Vision_imformation.vision_pitch > PITCH_MAX )
//			{
//					Vision_imformation.vision_pitch = PITCH_MAX;
//			}
//		 if ( Vision_imformation.vision_pitch < PITCH_MIN )
//		 {
//					Vision_imformation.vision_pitch = PITCH_MIN;
//		 }

//			Vision_imformation.vision_yaw = KalmanFilter(&test_yaw,Vision_imformation.vision_yaw);
//			Vision_imformation.vision_pitch = KalmanFilter(&test_pitch,Vision_imformation.vision_pitch);
//	 }
//   else 
//   {
//			Vision_imformation.vision_yaw = INS.YawTotalAngle;
//			Vision_imformation.vision_pitch = INS.Roll;
//   }
//}


