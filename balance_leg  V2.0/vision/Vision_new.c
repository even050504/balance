#include "Vision_new.h"
#include "cmsis_os.h"
#include "kalman.h"
#include "bsp_transmit.h"
#include "ins_task.h"
#include "usbd_cdc_if.h"
#include "Config.h"
#include "gimbal_task.h"
#include "detect_task.h"

Rx_Vision_Data_t Rx_Vision_Data;
Tx_Vision_Data_t Tx_Vision_Data;
Rx_Vision_Data_Handle_t Rx_Vision_Data_Handle;
unsigned char Vision_Tx_buff[19] = {0};
uint8_t TX_BUFF_CRC[18];
Vision_imformation_t Vision_imformation;

/**
  * @Name    Vision_TASK
  * @brief   视觉接受发送数据任务
  * @param   None
  * @Data    2025-01-04
*/
int rrrrr = 0;
void Vision_TASK(void const * argument)
{
    Vision_Kalman_Init();
		for(;;)
		{
			rrrrr++;
		  Vision_Send_Data();
			Kalman_End_Handle();
			Vision_RX_Data_Get();
			Output_Mode_Judge();
			vTaskDelay(1);
		}
  
}
const unsigned char CRC8_INIT = 0xff;
const unsigned char CRC8_TAB[256] =
            {
                    0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83, 0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41,
                    0x9d, 0xc3, 0x21, 0x7f, 0xfc, 0xa2, 0x40, 0x1e, 0x5f, 0x01, 0xe3, 0xbd, 0x3e, 0x60, 0x82, 0xdc,
                    0x23, 0x7d, 0x9f, 0xc1, 0x42, 0x1c, 0xfe, 0xa0, 0xe1, 0xbf, 0x5d, 0x03, 0x80, 0xde, 0x3c, 0x62,
                    0xbe, 0xe0, 0x02, 0x5c, 0xdf, 0x81, 0x63, 0x3d, 0x7c, 0x22, 0xc0, 0x9e, 0x1d, 0x43, 0xa1, 0xff,
                    0x46, 0x18, 0xfa, 0xa4, 0x27, 0x79, 0x9b, 0xc5, 0x84, 0xda, 0x38, 0x66, 0xe5, 0xbb, 0x59, 0x07,
                    0xdb, 0x85, 0x67, 0x39, 0xba, 0xe4, 0x06, 0x58, 0x19, 0x47, 0xa5, 0xfb, 0x78, 0x26, 0xc4, 0x9a,
                    0x65, 0x3b, 0xd9, 0x87, 0x04, 0x5a, 0xb8, 0xe6, 0xa7, 0xf9, 0x1b, 0x45, 0xc6, 0x98, 0x7a, 0x24,
                    0xf8, 0xa6, 0x44, 0x1a, 0x99, 0xc7, 0x25, 0x7b, 0x3a, 0x64, 0x86, 0xd8, 0x5b, 0x05, 0xe7, 0xb9,
                    0x8c, 0xd2, 0x30, 0x6e, 0xed, 0xb3, 0x51, 0x0f, 0x4e, 0x10, 0xf2, 0xac, 0x2f, 0x71, 0x93, 0xcd,
                    0x11, 0x4f, 0xad, 0xf3, 0x70, 0x2e, 0xcc, 0x92, 0xd3, 0x8d, 0x6f, 0x31, 0xb2, 0xec, 0x0e, 0x50,
                    0xaf, 0xf1, 0x13, 0x4d, 0xce, 0x90, 0x72, 0x2c, 0x6d, 0x33, 0xd1, 0x8f, 0x0c, 0x52, 0xb0, 0xee,
                    0x32, 0x6c, 0x8e, 0xd0, 0x53, 0x0d, 0xef, 0xb1, 0xf0, 0xae, 0x4c, 0x12, 0x91, 0xcf, 0x2d, 0x73,
                    0xca, 0x94, 0x76, 0x28, 0xab, 0xf5, 0x17, 0x49, 0x08, 0x56, 0xb4, 0xea, 0x69, 0x37, 0xd5, 0x8b,
                    0x57, 0x09, 0xeb, 0xb5, 0x36, 0x68, 0x8a, 0xd4, 0x95, 0xcb, 0x29, 0x77, 0xf4, 0xaa, 0x48, 0x16,
                    0xe9, 0xb7, 0x55, 0x0b, 0x88, 0xd6, 0x34, 0x6a, 0x2b, 0x75, 0x97, 0xc9, 0x4a, 0x14, 0xf6, 0xa8,
                    0x74, 0x2a, 0xc8, 0x96, 0x15, 0x4b, 0xa9, 0xf7, 0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35,
            };
		uint8_t getCRC(uint8_t* data, int length) 
		{
				uint8_t crc = CRC8_INIT;
				for (int i = 0; i < length; i++) {
						uint8_t index = crc ^ data[i];
						crc = CRC8_TAB[index];
				}
    return crc;
}				
						
/**
  * @Name    Vision_Kalman_Init
  * @brief   卡门滤波初始化
  * @param   buff: [输入/出] 
  * @Data    2025-01-04
*/ 
void Vision_Kalman_Init(void)
{
	found_flag = 1;
	KalmanCreate(&test_yaw,0.07,30.0f);
	KalmanCreate(&test_pitch,0.1f,35.0f);
}
/**
  * @Name    Vision_RX_Data_Handle
  * @brief   视觉接受数据处理
  * @param   buff: [输入/出] 
  * @Data    2025-01-04
*/
int vvddrr=0;
void Vision_RX_Data_Handle(uint8_t *buff)
{

		vvddrr++;
		 //PITCH、YAW接受数据联合体
			Vision_Data_u16   Rx_Vision_Pitch;
			Vision_Data_int   Rx_Vision_Yaw;
		  Vision_Data_int     time_stamp;
	
//	    Rx_Vision_Data.last_yaw = Rx_Vision_Data.yaw;
		
		  Rx_Vision_Data.startflag = buff[1];

			Rx_Vision_Yaw.data[0] = buff[2];
			Rx_Vision_Yaw.data[1] = buff[3];
			Rx_Vision_Yaw.data[2] = buff[4];
			Rx_Vision_Yaw.data[3] = buff[5];
			
			
			Rx_Vision_Pitch.data[0] = buff[6];
			Rx_Vision_Pitch.data[1] = buff[7];
			
			Rx_Vision_Data.pitch = (float)Rx_Vision_Pitch.d /100.0f;
			Rx_Vision_Data.yaw   = (float)Rx_Vision_Yaw.d   /100.0f;
			
			Rx_Vision_Data.shootstatus = buff[8];
			
			time_stamp.data[0] = buff[9];
			time_stamp.data[1] = buff[10];
			time_stamp.data[2] = buff[11];
			time_stamp.data[3] = buff[12];
			
			
			Rx_Vision_Data.time_stamp  = time_stamp.d;
			
			Rx_Vision_Data.state = buff[13];
		
			Rx_Vision_Data.num_id = buff[14];
			Rx_Vision_Data.flag_found = buff[15];
			Rx_Vision_Data.found_ok = buff[16];
	
		//未使用
		
			Rx_Vision_Data.crc = buff[17];


			

}
int found_time = 0;
int found_flag = 1;
int timt_ =0;
void Vision_RX_Data_Get(void)
{
		if(found_flag == 0)
		{
			Rx_Vision_Data.num_id = 0;
		}
		
		Rx_Vision_Data_Handle.last_yaw[2] = Rx_Vision_Data_Handle.last_yaw[1];
		Rx_Vision_Data_Handle.last_yaw[1] = Rx_Vision_Data_Handle.last_yaw[0];
		Rx_Vision_Data_Handle.last_yaw[0] = (float)Rx_Vision_Data_Handle.crc;
		
		
		Rx_Vision_Data_Handle.crc = Rx_Vision_Data.crc;
	//	Rx_Vision_Data_Handle.time_stamp = Rx_Vision_Data.time_stamp;
		Rx_Vision_Data_Handle.yaw = Rx_Vision_Data.yaw;
		Rx_Vision_Data_Handle.num_id = Rx_Vision_Data.num_id;
		Rx_Vision_Data_Handle.pitch = Rx_Vision_Data.pitch;
		Rx_Vision_Data_Handle.shootstatus = Rx_Vision_Data.shootstatus;
		Rx_Vision_Data_Handle.startflag = Rx_Vision_Data.startflag;
		Rx_Vision_Data_Handle.state = Rx_Vision_Data.state;
		
		
		
		if(Rx_Vision_Data_Handle.crc == Rx_Vision_Data_Handle.last_yaw[0] && Rx_Vision_Data_Handle.crc == Rx_Vision_Data_Handle.last_yaw[1] 
																																			&& Rx_Vision_Data_Handle.crc == Rx_Vision_Data_Handle.last_yaw[2]
																																			&& Rx_Vision_Data_Handle.last_yaw[0] == Rx_Vision_Data_Handle.last_yaw[2])
		{
			found_time++;
			if(found_time > 800)
			{
//				found_flag = 0;
	//			found_time = 0;
				Rx_Vision_Data.found_ok = 0;
				Rx_Vision_Data.shootstatus = 0;
				Rx_Vision_Data.num_id = 0;
				Vision_imformation.vision_pitch = INS.Roll;
				Vision_imformation.vision_yaw = INS.YawTotalAngle;
			}
		}
		else 
		{
			found_time = 0;
			found_flag = 1;
		}
}

int right_flag = 0;
void Output_Mode_Judge(void)
{
		if(error_list[0].is_lost == 1)
		{
			output_mode = 0;
		}
		else
		{
			if(rc_ctrl.keyboard.flag_B == 1)
			{
				output_mode = 1;
				rc_ctrl.keyboard.flag_B = 0;
			}
		}
		if(gimbal_mode != HANGLING_SHOT)
		{
			if(rc_ctrl.keyboard.B == 1|| rc_ctrl.rc.s_r == 3)
			{
				 
					Tx_Vision_Data.right_clicked = 1;

			}
//			if(right_flag == 1)
//			{
//				Tx_Vision_Data.right_clicked = 1;
//			}
//			if(rc_ctrl.keyboard.B  == 0 || rc_ctrl.rc.s_r != 3)
			else
			{
									Tx_Vision_Data.right_clicked = 0;
 
			}
//			if(right_flag == 0)
//			{
//				Tx_Vision_Data.right_clicked = 0;
//			}
			
		}
}
/**
  * @Name    Vision_TX_Data_Handle
  * @brief   视觉发送数据处理
  * @param   data: [输入/出] 
  * @Data    2025-01-04
*/
int gui = 0;
int output_mode = 0;
void Vision_TX_Data_Handle(Tx_Vision_Data_t *data)
{
		gui++;
	//	data->head = CONST__HEAD_1;
		if(USART_Rx_data.Robot_ID <= 9)
		{
			data->MyColor = CONST__RED;
		}
		else if( USART_Rx_data.Robot_ID >= 101 )
		{
				data->MyColor = CONST__BLUE;
		}
		else
		{
				data->MyColor = CONST__UNKNOWN;
		}
		data->startflag = 0x21;
		data->pitch.d = (int16_t)(INS.Roll*100);
	//	data->pitch.d = 1;
		data->yaw.d = (int)(INS.Yaw*100);
		data->roll.d = (int16_t)(INS.Pitch*100);
		if(rc_ctrl.mouse.press_r == 1 || rc_ctrl.rc.s_r == 1)
		{
			data->flag = 0x06;
		}
		else if(rc_ctrl.keyboard.B == 1 || rc_ctrl.rc.s_r == 3)
		{
			data->flag = 0x07;
		}
		else  data->flag = 0x05;
		
		data->time_stamp.d = 0;
		
		data->user_time_bias = 80;
		
		if(output_mode == 1)
		{
			data->outpost_state = 1;
		}
		else data->outpost_state = 0;	 
		data->crc = 0;

}
/**
  * @Name    Vision_Send_Data
  * @brief   视觉数据发送
  * @param   data: [输入/出] 
  * @Data    2025-01-04
*/ 
int bok = 0;
void Vision_Send_Data(void)
{
	
		bok++;
		Vision_TX_Data_Handle(&Tx_Vision_Data);
		
		Vision_Tx_buff[0] = Tx_Vision_Data.startflag;
		Vision_Tx_buff[1] = Tx_Vision_Data.flag;
		
		for(int i=0;i<4;i++)
		{
			Vision_Tx_buff[i+2] = Tx_Vision_Data.yaw.data[i];
		}
		for(int i=0;i<2;i++)
		{
			Vision_Tx_buff[i+6] = Tx_Vision_Data.pitch.data[i];
		}
		Vision_Tx_buff[8] = Tx_Vision_Data.MyColor;
		for(int i=0;i<4;i++)
		{
			Vision_Tx_buff[i+9] = Tx_Vision_Data.time_stamp.data[i];
		}
		for(int i=0;i<2;i++)
		{
			Vision_Tx_buff[i+13] = Tx_Vision_Data.roll.data[i];
		}
		Vision_Tx_buff[15] = Tx_Vision_Data.right_clicked;
		Vision_Tx_buff[16] = Tx_Vision_Data.user_time_bias;
		Vision_Tx_buff[17] = Tx_Vision_Data.outpost_state;
		
		for(int j=0;j<18;j++)
				{
					TX_BUFF_CRC[j] = Vision_Tx_buff[j];
				}
		Vision_Tx_buff[18] = getCRC(TX_BUFF_CRC,sizeof(TX_BUFF_CRC));
		
		CDC_Transmit_HS(Vision_Tx_buff,19);//usb发送

}

/**
 
 * @brief          
 * @param[in]      
 * @retval  
 */ 

void Kalman_End_Handle(void)
{
	
	if(rc_ctrl.rc.s_r == 1 || rc_ctrl.mouse.press_r == 1)
	{
			if(Rx_Vision_Data.found_ok == 1)
			{
				 if(Rx_Vision_Data.yaw <= 180.0f && Rx_Vision_Data.yaw >= -180.0f)
				 {
				 
							Vision_imformation.vision_yaw_add = Rx_Vision_Data.yaw - INS.Yaw;
							if(Vision_imformation.vision_yaw_add > 180.0f)
							{
								Vision_imformation.vision_yaw_add -= 360.0f;
							}
							if(Vision_imformation.vision_yaw_add < -180.0f)
							{
								Vision_imformation.vision_yaw_add += 360.0f;
							}
							Vision_imformation.vision_yaw = (Vision_imformation.vision_yaw_add  + INS.YawTotalAngle);
							Vision_imformation.vision_pitch = Rx_Vision_Data.pitch;
				//			Vision_imformation.vision_pitch = INS.Roll;
				//		Vision_imformation.vision_yaw = Rx_Vision_Data.Vision_Yaw_Angle ;
				//		if(Vision_imformation.vision_yaw >180)
				//		{
				//			Vision_imformation.vision_yaw-=360;
				//		}
				//		if(Vision_imformation.vision_yaw <-180)
				//		{
				//			Vision_imformation.vision_yaw+=360;
				//		}
							if(Vision_imformation.vision_pitch > 22)
							{
									Vision_imformation.vision_pitch = 22;
							}
							if(Vision_imformation.vision_pitch < PITCH_MIN)
							{
									Vision_imformation.vision_pitch = PITCH_MIN;
							}

		//			Vision_imformation.vision_yaw = KalmanFilter(&test_yaw,Vision_imformation.vision_yaw);
		//			Vision_imformation.vision_pitch = KalmanFilter(&test_pitch,Vision_imformation.vision_pitch);
					}
			 }
			 else 
			 {
					Vision_imformation.vision_yaw = INS.YawTotalAngle;
					Vision_imformation.vision_pitch = INS.Roll;
		//		  Rx_Vision_Data.yaw = INS.Yaw;
		//		  Rx_Vision_Data.pitch = INS.Roll;
			 }
  }
//	if(rc_ctrl.rc.s_r == 3 || rc_ctrl.keyboard.B == 1)
//	{
//		if(Rx_Vision_Data.flag_found == 1)
//			{
//				 if(Rx_Vision_Data.yaw <= 180.0f && Rx_Vision_Data.yaw >= -180.0f)
//				 {
//				 
//							Vision_imformation.vision_yaw_add = Rx_Vision_Data.yaw - INS.Yaw;
//							if(Vision_imformation.vision_yaw_add > 180.0f)
//							{
//								Vision_imformation.vision_yaw_add -= 360.0f;
//							}
//							if(Vision_imformation.vision_yaw_add < -180.0f)
//							{
//								Vision_imformation.vision_yaw_add += 360.0f;
//							}
//							Vision_imformation.vision_yaw = (Vision_imformation.vision_yaw_add  + INS.YawTotalAngle);
//							Vision_imformation.vision_pitch = Rx_Vision_Data.pitch;
//				
//							if(Vision_imformation.vision_pitch > 22)
//							{
//									Vision_imformation.vision_pitch = 22;
//							}
//							if(Vision_imformation.vision_pitch < PITCH_MIN)
//							{
//									Vision_imformation.vision_pitch = PITCH_MIN;
//							}

//		
//					}
//			 }
//			 else 
//			 {
//					Vision_imformation.vision_yaw = INS.YawTotalAngle;
//					Vision_imformation.vision_pitch = INS.Roll;
//				  Rx_Vision_Data.yaw = INS.Yaw;
//				  Rx_Vision_Data.pitch = INS.Roll;
//		
//			 }
//	}
}


