//#include "cmsis_os.h"
//#include "kalman.h"
//#include "bsp_transmit.h"
//#include "ins_task.h"
//#include "usbd_cdc_if.h"
//#include "Config.h"
//#include "gimbal_task.h"
//#include "bsp_dwt.h"
//#include "usbd_cdc_if.h"
//#include "Vision_Task.h"

//Rx_Vision_Data_t Rx_Vision_Data;
//Tx_Vision_Data_t Tx_Vision_Data;

//Tx_Vision_ByteBit_t   Tx_Vision_ByteBit;
//Rx_Vision_ByteBit_t   Rx_Vision_ByteBit;

//Tx_buff_t Tx_buff;

//Vision_Solve_Data_t Vision_Solve_Data;
//Vision_imformation_t Vision_imformation;

//uint8_t Vision_Tx_buff[28] = {0};
//uint8_t RX_BUFF_CRC[46];
//uint8_t TX_BUFF_CRC[26];

//float aim_x_date ,
//		  aim_y_date ,
//			aim_z_date ;

//uint16_t wCRC_rx = 0xFFFF;//校验位初始值是0xFFFF
//uint16_t wCRC_tx = 0xFFFF;
///**********************************************************************视觉CRC校验计算函数***************************************************************************************/
////发送校验位checksun的计算
//const uint16_t W_CRC_TABLE[256] = {
//  0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
//  0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
//  0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
//  0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
//  0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
//  0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
//  0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
//  0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
//  0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
//  0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
//  0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
//  0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
//  0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
//  0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
//  0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
//  0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
//  0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
//  0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
//  0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
//  0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
//  0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
//  0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

////CRC校验计算
//uint16_t Get_CRC16_Check_Sum(const uint8_t * pchMessage, uint32_t dwLength)
//{
//  uint8_t ch_data;
//  uint16_t wCRC = 0xFFFF;
//  if (pchMessage == NULL) return 0xFFFF;
//  while (dwLength--) {
//    ch_data = *pchMessage++;
//    (wCRC) =
//      ((uint16_t)(wCRC) >> 8) ^ W_CRC_TABLE[((uint16_t)(wCRC) ^ (uint16_t)(ch_data)) & 0x00ff];
//  }
//  return wCRC;
//}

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
//			Vision_Data_Handle();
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
//	uint8_t buff_date_rx[1]={0};
//   
//				if(buff[0] == CONST__HEAD_1)
//				{
//					vvddrr++;
//						memcpy( &Rx_Vision_ByteBit.bytebit,buff+1,1);
//						buff_date_rx[0] = buff[1];
//						Rx_Vision_Data.Vision_Flag_Found = (buff_date_rx[0])&1;        //flag_foung
//						Rx_Vision_Data.id = (buff_date_rx[0]>>1)&7;           //风车模式成功切换
//						Rx_Vision_Data.armors_num = (buff_date_rx[0]>>4)&7;   //fire
//																											 
//					 for(int i=0;i<4;i++)
//					 {
//								Rx_Vision_Data.xw.data[i] = buff[2+i];         //x是ready
//								Rx_Vision_Data.yw.data[i] = buff[6+i];         //y是pitch
//								Rx_Vision_Data.zw.data[i] = buff[10+i];        //z是yaw
//								
//								Rx_Vision_Data.tar_yaw.data[i] = buff[14+i];
//								
//								Rx_Vision_Data.vxw.data[i] = buff[18+i];
//								Rx_Vision_Data.vyw.data[i] = buff[22+i];
//								Rx_Vision_Data.vzw.data[i] = buff[26+i];
//									
//								Rx_Vision_Data.v_yaw.data[i] = buff[30+i];
//								Rx_Vision_Data.r1.data[i] = buff[34+i];
//								Rx_Vision_Data.r2.data[i] = buff[38+i];
//								Rx_Vision_Data.dz.data[i] = buff[42+i];
//					 }	
//					 
//					 Rx_Vision_Data.checksum_rx.data[0] = buff[46];
//					 Rx_Vision_Data.checksum_rx.data[1] = buff[47];
//					
////					 Rx_Vision_Data.if_vision_change = Rx_Vision_Data.id;
////					 Rx_Vision_Data.flag_fire = Rx_Vision_Data.armors_num;
////					 Rx_Vision_Data.flag_ready.d = Rx_Vision_Data.xw.d;
////					 Rx_Vision_Data.vision_yaw.d = Rx_Vision_Data.zw.d;
////					 Rx_Vision_Data.vision_pitch.d = Rx_Vision_Data.yw.d;
//			  }
//				for(int j=0;j<46;j++)
//				{
//				 RX_BUFF_CRC[j] = buff[j];
//				}
//				wCRC_rx = Get_CRC16_Check_Sum(RX_BUFF_CRC,(float)sizeof(RX_BUFF_CRC));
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
//	data->head_1 = 0X5A;
//	if(USART_Rx_data.Robot_ID <= 9)
//	{
//		  data->MyColor = CONST__BLUE;
//	}
//	else if( USART_Rx_data.Robot_ID >= 101 )
//	{
//			data->MyColor = CONST__RED;
//	}
//	else
//	{
//			data->MyColor = CONST__UNKNOWN;
//	}
//	
//	    Tx_Vision_ByteBit.bytebit[0]=data->MyColor ;	
//	    Tx_Vision_ByteBit.bytebit[1]=data->reset_tracker;
//	    Tx_Vision_ByteBit.bytebit[2]=data->vision_mode.data[0];   //模式   
//    	Tx_Vision_ByteBit.bytebit[3]=data->vision_mode.data[1] ;   //模式
//	    Tx_Vision_ByteBit.bytebit[4]=data->Big_Reset ;   //是否重置打符
//	    Tx_Vision_ByteBit.bytebit[5]=1 ;		
//			Tx_Vision_ByteBit.bytebit[6]=1 ;		
//			Tx_Vision_ByteBit.bytebit[7]=1 ;		
//	
//			data->aim_x.d = aim_x_date;
//			data->aim_y.d = aim_y_date;
//			data->aim_z.d = aim_z_date;
//			data->ROLL.d = -INS.Pitch/180*PI;
//			data->PITCH.d = -INS.Roll/180*PI;
//			data->YAW.d = INS.Yaw/180*PI;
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
//	Vision_Tx_buff[0] = Tx_Vision_Data.head_1;
//	
//	Tx_buff.MyColor = Tx_Vision_Data.MyColor;
//	Tx_buff.reset_tracker = Tx_Vision_Data.reset_tracker;
//  memcpy(Vision_Tx_buff+1, &Tx_buff,1);
////	Vision_Tx_buff[1] = Tx_Vision_Data.reset_tracker;
////	Vision_Tx_buff[2] = Tx_Vision_Data.MyColor;
//				
//		for(int i=0;i<4;i++)
//		{
//			Vision_Tx_buff[2+i] = Tx_Vision_Data.ROLL.data[i];
//						
//			Vision_Tx_buff[6+i] = Tx_Vision_Data.PITCH.data[i];
//						
//			Vision_Tx_buff[10+i] = Tx_Vision_Data.YAW.data[i];		
//			
//			Vision_Tx_buff[14+i] = Tx_Vision_Data.aim_x.data[i];
//		  			
//			Vision_Tx_buff[18+i] = Tx_Vision_Data.aim_y.data[i];
//						
//			Vision_Tx_buff[22+i] = Tx_Vision_Data.aim_z.data[i];						
//		}
//		
//		for(int j=0;j<26;j++)
//		{
//	  	TX_BUFF_CRC[j] = Vision_Tx_buff[j];
//		}
//		  wCRC_tx = Get_CRC16_Check_Sum(TX_BUFF_CRC,(float)sizeof(TX_BUFF_CRC));
//		
//		  Tx_Vision_Data.checksum_tx.d = wCRC_tx;
//		
//      Vision_Tx_buff[26] = Tx_Vision_Data.checksum_tx.data[0];
//      Vision_Tx_buff[27] = Tx_Vision_Data.checksum_tx.data[1];

//      CDC_Transmit_FS(Vision_Tx_buff,sizeof(Vision_Tx_buff));
//}

///**
//  * @Name    Vision_Send_Data
//  * @brief   视觉数据发送
//  * @param   data: [输入/出] 
//  * @Data    2025-01-04
//*/ 
//void Vision_Data_Handle(void)
//{
//	if(wCRC_rx == Rx_Vision_Data.checksum_rx.d && Rx_Vision_Data.Vision_Flag_Found == 1)
//	{    			   
//			Vision_Solve_Data.k = 0.092;  //子弹摩檫系数，k越大求得的时间t越大（t为pitch解算里求得的子弹发射到击中装甲板的时间）
//		
//			if(USART_Rx_data.initial_speed > 13.0f)
//			{
//				 Vision_Solve_Data.current_v = USART_Rx_data.initial_speed;		
//			}
//			else
//			{
//				 Vision_Solve_Data.current_v = 15.6f;
//			}
////		Vision_Solve_Data.current_v = 15.0f;
//			
////			if(fabs(Rx_Vision_Data.v_yaw.d) < 0.30f)
////			{
////				Vision_Solve_Data.v_yaw = 0;
////			}
////			else Vision_Solve_Data.v_yaw = Rx_Vision_Data.v_yaw.d;	
//        
//				 Vision_Solve_Data.current_pitch = -INS.Roll/180*PI;
//				 Vision_Solve_Data.current_yaw = INS.Yaw/180*PI;
//			
//				
//			
//				 Vision_Solve_Data.tar_yaw = Rx_Vision_Data.tar_yaw.d;	
//				 Vision_Solve_Data.bullet_type = BULLET_42;
//			   Vision_Solve_Data.ROS_x = Rx_Vision_Data.xw.d;					
//			   Vision_Solve_Data.ROS_y = Rx_Vision_Data.yw.d;	
//				 Vision_Solve_Data.dz = Rx_Vision_Data.dz.d;	
//				 Vision_Solve_Data.ROS_z = Rx_Vision_Data.zw.d;
//				 Vision_Solve_Data.ROS_vx = Rx_Vision_Data.vxw.d;	
//				 Vision_Solve_Data.ROS_vy = Rx_Vision_Data.vyw.d;	
//				 Vision_Solve_Data.ROS_vz = Rx_Vision_Data.vzw.d;	
//				 
//				 Vision_Solve_Data.r1 = Rx_Vision_Data.r1.d;
//				 Vision_Solve_Data.r2 = Rx_Vision_Data.r2.d;
//				 Vision_Solve_Data.v_yaw = Rx_Vision_Data.v_yaw.d;			
//				 Vision_Solve_Data.s_bias = 0.19f;
//				 distance_vision_task();
//			   Vision_Solve_Data.z_bias = 0.07f;
//				 Vision_Solve_Data.bias_time = 79.5f;    //tiao 90   80   68
//				 Vision_Solve_Data.armor_num = Rx_Vision_Data.armors_num;
//	       Vision_Solve_Data.armor_id = Rx_Vision_Data.id;    //需改
////				 
//				 autoSolveTrajectory(&Vision_imformation.vision_pitch,  &Vision_imformation.vision_yaw,  &aim_x_date,  &aim_y_date,  &aim_z_date);
//			
//	}
//	else
//	{
//			 Vision_imformation.vision_yaw = 0;
//			 Vision_imformation.vision_pitch =0;
//			 aim_x_date = 0;
//			 aim_y_date = 0;
//			 aim_z_date = 0;
//			 Vision_Solve_Data.ROS_x = 0;					
//			 Vision_Solve_Data.ROS_y = 0;					
//			 Vision_Solve_Data.ROS_z = 0;
//			 Vision_Solve_Data.ROS_vx = 0;	
//			 Vision_Solve_Data.ROS_vy = 0;	
//			 Vision_Solve_Data.ROS_vz = 0;					
//			 Vision_Solve_Data.r1 = 0;
//			 Vision_Solve_Data.r2 = 0;
//			 Vision_Solve_Data.dz = 0;				
//			 Vision_Solve_Data.tar_yaw = 0;	
//			 Vision_Solve_Data.v_yaw = 0;
//			 Vision_Solve_Data.if_fire = 0;
//			 Tx_Vision_Data.reset_tracker = 0;
//	 }
//}
//#define GRAVITY 9.8f
////计算空气阻力后的实际高度
//float fly_t=0;
//float monoDirectionalAirResistanceModel(float s, float v, float angle)
//{
//    float z ,t;       //t为给定v与angle时的飞行时间
//    t = (float)((exp(Vision_Solve_Data.k * s) - 1) / (Vision_Solve_Data.k * v * cos(angle)));
//	  
//    if(t < 0)
//    {    
//        t = 0;      //由于严重超出最大射程，计算过程中浮点数溢出，导致t变成负数
//        return 0;
//    }
//		fly_t = t;
//    z = (float)(v * sin(angle) * t - GRAVITY * t * t / 2.0f);    //z为解算出的实际弹丸落点
//    return z;
//}

//float qr1,qr2,qr3,qr4,qr5,qr6,qr7,qr8,qr9,qr10,qr11,qr12;
////计算出最后的仰角（目标减去自身）
//float pitchTrajectoryCompensation(float s, float z, float v)
//{
//    float z_temp, z_actual, dz;
//    float angle_pitch;
//    int i = 0;
//    z_temp = z;//目标相对于我的高度
//    // iteration
//    for (i = 0; i < 20; i++)//迭代
//    {
//        angle_pitch = atan2(z_temp, s); // 理想状态下pitch的目标值
//			qr4 = angle_pitch;
//        z_actual = monoDirectionalAirResistanceModel(s, v, angle_pitch);//计算出来的实际落点（高度）
//        if(z_actual == 0)
//        {
//            angle_pitch = 0;
//            break;
//        }
////        dz = z - z_actual;//理想值与实际值之间的误差
//				dz = 0.3f * (z - z_actual);//理想值与实际值之间的误差
//				qr5 = dz;
//        z_temp = z_temp + dz;
//				qr6 = z_temp;
//        if (fabsf(dz) < 0.0001f) //误差小于0.0001就认为是最后的角度
//        {
//           break;
//        }
//    }
//		qr7 = s;
//    return angle_pitch;
//}

//struct tar_pos tar_position[4]; //最多只有四块装甲板
//float diff_angle,angle_fire_big,angle_fire_small,angle_r,fire_r,angle_PI;
//float assa =0;
//float pitch_ = 0;
//int idx_;
//float angle_fire_big_,angle_fire_small_;
//void autoSolveTrajectory(float *pitch, float *yaw, float *aim_x, float *aim_y, float *aim_z)
//{

//    // 线性预测
//    float timeDelay = (Vision_Solve_Data.bias_time/1000.0f + fly_t);//预测的时间
//    Vision_Solve_Data.tar_yaw += Vision_Solve_Data.v_yaw * timeDelay;//预测装甲板旋转的角度
//    assa = timeDelay;
//    //计算四块装甲板的位置
//    //装甲板id顺序，以四块装甲板为例，逆时针编号
//    //      2
//    //   3     1
//    //      0
//	int use_1 = 1;
////	int i = 0;
//  int idx = 0; // 选择的装甲板
//	int idx_last = 0; // 选择的装甲板
//          if(Vision_Solve_Data.armor_num == ARMOR_NUM_OUTPOST) //前哨站
//          {  
//						angle_PI = 2*PI/3;
//					  for (int i = 0; i<3; i++) 
//					  {
//								 float tmp_yaw = Vision_Solve_Data.tar_yaw + i * 2.0 * PI/3.0;  // 2/3PI
//								 if(tmp_yaw > 2*PI)
//								 {
//											 tmp_yaw = tmp_yaw - 2*PI;
//								 }
//								 float r =  (Vision_Solve_Data.r1 + Vision_Solve_Data.r2)/2;   //理论上r1=r2 这里取个平均值
//								 tar_position[i].x = (Vision_Solve_Data.ROS_x - r*cos(tmp_yaw)) + Vision_Solve_Data.ROS_vx * timeDelay;
//								 tar_position[i].y = (Vision_Solve_Data.ROS_y - r*sin(tmp_yaw)) + Vision_Solve_Data.ROS_vy * timeDelay;
//								 tar_position[i].z = (Vision_Solve_Data.ROS_z) + Vision_Solve_Data.ROS_vz * timeDelay;
//								 tar_position[i].yaw = tmp_yaw;
//						}
//				  } 
//					else 
//					{
//						angle_PI = PI/2;
//						for (int i = 0; i<4; i++)   //普通步兵,英雄,平衡
//					  {
//								float tmp_yaw = Vision_Solve_Data.tar_yaw + i * PI/2.0f;
//								if(tmp_yaw > 2*PI)
//								{
//									 tmp_yaw = tmp_yaw - 2*PI;
//								}
//								float r = use_1 ? Vision_Solve_Data.r1 : Vision_Solve_Data.r2;
//								tar_position[i].x = (Vision_Solve_Data.ROS_x - r*cos(tmp_yaw)) + Vision_Solve_Data.ROS_vx * timeDelay;
//								tar_position[i].y = (Vision_Solve_Data.ROS_y - r*sin(tmp_yaw)) + Vision_Solve_Data.ROS_vy * timeDelay;
//								tar_position[i].z = (use_1 ? Vision_Solve_Data.ROS_z : Vision_Solve_Data.ROS_z + Vision_Solve_Data.dz) + Vision_Solve_Data.ROS_vz * timeDelay;
//								tar_position[i].yaw = tmp_yaw;
//								use_1 = !use_1;
//					  }
//			    }
//					

//	

////2种常见决策方案： 
////1.计算枪管到目标装甲板yaw最小的那个装甲板
////2.计算距离最近的装甲板

////计算距离最近的装甲板			
////        	float dis_diff_min = sqrt(tar_position[0].x * tar_position[0].x + tar_position[0].y * tar_position[0].y);
////        	for (i = 1; i<4; i++)
////        	{
////        		float temp_dis_diff = sqrt(tar_position[i].x * tar_position[0].x + tar_position[i].y * tar_position[0].y);
////        		if (temp_dis_diff < dis_diff_min)
////        		{
////        			dis_diff_min = temp_dis_diff;
////        			idx = i;
////        		}
////        	}


////新选板算法    //选择正对自身程度最好的装甲板(根据目标陀螺的方向进行改变)
//							float next_diff_angle,angle_of_advance;
//							int singed=0;
//							
//								if(tar_position[0].yaw <= PI)								//diff_angle为装甲板正对着的角度  
//								{											
//							    diff_angle = tar_position[0].yaw - 
//									             atan2(Vision_Solve_Data.ROS_y + Vision_Solve_Data.ROS_vy*timeDelay, Vision_Solve_Data.ROS_x + Vision_Solve_Data.ROS_vx*timeDelay);
//									
//								}
//								else
//								{
//							    diff_angle = (tar_position[0].yaw - 2*PI) - 
//									             atan2(Vision_Solve_Data.ROS_y + Vision_Solve_Data.ROS_vy*timeDelay, Vision_Solve_Data.ROS_x + Vision_Solve_Data.ROS_vx*timeDelay);
//								}																
////								assa = diff_angle;									
//							
//							if(Vision_Solve_Data.v_yaw > 0)
//							{						
//								singed = 1;
//								Vision_Solve_Data.next_armor_id = 3;           								
//							}
//							else if(Vision_Solve_Data.v_yaw < 0)
//							{
//								singed = -1;
//								Vision_Solve_Data.next_armor_id = 1; 								
//							}
//							for(int i=0;i<4;i++)
//							{
//								 if(tar_position[i].yaw<=PI)								//diff_angle为装甲板正对着的角度  
//								 {									 
//							     tar_position[i].yaw = tar_position[i].yaw ;
//								 }
//								 
//								 else tar_position[i].yaw = (tar_position[i].yaw - 2*PI) ;
//																					
//							}								
//                Vision_Solve_Data.next_armor_xw  = tar_position[Vision_Solve_Data.next_armor_id].x ;
//                Vision_Solve_Data.next_armor_yw  = tar_position[Vision_Solve_Data.next_armor_id].y ;
//                Vision_Solve_Data.next_armor_zw  = tar_position[Vision_Solve_Data.next_armor_id].z ;	
//							  Vision_Solve_Data.next_armor_yaw = tar_position[Vision_Solve_Data.next_armor_id].yaw;
//							
//							next_diff_angle = tar_position[Vision_Solve_Data.next_armor_id].yaw - Vision_Solve_Data.tar_yaw;
//							angle_of_advance = fabsf(next_diff_angle)/2.0f * fabs(Vision_Solve_Data.v_yaw/2.0f);
//							
//							if(diff_angle > (-angle_PI/2.0f - singed*angle_of_advance) && diff_angle < (angle_PI/2.0f - singed*angle_of_advance))
//							{
//								idx = 0;
//							}
//							else idx = Vision_Solve_Data.next_armor_id;

//							idx_last = idx;
////	     if(idx_last !=0 )  //如果当前识别的装甲板与所选的板子不是同一块板就跳板
////			 {
////				 Tx_Vision_Data.reset_tracker = 1;
////			 }
////			 else  
//							Tx_Vision_Data.reset_tracker = 0;
//	













////新选板算法    //选择正对自身程度最好的装甲板(根据目标陀螺的方向进行改变)
////							float next_diff_angle,angle_of_advance;
////							int singed=0;
////							
////								if(tar_position[0].yaw <= PI)								//diff_angle为装甲板正对着的角度  
////								{											
////							    diff_angle = tar_position[0].yaw - 
////									             atan2(Vision_Solve_Data.ROS_y + Vision_Solve_Data.ROS_vy*timeDelay, Vision_Solve_Data.ROS_x + Vision_Solve_Data.ROS_vx*timeDelay);
////									
////								}
////								else
////								{
////							    diff_angle = (tar_position[0].yaw - 2*PI) - 
////									             atan2(Vision_Solve_Data.ROS_y + Vision_Solve_Data.ROS_vy*timeDelay, Vision_Solve_Data.ROS_x + Vision_Solve_Data.ROS_vx*timeDelay);
////								}																
//////								assa = diff_angle;									
////							
////							if(Vision_Solve_Data.v_yaw > 0)
////							{						
////								singed = 1;
////								Vision_Solve_Data.next_armor_id = 2;           								
////							}
////							else if(Vision_Solve_Data.v_yaw < 0)
////							{
////								singed = -1;
////								Vision_Solve_Data.next_armor_id = 1; 								
////							}
////							for(int i=0;i<3;i++)                                                           //3  4
////							{
////								 if(tar_position[i].yaw<=PI)								//diff_angle为装甲板正对着的角度  
////								 {									 
////							     tar_position[i].yaw = tar_position[i].yaw ;
////								 }
////								 
////								 else tar_position[i].yaw = (tar_position[i].yaw - 2*PI) ;
////																					
////							}								
////                Vision_Solve_Data.next_armor_xw  = tar_position[Vision_Solve_Data.next_armor_id].x ;
////                Vision_Solve_Data.next_armor_yw  = tar_position[Vision_Solve_Data.next_armor_id].y ;
////                Vision_Solve_Data.next_armor_zw  = tar_position[Vision_Solve_Data.next_armor_id].z ;	
////							  Vision_Solve_Data.next_armor_yaw = tar_position[Vision_Solve_Data.next_armor_id].yaw;
////							
////							next_diff_angle = tar_position[Vision_Solve_Data.next_armor_id].yaw - Vision_Solve_Data.tar_yaw;
////							angle_of_advance = fabsf(next_diff_angle)/2.0f * fabs(Vision_Solve_Data.v_yaw/2.0f);
////							
////							if(diff_angle > (-angle_PI/2.0f - singed*angle_of_advance) && diff_angle < (angle_PI/2.0f - singed*angle_of_advance))
////							{
////								idx = 0;
////							}
////							else idx = Vision_Solve_Data.next_armor_id;

////							idx_last = idx;
//////	     if(idx_last !=0 )  //如果当前识别的装甲板与所选的板子不是同一块板就跳板
//////			 {
//////				 Tx_Vision_Data.reset_tracker = 1;
//////			 }
//////			 else  
////							Tx_Vision_Data.reset_tracker = 0;
//	
//							
//							
////**********************************************火控**********************************************  
//			 //当云台处于装甲板两端与自身的连线之间时开火	
//			 
//			        float armor_width;//装甲板的宽度
//					    if(Vision_Solve_Data.armor_id == ARMOR_HERO)
//							{
//								armor_width = 0.24f;
//							}
//							else armor_width = 0.14f;
//							
//			  float ax = tar_position[idx_last].x - 0.5f * armor_width * sin(tar_position[idx_last].yaw);//计算装甲板两端的坐标
//        float ay = tar_position[idx_last].y + 0.5f * armor_width * cos(tar_position[idx_last].yaw);
//        float bx = tar_position[idx_last].x + 0.5f * armor_width * sin(tar_position[idx_last].yaw);
//        float by = tar_position[idx_last].y - 0.5f * armor_width * cos(tar_position[idx_last].yaw);
//        float angle_a = atan2(ay, ax);//计算装甲板两端的角度
//        float angle_b = atan2(by, bx);
//			 
//        angle_fire_small =  angle_b;
//        angle_fire_big   =  angle_a;

//        
////			 if((INS.Yaw  )> (angle_fire_small/PI*180 ) && (INS.Yaw ) < (angle_fire_big/PI*180 ) && fabs(Vision_imformation.vision_pitch_set - INS.Roll) < 0.2f )//当云台处于装甲板内时开火
//			 if((INS.Yaw  )> (angle_fire_small/PI*180  ) && (INS.Yaw ) < (angle_fire_big/PI*180 ) )
//			 {
//			   Vision_Solve_Data.if_fire = 1;
//			 }
//			 else Vision_Solve_Data.if_fire = 0;
//			 
//			 angle_fire_small_ = angle_fire_small/PI*180;
//			 angle_fire_big_ = angle_fire_big/PI*180;
//			 
//			*aim_z = tar_position[idx_last].z ;
//			*aim_x = tar_position[idx_last].x ;
//			*aim_y = tar_position[idx_last].y ;
//			 
//			 
//			  
//       float temp_pitch = pitchTrajectoryCompensation((float)(sqrt((*aim_x) * (*aim_x) + (*aim_y) * (*aim_y)) - Vision_Solve_Data.s_bias),  
//	
//                                                                  (float)(*aim_z + Vision_Solve_Data.z_bias), (float)Vision_Solve_Data.current_v);
//			 
////			 pitch_ = sqrt((*aim_x) * (*aim_x) + (*aim_y) * (*aim_y)) - Vision_Solve_Data.s_bias;
//      if(temp_pitch)
//			{
//        *pitch = temp_pitch/PI * 180 - 6.4f;  //此为pitch的目标值
////				 *pitch = temp_pitch/PI * 180 - 0.0f;  //此为pitch的目标值
//			}
//		
//			if( *aim_x || *aim_y )
//			{
//        *yaw = (float)(atan2(*aim_y, *aim_x))/PI*180 +0.0f;	//此为INS.yaw的目标值	
//			}			

//           //当云台处于装甲板两端与自身的连线之间时开火	
//			 
////			        float armor_width;//装甲板的宽度
////					    if(Vision_Solve_Data.armor_id == ARMOR_HERO)
////							{
////								armor_width = 0.24f;
////							}
////							else armor_width = 0.14f;
////     
////     for(int i=0;i<4;i++)
////		{
////				if(i!=2)
////				{
////					 float ax = tar_position[i].x - 0.5f * armor_width * sin(tar_position[i].yaw);//计算装甲板两端的坐标
////					 float ay = tar_position[i].y + 0.5f * armor_width * cos(tar_position[i].yaw);
////					 float bx = tar_position[i].x + 0.5f * armor_width * sin(tar_position[i].yaw);
////					 float by = tar_position[i].y - 0.5f * armor_width * cos(tar_position[i].yaw);
////					 float angle_a = atan2(ay, ax);//计算装甲板两端的角度
////					 float angle_b = atan2(by, bx);
////				 
////					 angle_fire_small =  angle_b;
////				   angle_fire_big =  angle_a;
//// 
////					
////					 if(INS.Yaw>(angle_fire_small/PI*180) && INS.Yaw<(angle_fire_big/PI*180))//当云台处于装甲板内时开火
////					 {
////						 Vision_Solve_Data.if_fire = 1;
////						 idx = i;
////						 break;
////					 }
////				   else Vision_Solve_Data.if_fire = 0;
////				 
////			  }     
////		}			 

////		*aim_z = tar_position[idx_last].z ;
////    *aim_x = (Vision_Solve_Data.ROS_x - angle_r*cos(atan2(Vision_Solve_Data.ROS_y , Vision_Solve_Data.ROS_x ))) ;
////    *aim_y = (Vision_Solve_Data.ROS_y - angle_r*sin(atan2(Vision_Solve_Data.ROS_y , Vision_Solve_Data.ROS_x )));
////			
////		
////		 float temp_pitch = pitchTrajectoryCompensation((float)(sqrt((*aim_x) * (*aim_x) + (*aim_y) * (*aim_y)) - Vision_Solve_Data.s_bias),  
////	
////                                                                  (float)(*aim_z + Vision_Solve_Data.z_bias), (float)Vision_Solve_Data.current_v);
////			 
//////			 pitch_ = sqrt((*aim_x) * (*aim_x) + (*aim_y) * (*aim_y)) - Vision_Solve_Data.s_bias;
////      if(temp_pitch)
////			{
////        *pitch = temp_pitch/PI * 180 - pitch_error ;  //此为pitch的目标值
//////				 *pitch = temp_pitch/PI * 180 - 0;  //此为pitch的目标值
////			}
////		
////			if( *aim_x || *aim_y )
////			{
////        *yaw = (float)(atan2(*aim_y, *aim_x))/PI*180 ;	//此为INS.yaw的目标值	
////			}			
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
//	if(Rx_Vision_Data.Vision_Flag_Found == 1)
//	{
//			Vision_imformation.vision_yaw_add = Vision_imformation.vision_yaw - INS.Yaw;
//			if(Vision_imformation.vision_yaw_add > 180.0f)
//			{
//				Vision_imformation.vision_yaw_add -= 360.0f;
//			}
//			if(Vision_imformation.vision_yaw_add < -180.0f)
//			{
//				Vision_imformation.vision_yaw_add += 360.0f;
//			}
//			Vision_imformation.vision_yaw_set = (Vision_imformation.vision_yaw_add  + INS.YawTotalAngle);
////			Vision_imformation.vision_pitch_set = Vision_imformation.vision_pitch;
//			Vision_imformation.vision_pitch_set = 2.44f;
//			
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
//			if(Vision_imformation.vision_pitch_set > PITCH_MAX )
//			{
//					Vision_imformation.vision_pitch_set = PITCH_MAX;
//			}
//		  if ( Vision_imformation.vision_pitch_set < PITCH_MIN )
//		  {
//					Vision_imformation.vision_pitch_set = PITCH_MIN;
//		  }
//		  
////		 if(fabs(Vision_imformation.vision_yaw_set - INS.YawTotalAngle) < 0.2f)
////		 {
////			 Vision_Solve_Data.if_fire = 1;
////		 }
////		 else Vision_Solve_Data.if_fire = 0;

////			Vision_imformation.vision_yaw = KalmanFilter(&test_yaw,Vision_imformation.vision_yaw);
////			Vision_imformation.vision_pitch = KalmanFilter(&test_pitch,Vision_imformation.vision_pitch);
//	 }
//   else 
//   {
//			Vision_imformation.vision_yaw_set = INS.YawTotalAngle;
//			Vision_imformation.vision_pitch_set = INS.Roll;
//   }
//}



////距离
//#define PITCH_DISTANCE_1   0.13f
//#define PITCH_DISTANCE_2   0.13f
//#define PITCH_DISTANCE_3   0.13f
//#define PITCH_DISTANCE_4   0.13f
//#define PITCH_DISTANCE_5   0.13f
//#define PITCH_DISTANCE_6   0.13f
//#define PITCH_DISTANCE_7   0.13f
//#define PITCH_DISTANCE_FAULT 0.13f
////根据距离给pitch补偿
//float diatance;
//float pitch_error = 0,yaw_error = 0;;
//void distance_vision_task(void)
//{
//	diatance = fabs(sqrt((aim_x_date) * (aim_x_date) + (aim_y_date) * (aim_y_date)) - Vision_Solve_Data.s_bias);
////	  if(diatance < 5)
////		{
//	     pitch_error = 0.0339f * diatance * diatance + 0.1329f * diatance + 2.4618f;
////		}
////		else  
//	
////	else yaw_error = 1.6
////	if(diatance>=0&&diatance<1)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_1;
////	else if(diatance>=1&&diatance<2)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_2;
////	else if(diatance>=2&&diatance<3)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_3;
////	else if(diatance>=3&&diatance<4)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_4;
////	else if(diatance>=4&&diatance<5)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_5;
////	else if(diatance>=5&&diatance<6)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_6;
////  else if(diatance>=6&&diatance<7)
////		Vision_Solve_Data.z_bias = PITCH_DISTANCE_7;
////	else Vision_Solve_Data.z_bias = PITCH_DISTANCE_FAULT;
//}

