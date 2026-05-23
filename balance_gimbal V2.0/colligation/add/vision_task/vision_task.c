#include "vision_task.h"
#include "cmsis_os.h"
#include "math.h"
#include "usbd_cdc_if.h"
#include "config.h"
#include "ins_task.h"
#include "gimbal_task.h"
#include "mode_task.h"
#include "bsp_dwt.h"
#include "config.h"
#include "remote_control.h"
#include "shoot.h"
#include "CRC8_CRC16.h"
#include "bsp_transmit.h"

uint16_t wCRC_rx = 0xFFFF;//校验位初始值是0xFFFF
uint16_t wCRC_tx = 0xFFFF;
uint8_t RX_CRC[46]={0};
uint8_t TX_CRC[41]={0};
uint8_t buf[56] = {0};
//uint8_t buf[43] = {0};
Rx_Vision_Message_t Rx_Vision_Message;
Tx_Vision_Message_t Tx_Vision_Message;

Tx_Vision_ByteBit_t   Tx_Vision_ByteBit;
Rx_Vision_ByteBit_t   Rx_Vision_ByteBit;

uint32_t vision_time = 0;
float vision_delta = 0;

void StartVISIONTask(void const * argument)
{
  for(;;)
  {	
		vision_tx();
		vision_delta = DWT_GetDeltaT(&vision_time);
   	vTaskDelay(1);
  }
}


int vision_a;
/********************************************************视觉数据处理函数***********************************************************/
//视觉接受
void vision_rx(uint8_t *buff)
{
	Rx_Vision_Message.head = buff[0];
//	if(Rx_Vision_Message.head == CONST__HEAD_1)
//	{
		for(int i=0;i<4;i++)
	 {
		 Rx_Vision_Message.time_stamp.data[i] = buff[1+i];
		 Rx_Vision_Message.PITCH.data[i] = buff[1+6+i];
		 Rx_Vision_Message.YAW.data[i] = buff[1+10+i];
		 Rx_Vision_Message.target_yaw.data[i] = buff[1+14+i];
		 Rx_Vision_Message.target_pitch.data[i] = buff[1+18+i];
		 Rx_Vision_Message.enable_yaw_diff.data[i] = buff[1+22+i];
		 Rx_Vision_Message.enable_pitch_diff.data[i] = buff[1+26+i];
		 Rx_Vision_Message.v_yaw.data[i] = buff[1+30+i];
		 Rx_Vision_Message.v_pitch.data[i] = buff[1+34+i];
		 Rx_Vision_Message.a_yaw.data[i] = buff[1+38+i];
		 Rx_Vision_Message.a_pitch.data[i] = buff[1+42+i];
	 }
	  Rx_Vision_Message.appear = buff[5];
	  Rx_Vision_Message.shoot_rate = buff[6];
	  Rx_Vision_Message.detect_color = buff[1+46];
	  Rx_Vision_Message.id = buff[1+47];
	  Rx_Vision_Message.distance = buff[1+48]/10.0f;
		
//		if(mode.vision_switch_state != VISION_CLOSE)
//    {3
	   if(fabs(Rx_Vision_Message.YAW.d - INS.Yaw) >= 180.0f )
			 Rx_Vision_Message.YAW.d = INS.Yaw;
			GIMBAL.yaw_vision_tar = Rx_Vision_Message.YAW.d + INS.YawTotalAngle - INS.Yaw;
			GIMBAL.yaw_v_vision_tar = Rx_Vision_Message.v_yaw.d;
			GIMBAL.yaw_a_vision_tar = Rx_Vision_Message.a_yaw.d/100;			
	    GIMBAL.pitch_vision_tar = -Rx_Vision_Message.PITCH.d;
			GIMBAL.pitch_v_vision_tar = -Rx_Vision_Message.v_pitch.d;
			GIMBAL.pitch_a_vision_tar = -Rx_Vision_Message.a_pitch.d/100;
//    }
//    else
//    {
//      GIMBAL.yaw_vision_tar = INS.YawTotalAngle;
//			GIMBAL.yaw_v_vision_tar = 0;
//			GIMBAL.yaw_a_vision_tar = 0;			
//	    GIMBAL.pitch_vision_tar = INS.Pitch;			
//			GIMBAL.pitch_v_vision_tar = 0;
//			GIMBAL.pitch_a_vision_tar = 0;

//    }
	
		if(GIMBAL.last_yaw_vision_tar == Rx_Vision_Message.YAW.d)
		{		
		  vision_a++;
		}
		else
			vision_a=0;
		
		if(vision_a>500)
			GIMBAL.vision_block = 1;
		else
			GIMBAL.vision_block = 0;
}



//视觉发送
void vision_tx(void)
{
	//四个帧头
	Tx_Vision_Message.head = CONST__HEAD_1;
	Tx_Vision_Message.time_stamp.d = HAL_GetTick();//vision_delta;
	
	//yaw
	Tx_Vision_Message.YAW.d = INS.Yaw*0.01745f;
	//pitch
	Tx_Vision_Message.PITCH.d = INS.Pitch*0.01745f;
	//roll
  Tx_Vision_Message.ROLL.d =  INS.Roll*0.01745f;
    
  Tx_Vision_Message.ins_sum.d = 0;
	if(rc_ctrl.keyboard.key_B == 0)
	Tx_Vision_Message.YAW_v.d = 0;//INS.Gyro[2];
	else Tx_Vision_Message.YAW_v.d = 5;
	Tx_Vision_Message.PITCH_v.d = -INS.Gyro[1]; 
	Tx_Vision_Message.ROLL_v.d = INS.Gyro[0];
	
	Tx_Vision_Message.v_x.d = 0;
	Tx_Vision_Message.v_y.d = 0;  
	Tx_Vision_Message.v_z.d = 0;
	
	Tx_Vision_Message.bullet_speed.d = SHOOT.shoot_average_speed;
	//敌方颜色
//	if( robot_status.robot_id <= 9 )
//			Tx_Vision_Message.Detect_Color = CONST__RED;
//	else if( robot_status.robot_id >= 101 )
//			Tx_Vision_Message.Detect_Color = CONST__BLUE;
if( USART_Rx_data.detect_color !=  0 )
	Tx_Vision_Message.Detect_Color = USART_Rx_data.detect_color - 1;

	if(mode.vision_switch_state!=0)
	{
		if(mode.vision_switch_state == 4)
			Tx_Vision_Message.mode = 1;
		else
      Tx_Vision_Message.mode = mode.vision_switch_state-1;
	}
	else Tx_Vision_Message.mode = 0;

	buf[0] = Tx_Vision_Message.head;
	for(int i=0;i<4;i++)
 {
   buf[1+i] = Tx_Vision_Message.time_stamp.data[i];
	 buf[1+4+i] = Tx_Vision_Message.YAW.data[i];
	 buf[1+8+i] = Tx_Vision_Message.PITCH.data[i];
	 buf[1+12+i] = Tx_Vision_Message.ROLL.data[i];
	 buf[1+16+i] = Tx_Vision_Message.ins_sum.data[i];
	 buf[1+20+i] = Tx_Vision_Message.YAW_v.data[i];
	 buf[1+24+i] = Tx_Vision_Message.PITCH_v.data[i];
	 buf[1+28+i] = Tx_Vision_Message.ROLL_v.data[i];
	 buf[1+32+i] = Tx_Vision_Message.v_x.data[i];
	 buf[1+36+i] = Tx_Vision_Message.v_y.data[i];
	 buf[1+40+i] = Tx_Vision_Message.v_z.data[i];
	 buf[1+44+i] = Tx_Vision_Message.bullet_speed.data[i];
	 buf[1+48+i] = Tx_Vision_Message.controller_delay.data[i];
 }	
   buf[1+52] = Tx_Vision_Message.reset_count;
   buf[1+53] = Tx_Vision_Message.Detect_Color;
   buf[1+54] = Tx_Vision_Message.mode;
 
	CDC_Transmit_FS(buf,sizeof(buf));//usb发送
}



/***********************************************************************判断发弹*************************************************************/
//是否识别到
bool IF_DISCERN(void)
{
	if(Rx_Vision_Message.appear == 1 && GIMBAL.vision_block == 0 )
	{
	  return 1;
	}
	else 
		return 0;
}


int eeerw;
//判断是否开火
bool judge_shoot(void)
{//&& fabs(GIMBAL.pitch_vision_tar - INS.Pitch) <= (Rx_Vision_Message.enable_pitch_diff.d)
	bool res = 0;//默认不可发弹
	if(fabs(GIMBAL.yaw_vision_tar - INS.YawTotalAngle) <= (Rx_Vision_Message.enable_yaw_diff.d/1.0f)  && fabs(GIMBAL.pitch_vision_tar - INS.Pitch) <= (Rx_Vision_Message.enable_pitch_diff.d/1.0f)&& IF_DISCERN()==1 && mode.vision_switch_state == VISION_ARMOR)
	res = 1;  
	else if(IF_DISCERN()==1 && mode.vision_switch_state != VISION_ARMOR && mode.vision_switch_state != VISION_CLOSE)
	res = 1;
	else res = 0;
	eeerw = res;
	return res;
}

/****************************************************************************/
////打符识别
////是否识别到
//bool IF_DISCERN(void)
//{
//	if(Rx_Vision_Message.Vision_Flag_Found == 1 && GIMBAL.vision_block == 0 )
//	{
//	  return 1;
//	}
//	else return 0;
//}


//int eeerw;
////判断是否开火
//bool judge_shoot(void)
//{//&& fabs(GIMBAL.pitch_vision_tar - INS.Pitch) <= (Rx_Vision_Message.enable_pitch_diff.d)
//	bool res = 0;//默认不可发弹
//	if(Rx_Vision_Message.Vision_Flag_Fire ==1 && IF_DISCERN()==1)
//	res = 1;
//	else res = 0;
//	if(rc_ctrl.rc.s_l == 2&&mode.vision_switch_state == VISION_ARMOR)
//	res =0;
//	eeerw = res;
//	return res;
//}


///***********************************************************************同济标定***********************************************************************/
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

////视觉接受
//void vision_rx(uint8_t *buff)
//{
//	Rx_Vision_Message.head[0] = buff[0];
//	Rx_Vision_Message.head[1] = buff[1];
//	if(Rx_Vision_Message.head[0] == 'S' && Rx_Vision_Message.head[0] == 'P')
//	{
//		for(int i=0;i<4;i++)
//	 {
//		 Rx_Vision_Message.YAW.data[i] = buff[2+i];
//		 Rx_Vision_Message.v_yaw.data[i] = buff[2+4+i];
//		 Rx_Vision_Message.a_yaw.data[i] = buff[2+8+i];
//		 Rx_Vision_Message.PITCH.data[i] = buff[2+12+i];
//		 Rx_Vision_Message.v_pitch.data[i] = buff[2+16+i];
//		 Rx_Vision_Message.a_pitch.data[i] = buff[2+20+i];
//	 }
//		Rx_Vision_Message.crc16.data[0] = buff[2+24];
//	 		Rx_Vision_Message.crc16.data[1]= buff[2+25];
//	 	for(int j=0;j<26;j++)
//		{
//		 RX_CRC[j] = buff[j];
//		}
//		wCRC_rx = Get_CRC16_Check_Sum(RX_CRC,(float)sizeof(RX_CRC));
//   
//		
//		if(mode.vision_switch_state != VISION_CLOSE)
//    {
//			GIMBAL.yaw_vision_tar = Rx_Vision_Message.YAW.d + INS.YawTotalAngle - INS.Yaw;
//	    GIMBAL.pitch_vision_tar = Rx_Vision_Message.PITCH.d;
//    }
//    else
//    {
//      GIMBAL.yaw_vision_tar = INS.YawTotalAngle;
//	    GIMBAL.pitch_vision_tar = INS.Pitch;
//    }
//	}

//}


//int TX_OK_FLAG;
////视觉发送
//void vision_tx(void)
//{

//	
//	  Tx_Vision_Message.head[0] = 'S';
//		Tx_Vision_Message.head[1] = 'P';
//	  Tx_Vision_Message.mode = mode.vision_switch_state;
//	  Tx_Vision_Message.q[0].d = INS.q[0];
//	  Tx_Vision_Message.q[1].d = INS.q[1];
//	  Tx_Vision_Message.q[2].d = INS.q[2];
//	  Tx_Vision_Message.q[3].d = INS.q[3];
//	  Tx_Vision_Message.YAW.d = INS.Yaw*0.01745f;
//	  Tx_Vision_Message.v_yaw.d = INS.Gyro[1];
//	  Tx_Vision_Message.PITCH.d = INS.Pitch*0.01745f;
//	  Tx_Vision_Message.v_pitch.d = INS.Gyro[2];
//		Tx_Vision_Message.bullet_speed.d = 0;
//	  Tx_Vision_Message.bullet_count.d = 0;
////	  buf[0] = Tx_Vision_Message.head[0];
////	  buf[1] = Tx_Vision_Message.head[1];  
////	  buf[2] = Tx_Vision_Message.mode;
////	  for(int i=0;i<4;i++)
////	 {
////		buf[3+i] = Tx_Vision_Message.q[0].data[i];
////		buf[3+4+i] = Tx_Vision_Message.q[1].data[i];
////		buf[3+8+i] = Tx_Vision_Message.q[2].data[i];
////		buf[3+12+i] = Tx_Vision_Message.q[3].data[i];
////		buf[3+16+i] = Tx_Vision_Message.YAW.data[i];
////		buf[3+20+i] = Tx_Vision_Message.v_yaw.data[i];
////		buf[3+24+i] = Tx_Vision_Message.PITCH.data[i];
////		buf[3+28+i] = Tx_Vision_Message.v_pitch.data[i];
////		buf[3+32+i] = Tx_Vision_Message.bullet_speed.data[i];
////	 }
////	 buf[3+36] = Tx_Vision_Message.bullet_count.data[0];
////	 buf[3+37] = Tx_Vision_Message.bullet_count.data[1];
////	 	
////   for(int j=0;j<41;j++)
////	{
////	  	TX_CRC[j] = buf[j];
////	}
////		  wCRC_tx = Get_CRC16_Check_Sum(TX_CRC,(float)sizeof(TX_CRC));
////		
////		  Tx_Vision_Message.crc16.d = wCRC_tx;
////		
////      buf[3+38] = Tx_Vision_Message.crc16.data[0];
////      buf[3+39] = Tx_Vision_Message.crc16.data[1];

////      CDC_Transmit_FS(buf,sizeof(buf));
//  memcpy(buf    ,&Tx_Vision_Message.head,2);
//  memcpy(buf + 2 , &Tx_Vision_Message.mode,1);
//  memcpy(buf + 3 , &Tx_Vision_Message.q ,16);
//  memcpy(buf + 19 ,&Tx_Vision_Message.YAW  ,4 );
//  memcpy(buf + 23 ,&Tx_Vision_Message.v_yaw  ,4 );
//  memcpy(buf + 27 ,&Tx_Vision_Message.PITCH  , 4);
//  memcpy(buf + 31 ,&Tx_Vision_Message.v_pitch  ,4 );
//  memcpy(buf + 35 ,&Tx_Vision_Message.bullet_speed  ,4 );
//  memcpy(buf + 39 ,&Tx_Vision_Message.bullet_count  ,2 );
//    
//    
//        append_CRC16_check_sum(buf,43);
//    if(verify_CRC16_check_sum(buf,43))
//        TX_OK_FLAG=1;
//    else
//        TX_OK_FLAG=0;
//    CDC_Transmit_FS(buf,sizeof(buf));//usb发
//}


/****************************************************************************打符代码***********************************************************************************/
////视觉接受
//void vision_rx(uint8_t *buff)
//{
//	Rx_Vision_Message.head = buff[0];
//	Rx_Vision_Message.tail = buff[25];
////	if(buff[0] == CONST__HEAD_1 && buff[25] == CONST__TAIL)
////	{
//		Rx_Vision_Message.PITCH.data[0] = buff[1];
//		Rx_Vision_Message.PITCH.data[1] = buff[2];
//		Rx_Vision_Message.PITCH.data[2] = buff[3];
//		Rx_Vision_Message.PITCH.data[3] = buff[4];
//	
//		Rx_Vision_Message.YAW.data[0] = buff[5];
//		Rx_Vision_Message.YAW.data[1] = buff[6];
//		Rx_Vision_Message.YAW.data[2] = buff[7];
//		Rx_Vision_Message.YAW.data[3] = buff[8];		
//		
//		Rx_Vision_Message.Vision_Flag_Found = buff[9];
//		Rx_Vision_Message.Vision_Flag_Fire = buff[10];
//		Rx_Vision_Message.Vision_Flag_BIGok = buff[11];
//		
//		Rx_Vision_Message.pitch_v.data[0] = buff[12];
//		Rx_Vision_Message.pitch_v.data[1] = buff[13];
//		Rx_Vision_Message.pitch_v.data[2] = buff[14];
//		Rx_Vision_Message.pitch_v.data[3] = buff[15];
//	
//		Rx_Vision_Message.yaw_v.data[0] = buff[16];
//		Rx_Vision_Message.yaw_v.data[1] = buff[17];
//		Rx_Vision_Message.yaw_v.data[2] = buff[18];
//		Rx_Vision_Message.yaw_v.data[3] = buff[19];	
//		
//	  Rx_Vision_Message.vision_state.data[0] = buff[20];
//		Rx_Vision_Message.vision_state.data[1] = buff[21];
//		Rx_Vision_Message.vision_state.data[2] = buff[22];
//		Rx_Vision_Message.vision_state.data[3] = buff[23];
//		
////		if(mode.vision_switch_state != VISION_CLOSE)
////    {
//      Rx_Vision_Message.Yaw_add = Rx_Vision_Message.YAW.d/1000.0f - INS.Yaw;
//      Rx_Vision_Message.Pitch_add = (-Rx_Vision_Message.PITCH.d/1000.0f) - INS.Pitch;
////    }
////    else
////    {
////      Rx_Vision_Message.Yaw_add = 0;
////      Rx_Vision_Message.Pitch_add = 0;
////    }
//		
//    if (Rx_Vision_Message.Yaw_add > 180.0f)              //过零处理
//	 {
//		Rx_Vision_Message.Yaw_add = Rx_Vision_Message.Yaw_add - 360.0f;
//	 }
//	 else if (Rx_Vision_Message.Yaw_add < -180.0f)
//	 {
//		Rx_Vision_Message.Yaw_add = Rx_Vision_Message.Yaw_add + 360.0f;
//	 }
//    
//   GIMBAL.yaw_vision_tar = Rx_Vision_Message.Yaw_add + INS.YawTotalAngle;
//	 GIMBAL.pitch_vision_tar = Rx_Vision_Message.Pitch_add  + INS.Pitch;
//	 
//	 GIMBAL.yaw_v_vision_tar = Rx_Vision_Message.yaw_v.d;
//	 GIMBAL.pitch_v_vision_tar = -Rx_Vision_Message.pitch_v.d;
////	}
//	
//		if(GIMBAL.last_yaw_vision_tar == Rx_Vision_Message.YAW.d)
//		{		
//		  vision_a++;
//		}
//		else
//			vision_a=0;
//		
//		if(vision_a>500)
//			GIMBAL.vision_block = 1;
//		else
//			GIMBAL.vision_block = 0;
//}



////视觉发送
//void vision_tx(void)
//{
//	//四个帧头
//	Tx_Vision_Message.head = CONST__HEAD_1;

//	//我方颜色
////	if( robot_status.robot_id <= 9 )
////			Tx_Vision_Message.MyColor = CONST__RED;
////		else if( robot_status.robot_id >= 101 )
//			Tx_Vision_Message.MyColor = CONST__BLUE;
////		else
////			Tx_Vision_Message.MyColor = CONST__UNKNOWN;
//			
//	//视觉模式
////		if(mode.vision_switch_state == VISION_ARMOR)                      //装甲板
////		{
////			Tx_Vision_Message.VisionMode=CONST__ARMOR_PLATE;
////		}
////		else if(mode.vision_switch_state == VISION_SMALL_MECHANISM)  //顺时针
////		{
//			Tx_Vision_Message.VisionMode=CONST__SMALL_MECHANISM;
////		}
////    else if(mode.vision_switch_state == VISION_BIG_MECHANISM)         //大符
////		{
////			Tx_Vision_Message.VisionMode=CONST__BIG_MECHANISM;
////		}
////		 else if(mode.vision_switch_state == VISION_CLOSE)                //关
////		{
////			Tx_Vision_Message.VisionMode=CONST__ARMOR_PLATE;
////		} 
//	
//	//pitch
//	Tx_Vision_Message.PITCH.d = -INS.Pitch*1000.0f;
//	//yaw
//	Tx_Vision_Message.YAW.d = INS.Yaw*1000.0f;

//  Tx_Vision_Message.ROLL.d = INS.Roll*1000.0f;

//	Tx_Vision_Message.tail = CONST__TAIL;

//	buf[0] = Tx_Vision_Message.head;	
//	buf[1] = Tx_Vision_Message.MyColor;	
//	buf[2] = Tx_Vision_Message.VisionMode;//mode.vision		
//  buf[3] = Tx_Vision_Message.Big_Reset;
//	for( int i = 0;i < 4;i++ )
//	{
//		buf[i+4] = Tx_Vision_Message.ROLL.data[i];
//		buf[i+8] = Tx_Vision_Message.PITCH.data[i];
//		buf[i+12] = Tx_Vision_Message.YAW.data[i];
//	}
//	buf[17]= Tx_Vision_Message.tail;
//	CDC_Transmit_FS(buf,sizeof(buf));//usb发送
//}

