#include "UI_typedef.h"
#include "referee.h"
#include "usart.h"
#include "CRC8_CRC16.h"
#include "stdarg.h"

unsigned char UI_Seq;	//包序号

uint16_t Robot_ID    = 0;   // 机器人ID  见头文件
uint16_t Cilent_ID   = 0;   // 客户端ID  见头文件

// 设置UI的发送id（由裁判系统反馈数据）
void UI_Set_ID(void)
{
	// robot_status反应机器人性能体系数据 详见REFEREE.H
    Robot_ID = robot_status.robot_id;
	Cilent_ID = Robot_ID + 0x0100;
}


/************************************************绘制浮点型数据*******************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
			#define UI_Graph_NoOperate   0    //空操作
			#define UI_Graph_ADD         1    //增加
			#define UI_Graph_Change      2    //修改
			#define UI_Graph_Del         3    //删除
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
			#define UI_Color_Main         0  //红蓝主色
			#define UI_Color_Yellow       1  //黄色
			#define UI_Color_Green        2  //绿色
			#define UI_Color_Orange       3  //橙色
			#define UI_Color_Purplish_red 4  //紫红色
			#define UI_Color_Pink         5  //粉色
			#define UI_Color_Cyan         6  //青色
			#define UI_Color_Black        7  //黑色
			#define UI_Color_White        8  //白色
        Graph_Size     字号
        Graph_Digit    小数位数   0~3
        Graph_Width    图形线宽
        Start_x、Start_x    开始坐标
        Graph_Float   要显示的变量 float 32位浮点数
**********************************************************************************************************/
      
void Float_Draw(FloInt_Data_t *image,
	            char imagename[3],
			    uint32_t Graph_Operate,
				uint32_t Graph_Layer,
				uint32_t Graph_Color,
				uint32_t Graph_Size,
				uint32_t Graph_Digit,
				uint32_t Graph_Width,
				uint32_t Start_x,
				uint32_t Start_y,
				float Graph_Float)
{
	int i;

	for(i=0;i<3&&imagename[i]!='\0';i++)
		image->graphic_name[i]=imagename[i];
	image->operate_tpye = Graph_Operate;
	image->graphic_tpye = UI_Graph_Float;
	image->layer = Graph_Layer;
	image->color = Graph_Color;
	image->start_angle = Graph_Size;
	image->end_angle = Graph_Digit;
	
	image->width = Graph_Width;
	image->start_x = Start_x;
	image->start_y = Start_y;

	image->graph_FloInt = (int32_t)(Graph_Float*1000);
}

/************************************************绘制圆弧*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
			#define UI_Graph_NoOperate   0    //空操作
			#define UI_Graph_ADD         1    //增加
			#define UI_Graph_Change      2    //修改
			#define UI_Graph_Del         3    //删除
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
			#define UI_Color_Main         0  //红蓝主色
			#define UI_Color_Yellow       1  //黄色
			#define UI_Color_Green        2  //绿色
			#define UI_Color_Orange       3  //橙色
			#define UI_Color_Purplish_red 4  //紫红色
			#define UI_Color_Pink         5  //粉色
			#define UI_Color_Cyan         6  //青色
			#define UI_Color_Black        7  //黑色
			#define UI_Color_White        8  //白色
        Graph_Width    图形线宽
        Graph_StartAngle,Graph_EndAngle    开始，终止角度   0~360
        Start_y,Start_y    圆心坐标
        x_Length,y_Length   x,y方向上轴长，参考椭圆
**********************************************************************************************************/
void Arc_Draw(Graph_Data_t *image,
	          char imagename[3],
			  uint32_t Graph_Operate,
			  uint32_t Graph_Layer,
			  uint32_t Graph_Color,
			  uint32_t Graph_Width,
			  uint32_t Graph_StartAngle,
			  uint32_t Graph_EndAngle,
			  uint32_t Start_x,
			  uint32_t Start_y,
			  uint32_t x_Length,
			  uint32_t y_Length)
{
	int i;

	for(i=0;i<3&&imagename[i]!='\0';i++)
		image->graphic_name[i]=imagename[i];
	image->operate_tpye = Graph_Operate;
	image->graphic_tpye = UI_Graph_Arc;
	image->layer = Graph_Layer;
	image->color = Graph_Color;
	image->start_angle = Graph_StartAngle;
	image->end_angle = Graph_EndAngle;
	
	image->width = Graph_Width;
	image->start_x = Start_x;
	image->start_y = Start_y;

	image->radius = 0;
	image->end_x = x_Length;
	image->end_y = y_Length;
}






/*******************************UI字符推送函数*********************************
**参数： msg ui_string_frame_t* 数据
******************************************************************************/
void ui_proc_string_frame(ui_string_frame_t *msg) 
{
	uint8_t data_pack[60] = {0};	// 5+2+（45+6）+2 = 60
	
// frame_header		5byte
    msg->frame_header.SOF = 0xA5;
    msg->frame_header.data_length = 51;	// 数据段45+数据段头结构6
    msg->frame_header.seq = UI_Seq++;
	memcpy(data_pack, &msg->frame_header, 5);
    append_CRC8_check_sum(data_pack, 5);
	
// cmd_id			2byte	
    msg->cmd_id = 0x0301;	
	memcpy(data_pack + 5, &msg->cmd_id, 2);
	
// data（此处仅指机器人交互数据的数据段）	nbyte
	/* 数据段头结构 */ 
    msg->data_header.sub_id = 0x0110;			// 子内容id--推送字符
    msg->data_header.send_id = Robot_ID;		// 发送者id--车体
    msg->data_header.recv_id = Cilent_ID;	// 接受者id--客户端
	memcpy(data_pack + 7, &msg->data_header, 6);
	/* 内容数据段 */
//    msg->option.str_length = strlen(msg->option.string);	// 字符长度
	memcpy(data_pack + 13, &msg->option, 45);
	
// frame_tail	2byte CRC16，整包校验
    append_CRC16_check_sum(data_pack, UI_Char_byte);
	
	HAL_UART_Transmit(&huart7, data_pack, 60, 100);
}



/************************UI推送函数（使更改生效）*********************************
**参数： cnt   图形个数   （1、2、5、7）
         ...   图形变量参数

Tips：：该函数只能推送1，2，5，7个图形，其他数目协议未涉及
*******************************************************************************/
int ui_proc_image_frame(int cnt,...)
{
	va_list ap;
	va_start(ap,cnt);
	
// frame_header		5byte
	UI_frame_header_t frame_header;
    frame_header.SOF = 0xA5;
    //frame_header.data_length
    frame_header.seq = UI_Seq++;
    //CRC8
	
// cmd_id			2byte
	uint16_t cmd_id; 		// 此处为0x0301
    cmd_id = 0x0301;	
	
// data（此处仅指机器人交互数据的数据段）	nbyte
	/* 数据段头结构 */ 
	UI_data_header_t	data_header;
    //data_header.sub_id
    data_header.send_id = Robot_ID;		// 发送者id--车体
    data_header.recv_id = Cilent_ID;	// 接受者id--客户端
	/* 内容数据段 */
	Graph_Data_t	imageData;
	
// frame_tail	2byte CRC16，整包校验
    //CRC16
	
	switch(cnt)
	{
		case 1:
		{
			data_header.sub_id = UI_Data_ID_Draw1;	// 操作为绘制1个图形
			uint8_t data_pack1[UI_Graph1_byte] = {0};
			
			frame_header.data_length = UI_Graph1_byte - 9;
			memcpy(data_pack1, &frame_header, 5);
			append_CRC8_check_sum(data_pack1,5);
			
			memcpy(data_pack1 + 5, &cmd_id, 2);
			
			memcpy(data_pack1 + 7, &data_header, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack1+13, &imageData, 15);
			}
			append_CRC16_check_sum(data_pack1, UI_Graph1_byte);
			HAL_UART_Transmit(&huart7, data_pack1, UI_Graph1_byte,100000);
			break;
		}
		case 2:
		{
			data_header.sub_id = UI_Data_ID_Draw2;
			uint8_t data_pack2[UI_Graph2_byte] = {0};
			
			frame_header.data_length = UI_Graph2_byte - 9;
			memcpy(data_pack2, &frame_header, 5);
			append_CRC8_check_sum(data_pack2,5);
			
			memcpy(data_pack2 + 5, &cmd_id, 2);
			
			memcpy(data_pack2 + 7, &data_header, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack2+13+15*i, &imageData, 15);
			}
			append_CRC16_check_sum(data_pack2, UI_Graph2_byte);
			HAL_UART_Transmit(&huart7, data_pack2, UI_Graph2_byte,100000);
			break;
		}
		case 5:
		{
			data_header.sub_id = UI_Data_ID_Draw5;
			uint8_t data_pack5[UI_Graph5_byte] = {0};
			
			frame_header.data_length = UI_Graph5_byte - 9;
			memcpy(data_pack5, &frame_header, 5);
			append_CRC8_check_sum(data_pack5,5);
			
			memcpy(data_pack5 + 5, &cmd_id, 2);
			
			memcpy(data_pack5 + 7, &data_header, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack5+13+15*i, &imageData, 15);
			}
			
			append_CRC16_check_sum(data_pack5, UI_Graph5_byte);
			HAL_UART_Transmit(&huart7, data_pack5, UI_Graph5_byte,100000);
			break;
		}
		case 7:
		{
			data_header.sub_id = UI_Data_ID_Draw7;
			uint8_t data_pack7[UI_Graph7_byte] = {0};
			
			frame_header.data_length = UI_Graph7_byte - 9;
			memcpy(data_pack7, &frame_header, 5);
			append_CRC8_check_sum(data_pack7,5);
			
			memcpy(data_pack7 + 5, &cmd_id, 2);
			
			memcpy(data_pack7 + 7, &data_header, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack7+13+15*i, &imageData, 15);
			}
			
			append_CRC16_check_sum(data_pack7, UI_Graph7_byte);
			HAL_UART_Transmit(&huart7, data_pack7, UI_Graph7_byte,100000);
			break;
		}
		
		default:
			break;
	}
   return 0 ;
}


/************************************************UI推送函数（使更改生效）*********************************
**参数： cnt   图形个数   （1、2、5、7）
         ...   图形变量参数

Tips：：该函数只能推送1，2，5，7个图形，其他数目协议未涉及
**********************************************************************************************************/

int UI_SendGraph(int cnt,...)
{
	UI_Datahead_t UI_Datahead;
	Graph_Data_t imageData;
	uint16_t CMD_ID;
	
	va_list ap;
	va_start(ap,cnt);
	
	UI_Datahead.UI_Packhead.SOF = UI_SOF;
	// UI_Datahead.UI_Packhead.Data_Length
	UI_Datahead.UI_Packhead.Seq = UI_Seq;
	// CRC8
	
	CMD_ID = UI_CMD_Robo_Exchange;
	
	// UI_Datahead.UI_Data_Operate.Data_ID
	UI_Datahead.UI_Data_Operate.Sender_ID = Robot_ID;
	UI_Datahead.UI_Data_Operate.Receiver_ID = Cilent_ID;
	
	switch(cnt)
	{
		case 1:
			UI_Datahead.UI_Data_Operate.Data_ID=UI_Data_ID_Draw1;
			uint8_t data_pack1[UI_Graph1_byte] = {0};
			UI_Datahead.UI_Packhead.Data_Length = UI_Graph1_byte - 9;
			memcpy(data_pack1, &UI_Datahead.UI_Packhead, 5);
			append_CRC8_check_sum(data_pack1,5);
			memcpy(data_pack1 + 5, &CMD_ID, 2);
			memcpy(data_pack1 + 7, &UI_Datahead.UI_Data_Operate, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack1+13, &imageData, 15);
			}
			
			append_CRC16_check_sum(data_pack1, UI_Graph1_byte);
			HAL_UART_Transmit(&huart7, data_pack1, UI_Graph1_byte,100000);
			
			break;
		case 2:
			UI_Datahead.UI_Data_Operate.Data_ID=UI_Data_ID_Draw2;
			uint8_t data_pack2[UI_Graph2_byte] = {0};
			UI_Datahead.UI_Packhead.Data_Length = UI_Graph2_byte - 9;
			memcpy(data_pack2, &UI_Datahead.UI_Packhead, 5);
			append_CRC8_check_sum(data_pack2,5);
			memcpy(data_pack2 + 5, &CMD_ID, 2);
			memcpy(data_pack2 + 7, &UI_Datahead.UI_Data_Operate, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack2+13+15*i, &imageData, 15);
			}
			
			append_CRC16_check_sum(data_pack2, UI_Graph2_byte);
			HAL_UART_Transmit(&huart7, data_pack2, UI_Graph2_byte,100000);
			
			break;
		case 5:
			UI_Datahead.UI_Data_Operate.Data_ID=UI_Data_ID_Draw5;
			uint8_t data_pack5[UI_Graph5_byte] = {0};
			UI_Datahead.UI_Packhead.Data_Length = UI_Graph5_byte - 9;
			memcpy(data_pack5, &UI_Datahead.UI_Packhead, 5);
			append_CRC8_check_sum(data_pack5,5);
			memcpy(data_pack5 + 5, &CMD_ID, 2);
			memcpy(data_pack5 + 7, &UI_Datahead.UI_Data_Operate, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack5+13+15*i, &imageData, 15);
			}
			
			append_CRC16_check_sum(data_pack5, UI_Graph5_byte);
			HAL_UART_Transmit(&huart7, data_pack5, UI_Graph5_byte,100000);
			
			break;
		case 7:
			UI_Datahead.UI_Data_Operate.Data_ID=UI_Data_ID_Draw7;
			uint8_t data_pack7[UI_Graph7_byte] = {0};
			UI_Datahead.UI_Packhead.Data_Length = UI_Graph7_byte - 9;
			memcpy(data_pack7, &UI_Datahead.UI_Packhead, 5);
			append_CRC8_check_sum(data_pack7,5);
			memcpy(data_pack7 + 5, &CMD_ID, 2);
			memcpy(data_pack7 + 7, &UI_Datahead.UI_Data_Operate, 6);
			
			for(int i = 0;i < cnt;i++)
			{
				imageData=va_arg(ap,Graph_Data_t);
				memcpy(data_pack7+13+15*i, &imageData, 15);
			}
			
			append_CRC16_check_sum(data_pack7, UI_Graph7_byte);
			HAL_UART_Transmit(&huart7, data_pack7, UI_Graph7_byte,100000);
			
			break;
			
		default:
			break;
	}
	return 0 ;
	UI_Seq++;
}

