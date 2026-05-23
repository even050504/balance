#ifndef UI_TYPEDEF_H
#define UI_TYPEDEF_H

#include "string.h"
#include "struct_typedef.h"

#define NULL 0

#define UI_Datasame_byte    15
#define UI_Del_byte         17    // 2+15
#define UI_Graph1_byte      30    // 15+15
#define UI_Graph2_byte      45    // 30+15
#define UI_Graph5_byte      90    // 75+15
#define UI_Graph7_byte      120   // 105+15
#define UI_Char_byte        60    // 45+15
#define UI_Sentry_byte      19    // 4+15
#define UI_RADAR_byte       16    // 1+15

/****************************开始标志*********************/
#define UI_SOF 0xA5
/****************************CMD_ID数据********************/
#define UI_CMD_Robo_Exchange 0x0301    
/****************************内容ID数据********************/
#define UI_Data_ID_Del      0x100  // 选手端删除图层
#define UI_Data_ID_Draw1    0x101  // 选手端绘制一个图形
#define UI_Data_ID_Draw2    0x102  // 选手端绘制两个图形
#define UI_Data_ID_Draw5    0x103  // 选手端绘制五个图形
#define UI_Data_ID_Draw7    0x104  // 选手端绘制七个图形
#define UI_Data_ID_DrawChar 0x110  // 选手端绘制字符图形
#define UI_Data_SENTRY_CMD  0x120  // 哨兵自主决策指令
#define UI_Data_RADAR_CMD   0x121  // 雷达自主决策指令
/************************红方机器人ID***********************/
#define UI_Data_RobotID_RHero      1  //红方英雄
#define UI_Data_RobotID_REngineer  2  //红方工程
#define UI_Data_RobotID_RStandard1 3  //红方步兵
#define UI_Data_RobotID_RStandard2 4  //红方步兵
#define UI_Data_RobotID_RStandard3 5  //红方步兵
#define UI_Data_RobotID_RAerial    6  //红方空中
#define UI_Data_RobotID_RSentry    7  //红方哨兵
#define UI_Data_RobotID_RDart      8  //红方飞镖
#define UI_Data_RobotID_RRadar     9  //红方雷达
#define UI_Data_RobotID_ROutpost   10 //红方前哨站
#define UI_Data_RobotID_RBase      11 //红方基地
/************************蓝方机器人ID***********************/
#define UI_Data_RobotID_BHero      101  //蓝方英雄
#define UI_Data_RobotID_BEngineer  102  //蓝方工程
#define UI_Data_RobotID_BStandard1 103  //蓝方步兵
#define UI_Data_RobotID_BStandard2 104  //蓝方步兵
#define UI_Data_RobotID_BStandard3 105  //蓝方步兵
#define UI_Data_RobotID_BAerial    106  //蓝方空中
#define UI_Data_RobotID_BSentry    107  //蓝方哨兵
#define UI_Data_RobotID_BDart      108  //红方飞镖
#define UI_Data_RobotID_BRadar     109  //蓝方雷达
#define UI_Data_RobotID_BOutpost   110  //蓝方前哨站
#define UI_Data_RobotID_BBase      111  //蓝方基地
/**************************红方选手端ID**********************/
#define UI_Data_CilentID_RHero      0x0101  //红方英雄选手端
#define UI_Data_CilentID_REngineer  0x0102  //红方工程选手端
#define UI_Data_CilentID_RStandard1 0x0103  //红方步兵选手端
#define UI_Data_CilentID_RStandard2 0x0104  //红方步兵选手端
#define UI_Data_CilentID_RStandard3 0x0105  //红方步兵选手端
#define UI_Data_CilentID_RAerial    0x0106  //红方空中选手端
/***************************蓝方选手端ID*********************/
#define UI_Data_CilentID_BHero      0x0165  //蓝方英雄选手端
#define UI_Data_CilentID_BEngineer  0x0166  //蓝方工程选手端
#define UI_Data_CilentID_BStandard1 0x0167  //蓝方步兵选手端
#define UI_Data_CilentID_BStandard2 0x0168  //蓝方步兵选手端
#define UI_Data_CilentID_BStandard3 0x0169  //蓝方步兵选手端
#define UI_Data_CilentID_BAerial    0x016A  //蓝方空中选手端
/*************************裁判系统服务器ID*******************/
#define REFEREE_ServerID    0x8080  // 裁判系统服务器（用于哨兵和雷达自主决策指令）
/***************************删除操作**********************************/
#define UI_Data_Del_NoOperate 0  //空操作
#define UI_Data_Del_Layer     1  //删除图层
#define UI_Data_Del_ALL       2  //删除所有
/***************************图形配置参数__图形操作********************/
#define UI_Graph_NoOperate   0    //空操作
#define UI_Graph_ADD         1    //增加
#define UI_Graph_Change      2    //修改
#define UI_Graph_Del         3    //删除
/***************************图形配置参数__图形类型********************/
#define UI_Graph_Line      0     //直线
#define UI_Graph_Rectangle 1     //矩形
#define UI_Graph_Circle    2     //正圆
#define UI_Graph_Ellipse   3     //椭圆
#define UI_Graph_Arc       4     //圆弧
#define UI_Graph_Float     5     //浮点型
#define UI_Graph_Int       6     //整型数
#define UI_Graph_Char      7     //字符
/***************************图形配置参数__图形颜色********************/
#define UI_Color_Main         0  //红/蓝(己方颜色)
#define UI_Color_Yellow       1  //黄色
#define UI_Color_Green        2  //绿色
#define UI_Color_Orange       3  //橙色
#define UI_Color_Purplish_red 4  //紫红色
#define UI_Color_Pink         5  //粉色
#define UI_Color_Cyan         6  //青色
#define UI_Color_Black        7  //黑色
#define UI_Color_White        8  //白色


// 直线绘制参数
//#pragma pack(push, 1) // 将当前对齐方式保存到栈中，并设置为1字节对齐
typedef __packed struct {
    uint8_t figure_name[3];
    uint32_t operate_tpyel: 3;
    uint32_t figure_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t _a: 9;
    uint32_t _b: 9;
    uint32_t width: 10;
    uint32_t start_x: 11;	// 起点x坐标
    uint32_t start_y: 11;	// 起点y坐标
    uint32_t _c: 10;
    uint32_t end_x: 11;		// 终点x坐标
    uint32_t end_y: 11;		// 终点y坐标
} ui_interface_line_t;

// 矩形绘制参数
typedef __packed struct {
    uint8_t figure_name[3];
    uint32_t operate_tpyel: 3;
    uint32_t figure_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t _a: 9;
    uint32_t _b: 9;
    uint32_t width: 10;
    uint32_t start_x: 11;	// 起点x坐标
    uint32_t start_y: 11;	// 起点y坐标
    uint32_t _c: 10;
    uint32_t other_x: 11;	// 对角顶点x坐标
    uint32_t other_y: 11;	// 对角顶点y坐标
} ui_interface_rectangle_t;

// 正圆绘制参数
typedef __packed struct {
    uint8_t figure_name[3];
    uint32_t operate_tpyel: 3;
    uint32_t figure_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t _a: 9;
    uint32_t _b: 9;
    uint32_t width: 10;
    uint32_t start_x: 11;	// 圆心x坐标
    uint32_t start_y: 11;	// 圆心y坐标
    uint32_t radius: 10;	// 半径长度
    uint32_t _d: 11;
    uint32_t _e: 11;
} ui_interface_round_t;

// 椭圆绘制参数
typedef __packed struct {
    uint8_t figure_name[3];
    uint32_t operate_tpyel: 3;
    uint32_t figure_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t _a: 9;
    uint32_t _b: 9;
    uint32_t width: 10;
    uint32_t start_x: 11;	// 圆心x坐标
    uint32_t start_y: 11;	// 圆心y坐标
    uint32_t _c: 10;	
    uint32_t x_length: 11;	// x半轴长度
    uint32_t y_length: 11;	// y半轴长度
} ui_interface_elliptical_t;

// 圆弧绘制参数
typedef __packed struct {
    uint8_t figure_name[3];
    uint32_t operate_tpyel: 3;
    uint32_t figure_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t start_angle: 9;// 起始角度
    uint32_t end_angle: 9;	// 终止角度
    uint32_t width: 10;
    uint32_t start_x: 11;	// 圆心x坐标
    uint32_t start_y: 11;	// 圆心y坐标
    uint32_t _c: 10;	
    uint32_t x_length: 11;	// x半轴长度
    uint32_t y_length: 11;	// y半轴长度
} ui_interface_arc_t;

//#pragma pack(push, 1) // 将当前对齐方式保存到栈中，并设置为1字节对齐
typedef __packed struct
{ 
	uint8_t figure_name[3]; 
	uint32_t operate_tpyel:3; 
	uint32_t graphic_tpye:3; 
	uint32_t layer:4; 
	uint32_t color:4; 
	uint32_t _a:9;
	uint32_t _b:9;
	uint32_t width:10; 
	uint32_t start_x:11; 
	uint32_t start_y:11;
	uint32_t _c:10; 
	uint32_t _d:11; 
	uint32_t _e:11;    
} Graph_Data_t_gong;	// 通用版图形参数



typedef __packed struct
{ 
	uint8_t graphic_name[3]; 
	uint32_t operate_tpye:3; 
	uint32_t graphic_tpye:3; 
	uint32_t layer:4; 
	uint32_t color:4; 
	uint32_t start_angle:9;
	uint32_t end_angle:9;
	uint32_t width:10; 
	uint32_t start_x:11; 
	uint32_t start_y:11;
	uint32_t radius:10; 
	uint32_t end_x:11; 
	uint32_t end_y:11;              //图形数据
} Graph_Data_t;
// 浮点数绘制参数
typedef __packed struct 
{
    uint8_t figure_name[3];		
    uint32_t operate_tpyel: 3;	
    uint32_t figure_tpye: 3;	
    uint32_t layer: 4;			
    uint32_t color: 4;			
    uint32_t font_size: 9;	// 字体大小
    uint32_t _b: 9;			// 无作用
    uint32_t width: 10;
    uint32_t start_x: 11;	// 起点x坐标
    uint32_t start_y: 11;	// 起点y坐标
    int32_t number;			// 该值除以1000即为实际显示值
} ui_interface_floatnumber_t;


typedef __packed struct
{ 
   uint8_t graphic_name[3]; 
   uint32_t operate_tpye:3; 
   uint32_t graphic_tpye:3; 
   uint32_t layer:4; 
   uint32_t color:4; 
   uint32_t start_angle:9;
   uint32_t end_angle:9;
   uint32_t width:10; 
   uint32_t start_x:11; 
   uint32_t start_y:11;
   int32_t graph_FloInt;              //浮点数据,整型数据
} FloInt_Data_t;




// 整型数绘制参数
typedef __packed struct 
{
    uint8_t figure_name[3];		
    uint32_t operate_tpyel: 3;	
    uint32_t figure_tpye: 3;	
    uint32_t layer: 4;			
    uint32_t color: 4;			
    uint32_t font_size: 9;		// 字体大小
    uint32_t _b: 9;
    uint32_t width: 10;
    uint32_t start_x: 11;	// 起点x坐标
    uint32_t start_y: 11;	// 起点y坐标
    int32_t number;			// 32位整型数 int32_t
} ui_interface_intnumber_t;




// 字符绘制参数
typedef __packed struct {
    uint8_t figure_name[3];
    uint32_t operate_tpyel: 3;
    uint32_t figure_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t font_size: 9;	// 字体大小
    uint32_t str_length: 9;	// 字符长度
    uint32_t width: 10;
    uint32_t start_x: 11;
    uint32_t start_y: 11;
    uint32_t _c: 10;
    uint32_t _d: 11;
    uint32_t _e: 11;
    char string[30];
} ui_interface_string_t;




typedef __packed struct
{
	uint8_t SOF;	 	// 数据帧起始字节,固定0xA5
    uint16_t data_length;	// 数据帧中data的长度
    char seq;			// 包序号
//	uint8_t crc8;			// 帧头CRC8校验
} UI_frame_header_t; 	// 帧头

typedef __packed struct
{
	uint16_t sub_id;	// 内容id
    uint16_t send_id;	// 发送者id（与车体自身id匹配）
	uint16_t recv_id;	// 接受者id
} UI_data_header_t;  	// 数据段头结构

// 字符推送 -- 选手端绘制字符图形
typedef struct 
{
// frame_header		5byte
    UI_frame_header_t frame_header;
	
// cmd_id			2byte
    uint16_t cmd_id; 		// 此处为0x0301
	
// data（此处仅指机器人交互数据的数据段）	nbyte
	/* 数据段头结构 */ 
	UI_data_header_t	data_header;
	/* 内容数据段 */
	ui_interface_string_t option;
	
// frame_tail	2byte CRC16，整包校验
// uint16_t crc16;
} ui_string_frame_t;

// 设置UI的发送id（由裁判系统反馈数据）
void UI_Set_ID(void);
/*******************************UI字符推送函数*********************************
**参数： msg ui_string_frame_t* 数据
******************************************************************************/
void ui_proc_string_frame(ui_string_frame_t *msg) ;
/************************UI推送函数（使更改生效）*********************************
**参数： cnt   图形个数   （1、2、5、7）
         ...   图形变量参数

Tips：：该函数只能推送1，2，5，7个图形，其他数目协议未涉及
*******************************************************************************/
int ui_proc_image_frame(int cnt,...);
/************************************************绘制浮点型数据*******************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
        Graph_Size     字号
        Graph_Digit    小数位数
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
				float Graph_Float);


				 
/************************************************绘制圆弧*************************************************
**参数：*image Graph_Data类型变量指针，用于存放图形数据
        imagename[3]   图片名称，用于标识更改
        Graph_Operate   图片操作，见头文件
        Graph_Layer    图层0-9
        Graph_Color    图形颜色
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
			  uint32_t y_Length);
	
typedef __packed struct
{
   uint8_t SOF;                    //起始字节,固定0xA5
   uint16_t Data_Length;           //帧数据长度
   uint8_t Seq;                    //包序号
   uint8_t CRC8;                   //CRC8校验值
} UI_Packhead_t;             //帧头

typedef __packed struct
{
   uint16_t Data_ID;               //内容ID
   uint16_t Sender_ID;             //发送者ID
   uint16_t Receiver_ID;           //接收者ID
} UI_Data_Operate_t;         //操作定义帧

typedef __packed struct
{
   uint8_t Delete_Operate;         //图形操作
   uint8_t Layer;                  //图层数
} UI_Data_Delete_t;          //删除图层帧
						
						
typedef __packed struct
{
	UI_Packhead_t UI_Packhead;
	// cmd_id
	UI_Data_Operate_t UI_Data_Operate;
	// 内容数据段
	uint16_t frame_tail;
} UI_Datahead_t;

int UI_SendGraph(int cnt,...);

#endif


