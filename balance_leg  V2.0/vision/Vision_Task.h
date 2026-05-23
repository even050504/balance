//#ifndef __VISION_TASK_H
//#define __VISION_TASK_H

//#include "struct_typedef.h"
//#include "stdbool.h"

//uint16_t Get_CRC16_Check_Sum(const uint8_t * pchMessage, uint32_t dwLength);

//#define CONST__HEAD_1                  0XA5     // 帧头A5
//#define CONST__HEAD_2                  0X5A     // 帧头5A
//#define CONST__HEAD_3                  0XB2     // 帧头B2
//#define CONST__HEAD_4                  0XB3     // 帧头B3
//#define CONST__TAIL                    0XAA     // 帧尾AA

//#define CONST__RED                     0        // 红
//#define CONST__BLUE                    1        // 蓝
//#define CONST__UNKNOWN                 2        // 未知

//// VisionMode
//#define CONST__OFF                     0        // 视觉待机
//#define CONST__ARMOR_PLATE             1        // 自瞄装甲板
//#define CONST__SMALL_MECHANISM         2        // 小能量机关
//#define CONST__BIG_MECHANISM           3        // 大能量机关

//typedef union
//{
//	float  d;
//	uint8_t data[4];
//}vision_data_float;

//typedef union{
//	uint16_t d;
//	uint8_t  data[2];
//}vision_data_u16;

//typedef __packed struct
//{
//	uint8_t  bytebit[8];
//}Rx_Vision_ByteBit_t;

//typedef __packed struct
//{
//	uint8_t  bytebit[8];
//}Tx_Vision_ByteBit_t;

//typedef struct
//{
//	int reserve : 6;
//	bool reset_tracker : 1;
//	uint8_t MyColor : 1;
//}Tx_buff_t;

//typedef struct
//{
//	 bool Vision_Flag_Found;
//	 uint8_t id;
//	 uint8_t armors_num;
//	 uint8_t reserved;
//	
//		vision_data_float xw;
//		vision_data_float yw;
//		vision_data_float zw;
//		vision_data_float tar_yaw;
//		vision_data_float vxw;
//		vision_data_float vyw;
//		vision_data_float vzw;
//		vision_data_float v_yaw;
//		vision_data_float r1;
//		vision_data_float r2;
//		vision_data_float dz;
//	  vision_data_u16 checksum_rx;
//	
////	  uint8_t if_vision_change;
////	  uint8_t flag_fire;
////	  vision_data_float flag_ready;
////	  vision_data_float vision_yaw;
////		vision_data_float vision_pitch;
//	
//}Rx_Vision_Data_t;

//typedef struct
//{
//	 uint8_t head_1;                 
//	 uint8_t MyColor;
//	 bool reset_tracker;
//	 uint8_t reserved;
//	
//		vision_data_float ROLL;
//		vision_data_float PITCH;
//		vision_data_float YAW;
//		vision_data_float aim_x;
//		vision_data_float aim_y;
//		vision_data_float aim_z;
//	  vision_data_u16 checksum_tx;
//	
//	  vision_data_u16 vision_mode;
//	  uint8_t Big_Reset;
//	
//}Tx_Vision_Data_t;


//enum ARMOR_ID                   //装甲板类型  0-outpost 6-guard 7-base                             
//{                               //1-英雄 2-工程 3-4-5-步兵 
//    ARMOR_OUTPOST = 0,
//    ARMOR_HERO = 1,
//    ARMOR_ENGINEER = 2,
//    ARMOR_INFANTRY3 = 3,
//    ARMOR_INFANTRY4 = 4,
//    ARMOR_INFANTRY5 = 5,
//    ARMOR_GUARD = 6,
//    ARMOR_BASE = 7
//};

//enum ARMOR_NUM                //装甲板数字  2-balance 3-outpost 4-normal
//{
//    ARMOR_NUM_BALANCE = 2,
//    ARMOR_NUM_OUTPOST = 3,
//    ARMOR_NUM_NORMAL = 4
//};

//enum BULLET_TYPE              //子弹类型
//{
//    BULLET_17 = 0,
//    BULLET_42 = 1
//};


////设置参数
//typedef struct
//{
//    float k;             //弹道系数

//    //自身参数
//    enum BULLET_TYPE bullet_type;  //自身机器人类型 0-步兵 1-英雄
//    float current_v;      //当前弹速
//    float current_pitch;  //当前pitch
//    float current_yaw;    //当前yaw

//    //目标参数
//	  int if_fire;
//    float ROS_x;             //ROS坐标系下的x
//    float ROS_y;             //ROS坐标系下的y
//    float ROS_z;             //ROS坐标系下的z
//    float ROS_vx;            //ROS坐标系下的vx
//    float ROS_vy;            //ROS坐标系下的vy
//    float ROS_vz;            //ROS坐标系下的vz
//    float tar_yaw;        //目标yaw
//    float v_yaw;          //目标小陀螺速度（逆时针为正）
//    float r1;             //目标中心到前后装甲板的距离
//    float r2;             //目标中心到左右装甲板的距离
//    float dz;             //另一对装甲板的相对于被跟踪装甲板的高度差
//    float bias_time;        //代码发弹延时
//    float s_bias;         //枪口前推的距离
//    float z_bias;         //yaw轴电机到枪口水平面的垂直距离
//		float last_aim_xw;    //上次ROS坐标系下的x
//		float last_aim_yw;    //上次ROS坐标系下的y
//		float last_aim_zw;    //上次ROS坐标系下的z
//		float next_armor_xw;  //ROS坐标系下的下块板子x
//		float next_armor_yw;  //ROS坐标系下的下块板子y
//		float next_armor_zw;  //ROS坐标系下的下块板子z
//		float next_armor_yaw;
//		int next_armor_id;
//    enum ARMOR_ID armor_id;     //装甲板类型  0-outpost 6-guard 7-base
//                                //1-英雄 2-工程 3-4-5-步兵 
//    enum ARMOR_NUM armor_num;   //装甲板数字  2-balance 3-outpost 4-normal
//		
//}Vision_Solve_Data_t;;

//typedef struct
//{
//	float vision_yaw;
//  float vision_pitch;
//  float vision_yaw_add;
//	
//	
//	float vision_yaw_set;
//  float vision_pitch_set;
//	
//}Vision_imformation_t;

////用于存储目标装甲板的信息
//struct tar_pos
//{
//    float x;           //装甲板在世界坐标系下的x
//    float y;           //装甲板在世界坐标系下的y
//    float z;           //装甲板在世界坐标系下的z
//    float yaw;         //装甲板坐标系相对于世界坐标系的yaw角
//};


//extern Rx_Vision_Data_t Rx_Vision_Data;
//extern Tx_Vision_Data_t Tx_Vision_Data;

//extern Tx_Vision_ByteBit_t   Tx_Vision_ByteBit;
//extern Rx_Vision_ByteBit_t   Rx_Vision_ByteBit;

//extern Tx_buff_t Tx_buff;

//extern Vision_Solve_Data_t Vision_Solve_Data;
//extern Vision_imformation_t Vision_imformation;
//extern float aim_x_date ,
//		  aim_y_date ,
//			aim_z_date ;
//extern float fly_t,qr1,qr2,qr3,qr4,qr5,qr6,qr7,qr8,qr9,qr10,qr11,qr12;
//extern float diatance;
//extern float pitch_error,yaw_error;
//extern int idx_;

//extern float angle_fire_big_,angle_fire_small_;

//void distance_vision_task(void);

//void Vision_TASK(void const * argument);

//void Vision_Kalman_Init(void);
//void Vision_RX_Data_Handle(uint8_t *buff);
//void Vision_TX_Data_Handle(Tx_Vision_Data_t *data);
//void Vision_Send_Data(void);

////void SolveTrajectory_assign(void);
//float monoDirectionalAirResistanceModel(float s, float v, float angle);
//float pitchTrajectoryCompensation(float s, float z, float v);
//void autoSolveTrajectory(float *pitch, float *yaw, float *aim_x, float *aim_y, float *aim_z);
//void Kalman_End_Handle(void);

//void Vision_Kalman_Init(void);
//void Vision_Data_Handle(void);




//#endif
