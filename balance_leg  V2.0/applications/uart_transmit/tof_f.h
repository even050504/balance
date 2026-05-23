#ifndef TOF_F
#define TOF_F 
#include "struct_typedef.h"

/*TOFSense/TOFSense-P/PS/F/FP等型号的解包数据结构体*/
typedef struct {
	uint8_t ID;

	float dis;					//解包后的距离数据
	uint8_t status;				//解包后的信号状态指示
	uint16_t signal_strength;	//解包后的信号强度
}Tofsense;

/*TOFSenseM/MS型号的解包数据结构体*/
typedef struct {
	uint8_t pixel_count;		//8x8 or 4x4
	uint8_t ID;

	float dis[64];					//解包后的距离数据
	uint8_t status[64];				//解包后的信号状态指示
	uint16_t signal_strength[64];	//解包后的信号强度
}Tofsense_M;
extern Tofsense_M TOF_M[8];

extern Tofsense TOF[8];
extern void TOFTask(void);
extern uint8_t u_tx_buf[8];
extern uint8_t u_rx_buf[400];
extern uint32_t TOF_data_length;
void Tof_Unpack_Data(void);

#endif
