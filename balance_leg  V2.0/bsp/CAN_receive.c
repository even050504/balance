#include "CAN_receive.h"
#include "struct_typedef.h"
#include "bsp_transmit.h"
#include "tirgger_task.h"

Can_Break_t leg_motor[2][2];
Can_Break_t wheel_motor[2];
SuperCAp_t SuperCAP;
moto_measure_t motor[8];
DM_motor_measure_t leg[2][2];
MT_7025_motor_measure_t wheel[2];
PM_t pm;
int awww=0,awww1=0;
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
     
	    FDCAN_RxHeaderTypeDef rx_header;
      uint8_t             rx_data[8];
	if(hfdcan == &hfdcan1)      //fdcan1
	{
	    HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &rx_header, rx_data);   //receive can data
	
			switch(rx_header.Identifier)
				{
					case 0x02:   //左腿关节4
						{
							leg_motor[0][1].break_cnt=0;
							get_dm4310_motor_measure( &leg[left][joint_4],rx_data);
							break;
						}
					
					case 0x00:   //左腿关节1
						{
							leg_motor[0][0].break_cnt=0;
							get_dm4310_motor_measure( &leg[left][joint_1],rx_data);
							break;
						}
						
					case 0x207: //left_wheel
					{
						wheel_motor[0].break_cnt=0;
						motor[0].msg_cnt++ <= 50 ? get_moto_offset(&motor[0], rx_data) : \
						encoder_data_handle(&motor[0], rx_data);
						break;
					}
	
				
		default: 
						{
							break;
						}				
				}			
			}
	else if(hfdcan == &hfdcan3)      //fdcan3
	{
	    HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &rx_header, rx_data);   //receive can data
	
			switch(rx_header.Identifier)
				{
				  case 0x212: //电流计
          {
						pm.pm_voltage=(float)((int32_t)(rx_data[1]<<8)|(int32_t)(rx_data[0]))/100.0f;
						pm.pm_current=(float)((int32_t)(rx_data[3]<<8)|(int32_t)(rx_data[2]))/100.0f;
						pm.pm_power = pm.pm_voltage*pm.pm_current;
						break;
          }
					
					case 0x211:    // 新超级电容
					{
						SuperCAP.cap_v = (float)(rx_data[0]<<8|rx_data[1])/10.0f;
						SuperCAP.If_wireless_wrong = rx_data[2];
						SuperCAP.wireless_state = rx_data[3];
//						SuperCAP.cap_c = (float)((int16_t)(rx_data[2]<<8|rx_data[3]))/100.0f;
						SuperCAP.cap_wrong_code = rx_data[4];
						SuperCAP.cap_state = (cap_state_t)rx_data[5];
//						SuperCAP.dcdc_c = (float)((int16_t)(rx_data[4]<<8|rx_data[5]))/100.0f;
						SuperCAP.real_power = (float)((int16_t)(rx_data[6]<<8|rx_data[7]))/10.0f;
						if(SuperCAP.cap_wrong_code!=0)
							awww++;
						break; 
					}
							
					
//						case 0x211:    // 旧超级电容
//         {
////					uint16_t *pPowerdata = (uint16_t *) rx_data;
//					SuperCAP.PowerData[0] = (uint16_t)rx_data [0]<<8|rx_data[1] ; 
//					SuperCAP.PowerData[1] = (uint16_t)rx_data [2]<<8|rx_data[3] ; 
//					SuperCAP.PowerData[2] = (uint16_t)rx_data [4]<<8|rx_data[5] ; 
//					SuperCAP.PowerData[3] = (uint16_t)rx_data [6]<<8|rx_data[7] ; 

//					SuperCAP.cap_v = SuperCAP.PowerData[0]*0.001f ; 
//					SuperCAP.C_Power = SuperCAP.PowerData[1]*0.01f ; 
//					SuperCAP.Real_Power = SuperCAP.PowerData[2]*0.01f ;//调试用的
//					SuperCAP.Mode_C = SuperCAP.PowerData[3];
//					break;
//         }


					case 0x202: //tirrger
					{
						motor[TIRGGER_motor].msg_cnt++ <= 50 ? get_moto_offset(&motor[TIRGGER_motor], rx_data) : \
						encoder_data_handle(&motor[TIRGGER_motor], rx_data);
						break;
					}
		
				
					
					
					case 0x123: //板间通信
					{
						USART_Rx_data.transmit_break_cnt = 0;
						C_to_H7_receive(&USART_Rx_data, rx_data);
						break;
					}
					
					default: 
						{
							break;
						}
				}			
	}
	
}
int hug=0;
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
      hug++;
      uint8_t             rx_data[8];
	    FDCAN_RxHeaderTypeDef rx_header;
	if(hfdcan == &hfdcan2)      //fdcan2
	{
		HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO1, &rx_header, rx_data);   //receive can data
		switch(rx_header.Identifier)
		{
					
				case 0x02:   //右腿关节4
					{awww1++;
						leg_motor[1][1].break_cnt=0;
						get_dm4310_motor_measure( &leg[right][joint_4],rx_data);
						break;
					}
				
				case 0x00:   //右腿关节1
					{
				    leg_motor[1][0].break_cnt=0;
						get_dm4310_motor_measure( &leg[right][joint_1],rx_data);
						break;
					}
									
				case 0x207: //right_wheel
				{
					wheel_motor[1].break_cnt=0;
					motor[1].msg_cnt++ <= 50 ? get_moto_offset(&motor[1], rx_data) : \
					encoder_data_handle(&motor[1], rx_data);
					break;
				}
					default :break;
				
//							case 0x123: //板间通信
//					{
//						USART_Rx_data.transmit_break_cnt = 0;
//						C_to_H7_receive(&USART_Rx_data, rx_data);
//						break;
//					}
		}		
	}	
}

///**
//  * @brief FDCAN 错误状态回调函数 (带有防高频重启保护机制)
//  * @param hfdcan FDCAN 句柄
//  * @param ErrorStatusITs 触发的具体错误中断标志
//  */
//void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
//{
//    // 检查是否是 Bus-Off 错误触发了中断
//    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET)
//    {
//        // 使用 static 变量，使其在多次中断触发时能够保持数值
//        static uint32_t bus_off_count = 0;        // 记录当前时间窗口内的 Bus-Off 次数
//        static uint32_t window_start_time = 0;    // 记录当前时间窗口的起始时刻
//        
//        uint32_t current_time = HAL_GetTick();    // 获取当前系统毫秒级时间
// 
//        /* --- 1. 频率限制安全检测 --- */
//        // 判断当前时间是否还在我们设定的时间窗口内（例如 1000ms 内）
//        if ((current_time - window_start_time) <= BUS_OFF_TIME_WINDOW)
//        {
//            bus_off_count++; // 窗口内的报错次数 +1

//            if (bus_off_count >= BUS_OFF_RESTART_LIMIT)
//            {
//                /* 触发了高频死锁！说明总线发生硬短路或严重持续干扰 */
//                
//                HAL_FDCAN_Stop(hfdcan); // 停止 FDCAN，并且不再执行 Start
//                
//                // TODO: 在这里添加你的系统级错误处理逻辑
//                // 例如：点亮故障指示灯、触发蜂鸣器、将电机输出设为 0、通过串口/其他总线上报等
//                // HAL_GPIO_WritePin(ERROR_LED_GPIO_Port, ERROR_LED_Pin, GPIO_PIN_SET);
//                
//                // 直接 return，彻底放弃本次及后续的自动恢复
//                return; 
//            }
//        }
//        else
//        {
//            // 如果已经超过了设定的时间窗口（即很久没有发生 Bus-Off 了）
//            // 则重置计数器，并把当前时间作为新窗口的起点
//            bus_off_count = 1;
//            window_start_time = current_time;
//        }

//        /* --- 2. 正常的 CAN 重启流程 --- */
//        HAL_FDCAN_Stop(hfdcan);
//        
//        // 建议在此处加入一个极短的微秒级软延时，避免刚 Stop 就立刻 Start 造成寄存器状态不稳定
//        for(volatile int i = 0; i < 2000; i++) {} 

//        HAL_FDCAN_Start(hfdcan);
//        HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_BUS_OFF, 0);
//    }
//}

static void get_moto_offset(moto_measure_t *ptr, uint8_t data[])
{
  ptr->ecd        = (uint16_t)(data[0] << 8 | data[1]);
  ptr->offset_ecd = ptr->ecd;
}

void encoder_data_handle(moto_measure_t *ptr, uint8_t data[])
{
  ptr->last_ecd      = ptr->ecd;
  ptr->ecd           = (uint16_t)(data[0] << 8 | data[1]);
  ptr->speed_rpm     = (uint16_t)(data[2] << 8 | data[3]);
	ptr->given_current = (uint16_t)(data[4] << 8 | data[5]);
	ptr->temperate     = data[6];

  if (ptr->ecd - ptr->last_ecd > 4096)
  {
    ptr->round_cnt--;
  }
  else if (ptr->ecd - ptr->last_ecd < -4096)
  {
    ptr->round_cnt++;
  }
  ptr->total_ecd = ptr->round_cnt * 8192 + ptr->ecd - ptr->offset_ecd;
  ptr->total_angle = ptr->total_ecd * 360 / 8192;
}
