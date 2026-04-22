#ifndef COMBUS_H
#define COMBUS_H


#include "gd32f4xx.h"
#include "rkx_gd32f470vx.h"
#include "stdint.h" 
#include "datastore.h"


#define GW_3   0
#define CG_PROTOCOL_HEAH  0xfe

#define  USER_FRAME_LENGTH   38

#define USART0_FRAME_LENGTH 6  // 串口0接收数据长度
#define USART1_FRAME_LENGTH 40  // 串口1接收数据长度
#define USART2_FRAME_LENGTH 11  // 串口2接收数据长度 滤光片
#define USART3_FRAME_LENGTH 26  // 串口3接收数据长度
#define USART5_FRAME_LENGTH 21  // 串口5接收数据长度
#define USART6_FRAME_LENGTH 20  // 串口6接收数据长度 电调镜
#define USART7_FRAME_LENGTH 13  // 3.0 串口7接收数据长度 电调镜



#define USART0_SEND_LENGTH 6  // 串口0发送数据长度
#define USART1_SEND_LENGTH 21  // 串口1发送数据长度
#define USART2_SEND_LENGTH 8  // 串口2发送数据长度   滤光片
#define USART3_SEND_LENGTH 28  // 串口3发送数据长度
#define USART5_SEND_LENGTH 30  // 串口5发送数据长度
#define USART6_SEND_LENGTH 8  // 串口6发送数据长度  电调镜
#define USART7_SEND_LENGTH 12  // 串口7发送数据长度  3.0电调镜



//void USART1_SendComBusFrame(float xdata, float ydata);
void Updata_UsartCmd(void);
//数组结构
typedef struct 
{
	uint8_t recv_state;  //串口收数状态机
	uint16_t sum;  //校验和
	uint8_t recv_count;  // 接收数据 计数	bytes
  uint8_t send_count;  // 发送数据 计数	
	uint8_t recv_data[40];  //接收数据
	uint8_t send_data[40];	//发送数据数组
	uint8_t recv_error;
	_Bool usartErrorFlag;  //接收错误--标志位 
	_Bool usartRecvFlag;  //接收到数据--标志位  TRUE ：收到数据
	_Bool usartSendFlag;	//准备发送数据--标志位  TRUE ：准备发送数据
	_Bool RecvOkFlag;  //接收收据正确数据--标志位  TRUE ：完整接受
	uint16_t recv_lenth;
	
}UsartData_Type;

typedef enum
{
    reseve1 = 0x01,//保留
	  reseve2 = 0x02,//保留
    Reset_to_zero = 0x03,  // 归零
    automode_set = 0x04,    // 自动模式设置
	  system_reset = 0x05,    // 系统重置
	  reseve6 = 0x06,//保留
	  FocusCalib = 0x08,//调焦标定
	  OptCalib =0x09,//光路标校
}SYS_ENUM; //系统接口模式







#endif 













