/***************************************************

 * @brief   串口收发数据
 
 * @date    2022/10/29

 * @author  CHENJIA

****************************************************/


#include "combus.h"
#include "gd32f4xx.h"
#include "rkx_gd32f470vx.h"
#include "data_manager.h"
#include "datastore.h"
#include "controllogic.h"
#include "stdio.h"
#include <string.h>
#include "DataManager.h"

extern  ISYS_RCV SYS_Data;
extern  FT_Camera_ENUM FT_Camera_mode;
bool Recive_Data_Flag=false;
Focus_ENUM FOCUSMODE;

UsartData_Type usart0_data; //
UsartData_Type usart1_data; //
UsartData_Type usart2_data; //
UsartData_Type usart3_data; //
UsartData_Type usart5_data; //
UsartData_Type usart6_data; //
UsartData_Type usart7_data; //
/*
 *@ 函数名称: USART0_ReceivedFrame()
 *@ 功能描述：核心板接收激光测距数据
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void USART0_ReceivedFrame(void)
{
  uint8_t  temp_data = 0;
  uint16_t sum = 0;
  uint8_t i=0;
  temp_data=usart_data_receive(USART0);
  switch(usart0_data.recv_state)
  {
	 case 0:	
		if(temp_data==0x55)
		 {
			 usart0_data.recv_state=1;	
			 usart0_data.recv_data[usart0_data.recv_count]=temp_data;
			 usart0_data.recv_count++;
		 }
		 else
		 {
			 usart0_data.recv_count=0;
			 usart0_data.recv_state=0;		
		 }	 
	 break;
	 case 1:	
		usart0_data.recv_data[usart0_data.recv_count]=temp_data;
		usart0_data.recv_count++;
		if(usart0_data.recv_count >= USART0_FRAME_LENGTH)
		{
		 usart0_data.recv_count=0;
		 usart0_data.recv_state=0;	
		 for(i = 0;i < USART0_FRAME_LENGTH-1;i++)
		 {
			sum ^= usart0_data.recv_data[i];
		 }
		 sum = sum & 0xff;
		 if((sum == usart0_data.recv_data[USART0_FRAME_LENGTH-1]))
		 {
			usart0_data.recv_count = 0;
			usart0_data.recv_state = 0;		
			usart0_data.usartRecvFlag = 1;	
		 }
		 else
		 {
			 usart0_data.recv_count = 0;
			 usart0_data.recv_state = 0;		
		 }
		}	 
	 break;	
	}
}

/*
 *@ 函数名称: USART1_ReceivedFrame()
 *@ 功能描述：核心板接收主控
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void USART1_ReceivedFrame(void)
{
	usart_data_receive(USART1); 
	dma_channel_disable(DMA0, DMA_CH5);
	usart1_data.recv_lenth=0;
	usart1_data.usartRecvFlag = 1;  //接受数据标志位
	usart1_data.recv_lenth = sizeof(usart1_data.recv_data) - dma_transfer_number_get(DMA0, DMA_CH5);  //接受的数据长度
	Uart1_RecvData_Process();  //数据解析
	
	if(usart1_data.recv_lenth != 0 && usart1_data.recv_lenth <= sizeof(usart1_data.recv_data))
	{
			dma_flag_clear(DMA0, DMA_CH5, DMA_FLAG_FTF);
			// dma_memory_address_config(DMA0, DMA_CH5,(uint32_t)usart1_data.recv_data,DMA_MEMORY_0);
			// dma_transfer_number_config(DMA0, DMA_CH5,sizeof(usart1_data.recv_data));
			dma_channel_enable(DMA0, DMA_CH5);		
	}
	else
	{
			memset(usart1_data.recv_data,0,sizeof(usart1_data.recv_data));
	}
}


///*
// *@ 函数名称: UpdataUsart2CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart2_cmd)
// *@ 功能描述：解析串口2  接受到滤光片状态信息
// *@ 参数说明: 
// *@ 返回数据: 无
//*/
void UpdataUsart2CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart2_cmd)
{
	sys_cmd->FilterData.FilterNum.now = usart2_cmd->recv_data[6];
	sys_cmd->FilterData.workState.now = usart2_cmd->recv_data[1];
	sys_cmd->FilterData.FilterState = usart2_cmd->recv_data[7];
	sys_cmd->FilterData.AxiCorrectState = usart2_cmd->recv_data[8];
    sys_cmd->FilterData.Error = usart2_cmd->recv_data[9];
	sys_cmd->FilterData.Angle.x = ((usart2_cmd->recv_data[2] << 8) + (usart2_cmd->recv_data[3]));
	sys_cmd->FilterData.Angle.y = ((usart2_cmd->recv_data[4] << 8) + (usart2_cmd->recv_data[5]));
}

/*
 *@ 函数名称: USART2_ReceivedFrame()
 *@ 功能描述：核心板接收滤光片数据
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void USART2_ReceivedFrame(void)
{
	#if USART2_RX_BY_IDLE_DMA
    usart_data_receive(USART2); 
	dma_channel_disable(DMA0, DMA_CH1);
	usart2_data.recv_lenth=0;
	usart2_data.usartRecvFlag = 1;  //接受数据标志位
	usart2_data.recv_lenth = sizeof(usart1_data.recv_data) - dma_transfer_number_get(DMA0, DMA_CH1);  //接受的数据长度
	Uart2_RecvData_Process();  //数据解析
	
	if(usart2_data.recv_lenth != 0 && usart2_data.recv_lenth <= sizeof(usart2_data.recv_data))
	{
			dma_flag_clear(DMA0, DMA_CH1, DMA_FLAG_FTF);
			// dma_memory_address_config(DMA0, DMA_CH1,(uint32_t)usart2_data.recv_data,DMA_MEMORY_0);
			// dma_transfer_number_config(DMA0, DMA_CH1,sizeof(usart2_data.recv_data));
			dma_channel_enable(DMA0, DMA_CH1);		
	}
	else
	{
			memset(usart2_data.recv_data,0,sizeof(usart2_data.recv_data));
	}
	#else
  uint8_t  temp_data = 0;
  uint16_t sum = 0;
  uint8_t i=0;
  temp_data=usart_data_receive(USART2);
  switch(usart2_data.recv_state)
  {
	 case 0:	
		if(temp_data==0x7E)
		{
			usart2_data.recv_state=1;	
			usart2_data.recv_data[usart2_data.recv_count]=temp_data;
			usart2_data.recv_count++;
		}
		else
		{
			 usart2_data.recv_count=0;
			 usart2_data.recv_state=0;		
		}	 
	 break;
	
	 case 1:	
		 usart2_data.recv_data[usart2_data.recv_count]=temp_data;
		 usart2_data.recv_count++;
		if(usart2_data.recv_count >= USART2_FRAME_LENGTH)
		{
			usart2_data.recv_count=0;
			usart2_data.recv_state=0;	
			for(i = 0;i < USART2_FRAME_LENGTH-1;i++)
			{
			   sum = sum + usart2_data.recv_data[i];
			}
			sum = sum & 0xff;
			if(sum == usart2_data.recv_data[USART2_FRAME_LENGTH-1])
			{
			    //UpdataUsart2CMD(&SYS_Data,&usart2_data);
			    usart2_data.recv_count = 0;
			    usart2_data.recv_state = 0;		
			    usart2_data.RecvOkFlag = 1;	
			}
			else
			{
			    usart2_data.recv_count = 0;
			    usart2_data.recv_state = 0;	
				usart2_data.RecvOkFlag = 0;		
			}
		}	 
	 break;	
   }

	#endif
}


/*
 *@ 函数名称: UpdataUsart3CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart3_cmd)
 *@ 功能描述：解析串口3 FPGA发送的精跟图像信息
 *@ 参数说明: 
 *@ 返回数据: 无
*/
void UpdataUsart3CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart3_cmd)
{
	sys_cmd->FTCameraData.Version = usart3_cmd->recv_data[4];
	sys_cmd->FTCameraData.FrameLen = usart3_cmd->recv_data[5]<<8 + usart3_cmd->recv_data[6];
	sys_cmd->FTCameraData.SendId = usart3_cmd->recv_data[7];
	sys_cmd->FTCameraData.RcvId =  usart3_cmd->recv_data[8];
	sys_cmd->FTData.Search_stat  = usart3_cmd->recv_data[13];
	sys_cmd->FTData.Tracking_stat = usart3_cmd->recv_data[14];
	sys_cmd->FTCameraData.ShutTime_now = usart3_cmd->recv_data[15]<<24 + usart3_cmd->recv_data[16]<<16
									     + usart3_cmd->recv_data[17]<<8 +usart3_cmd->recv_data[18];
}

/*
 *@ 函数名称: USART3_ReceivedFrame()
 *@ 功能描述：核心板接收FPGA数据
 *@ 参数说明: 无
 *@ 返回数据: 无
*/
void USART3_ReceivedFrame(void)
{
	usart_data_receive(UART3); 
	dma_channel_disable(DMA0, DMA_CH2);
	usart3_data.recv_lenth=0;
	usart3_data.usartRecvFlag = 1;  //接受数据标志位
	usart3_data.recv_lenth = sizeof(usart3_data.recv_data) - dma_transfer_number_get(DMA0, DMA_CH2);  //接受的数据长度
	Uart3_RecvData_Process();  //数据解析
	
	if(usart3_data.recv_lenth != 0 && usart3_data.recv_lenth <= sizeof(usart3_data.recv_data))
	{
			dma_flag_clear(DMA0, DMA_CH2, DMA_FLAG_FTF);
			// dma_memory_address_config(DMA0, DMA_CH2,(uint32_t)usart3_data.recv_data,DMA_MEMORY_0);
			// dma_transfer_number_config(DMA0, DMA_CH2,sizeof(usart3_data.recv_data));
			dma_channel_enable(DMA0, DMA_CH2);		
	}
	else
	{
			memset(usart3_data.recv_data,0,sizeof(usart3_data.recv_data));
	}
}

/*
 *@ 函数名称: UpdataUsart5CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart5_cmd)
 *@ 功能描述：解析串口5接受到调焦平台发送的信息
 *@ 参数说明: 
 *@ 返回数据: 无
*/
void UpdataUsart5CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart5_cmd)
{
	//uint8_t statebyte4;
    uint8_t statebyte3;
//	uint8_t statebyte2;
	//uint8_t statebyte1;
	//位置信息转换
	int32_t temp ;
	uint8_t anglebyte4 = (usart5_cmd->recv_data[8]<<4) | (usart5_cmd->recv_data[9]>>3);
	uint8_t anglebyte3 = (usart5_cmd->recv_data[9]<<5) | (usart5_cmd->recv_data[10]>>2);
	uint8_t anglebyte2 = (usart5_cmd->recv_data[10]<<6) | (usart5_cmd->recv_data[11]>>1);
	uint8_t anglebyte1 = (usart5_cmd->recv_data[11]<<7) | (usart5_cmd->recv_data[12]);
	temp = (anglebyte4 << 24 | anglebyte3 << 16 | anglebyte2 << 8 | anglebyte1);
	sys_cmd->FocusData.angle = (int16_t)(temp*0.049609375);
	sys_cmd->FocusData.angleFloat = temp;

	//状态信息转换
    //statebyte4 = (usart5_cmd->recv_data[13]<<4) | (usart5_cmd->recv_data[14]>>3);
    statebyte3 = (usart5_cmd->recv_data[14]<<5) | (usart5_cmd->recv_data[15]>>2);
//	statebyte2 = (usart5_cmd->recv_data[15]<<6) | (usart5_cmd->recv_data[16]>>1);
	//statebyte1 = (usart5_cmd->recv_data[16]<<7) | (usart5_cmd->recv_data[17]);
	if( (statebyte3 & 0x80 == 0))
	{
		sys_cmd->FocusData.FocusStase =  2; //到达正限位
	}
  if ((statebyte3 & 0x40 == 0))
	{
		sys_cmd->FocusData.FocusStase = 1; //到达负限位
	}
	if( (statebyte3 & 0x80 == 1) && (statebyte3 & 0x40 == 1) )
	{
		  sys_cmd->FocusData.FocusStase = 0; //未触发限位
	}
	
	
	
}

/*
 *@ 函数名称: USART5_ReceivedFrame()
 *@ 功能描述：核心板接收调焦平台数据
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void USART5_ReceivedFrame(void)
{
    #if USART5_RX_BY_IDLE_DMA
	usart_data_receive(USART5); 
	dma_channel_disable(DMA1, DMA_CH1);
	usart5_data.recv_lenth=0;
	usart5_data.usartRecvFlag = 1;  //接受数据标志位
	usart5_data.recv_lenth = sizeof(usart5_data.recv_data) - dma_transfer_number_get(DMA1, DMA_CH1);  //接受的数据长度
	Uart5_RecvData_Process();  //数据解析
	
	if(usart5_data.recv_lenth != 0 && usart5_data.recv_lenth <= sizeof(usart5_data.recv_data))
	{
			dma_flag_clear(DMA1, DMA_CH1, DMA_FLAG_FTF);
			// dma_memory_address_config(DMA1, DMA_CH1,(uint32_t)usart5_data.recv_data,DMA_MEMORY_1);
			// dma_transfer_number_config(DMA1, DMA_CH1,sizeof(usart5_data.recv_data));
			dma_channel_enable(DMA1, DMA_CH1);		
	}
	else
	{
			memset(usart5_data.recv_data,0,sizeof(usart5_data.recv_data));
	}
	#else

	uint8_t  temp_data = 0;
	uint16_t BCC_SUM = 0;
	uint8_t i=0;
	temp_data=usart_data_receive(USART5);
	switch(usart5_data.recv_state)
	{
		case 0:
		if(temp_data==0xFF)
		{
			usart5_data.recv_state=1;	
			usart5_data.recv_data[usart5_data.recv_count]=temp_data;
			usart5_data.recv_count++;
		 }
		 else
		 {
			 usart5_data.recv_count=0;
			 usart5_data.recv_state=0;
			 usart5_data.RecvOkFlag = false;		
		 }	 	
		 break;		 
		case 1:	
		usart5_data.recv_data[usart5_data.recv_count]=temp_data; 
		usart5_data.recv_count++;
		if(usart5_data.recv_count >= USART5_FRAME_LENGTH)
		 {				
			 usart5_data.recv_count=0;		 
			 usart5_data.recv_state=0;				 	
			 for(i = 1;i < USART5_FRAME_LENGTH-3;i++)	     
			 {			    
				 BCC_SUM ^=  usart5_data.recv_data[i];
			 }				
			 if(((BCC_SUM >>8 & 0xff) == usart5_data.recv_data[USART5_FRAME_LENGTH-3])            
			 &&((BCC_SUM & 0xff) == usart5_data.recv_data[USART5_FRAME_LENGTH-2])   				
			 && (0XFE == usart5_data.recv_data[USART5_FRAME_LENGTH-1]))				
			 {
				 UpdataUsart5CMD(&SYS_Data,&usart5_data);						
				 usart5_data.recv_count = 0;				   
				 usart5_data.recv_state = 0;		            
				 usart5_data.RecvOkFlag = 1;	
			 }								
			 else				
			 {											
				 usart5_data.recv_count = 0;				   
				 usart5_data.recv_state = 0;	
				 usart5_data.RecvOkFlag = 0;					
			 }		 
		 }	 	 
		 break;		
	}

	#endif

}


/*
 *@ 函数名称: UpdataUsart6CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart6_cmd)
 *@ 功能描述：解析串口6 电调镜发给MCUA的数据
 *@ 参数说明: 
 *@ 返回数据: 无
*/
void UpdataUsart6CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart6_cmd)
{
	sys_cmd->DTData.anglex.float_div.byte1 = (usart6_cmd->recv_data[2]);
	sys_cmd->DTData.anglex.float_div.byte2 = (usart6_cmd->recv_data[3]);
	sys_cmd->DTData.anglex.float_div.byte3 = (usart6_cmd->recv_data[4]);
	sys_cmd->DTData.anglex.float_div.byte4 = (usart6_cmd->recv_data[5]);
	sys_cmd->DTData.angley.float_div.byte1 = (usart6_cmd->recv_data[6]);
	sys_cmd->DTData.angley.float_div.byte2 = (usart6_cmd->recv_data[7]);
	sys_cmd->DTData.angley.float_div.byte3 = (usart6_cmd->recv_data[8]);
	sys_cmd->DTData.angley.float_div.byte4 = (usart6_cmd->recv_data[9]);
	sys_cmd->DTData.MissAnglex.float_div.byte1 = (usart6_cmd->recv_data[10]);
	sys_cmd->DTData.MissAnglex.float_div.byte2 = (usart6_cmd->recv_data[11]);
	sys_cmd->DTData.MissAnglex.float_div.byte3 = (usart6_cmd->recv_data[12]);
	sys_cmd->DTData.MissAnglex.float_div.byte4 = (usart6_cmd->recv_data[13]);
	sys_cmd->DTData.MissAngley.float_div.byte1 = (usart6_cmd->recv_data[14]);
	sys_cmd->DTData.MissAngley.float_div.byte2 = (usart6_cmd->recv_data[15]);
	sys_cmd->DTData.MissAngley.float_div.byte3 = (usart6_cmd->recv_data[16]);
	sys_cmd->DTData.MissAngley.float_div.byte4 = (usart6_cmd->recv_data[17]);
	sys_cmd->DTData.Error = usart6_cmd->recv_data[18];
	sys_cmd->DTData.workState.now = sys_cmd->DTData.workState.set;
	
}

/*
 *@ 函数名称: USART6_ReceivedFrame()
 *@ 功能描述：核心板接收电调镜数据
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void USART6_ReceivedFrame(void)
{
    usart_data_receive(UART6); 
	dma_channel_disable(DMA0, DMA_CH3);
	usart6_data.recv_lenth=0;
	usart6_data.usartRecvFlag = 1;  //接受数据标志位
	usart6_data.recv_lenth = sizeof(usart6_data.recv_data) - dma_transfer_number_get(DMA0, DMA_CH3);  //接受的数据长度
	Uart6_RecvData_Process();  //数据解析
	
	if(usart6_data.recv_lenth != 0 && usart6_data.recv_lenth <= sizeof(usart6_data.recv_data))
	{
			dma_flag_clear(DMA0, DMA_CH3, DMA_FLAG_FTF);
			// dma_memory_address_config(DMA0, DMA_CH3,(uint32_t)usart6_data.recv_data,DMA_MEMORY_0);
			// dma_transfer_number_config(DMA0, DMA_CH3,sizeof(usart6_data.recv_data));
			dma_channel_enable(DMA0, DMA_CH3);		
	}
	else
	{
			memset(usart6_data.recv_data,0,sizeof(usart6_data.recv_data));
	}
}

/*
 *@ 函数名称: UpdataUsart7CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart7_cmd)
 *@ 功能描述：解析串口6 电调镜发给MCUA的数据
 *@ 参数说明: 
 *@ 返回数据: 无
*/
void UpdataUsart7CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart7_cmd)
{
	sys_cmd->DTData.workState.now = (usart7_cmd->recv_data[1]);
	sys_cmd->DTData.anglex.float_div.byte4 = (usart7_cmd->recv_data[2]);
	sys_cmd->DTData.anglex.float_div.byte3 = (usart7_cmd->recv_data[3]);
	sys_cmd->DTData.anglex.float_div.byte2 = (usart7_cmd->recv_data[4]);
	sys_cmd->DTData.anglex.float_div.byte1 = (usart7_cmd->recv_data[5]);
	sys_cmd->DTData.angley.float_div.byte4 = (usart7_cmd->recv_data[6]);
	sys_cmd->DTData.angley.float_div.byte3 = (usart7_cmd->recv_data[7]);
	sys_cmd->DTData.angley.float_div.byte2 = (usart7_cmd->recv_data[8]);
	sys_cmd->DTData.angley.float_div.byte1 = (usart7_cmd->recv_data[9]);
	sys_cmd->DTData.Error = usart7_cmd->recv_data[10] << 8 + usart7_cmd->recv_data[11] ;
}

/*
 *@ 函数名称: 3.0 USART7_ReceivedFrame()
 *@ 功能描述：核心板接收电调镜数据
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void USART7_ReceivedFrame(void)
{
	#if USART7_RX_BY_IDLE_DMA
   usart_data_receive(UART7); 
	dma_channel_disable(DMA0, DMA_CH6);
	usart7_data.recv_lenth=0;
	usart7_data.usartRecvFlag = 1;  //接受数据标志位
	usart7_data.recv_lenth = sizeof(usart7_data.recv_data) - dma_transfer_number_get(DMA0, DMA_CH6);  //接受的数据长度
	Uart7_RecvData_Process();  //数据解析
	
	if(usart7_data.recv_lenth != 0 && usart7_data.recv_lenth <= sizeof(usart7_data.recv_data))
	{
			dma_flag_clear(DMA0, DMA_CH6, DMA_FLAG_FTF);
			// dma_memory_address_config(DMA0, DMA_CH6,(uint32_t)usart7_data.recv_data,DMA_MEMORY_0);
			// dma_transfer_number_config(DMA0, DMA_CH6,sizeof(usart7_data.recv_data));
			dma_channel_enable(DMA0, DMA_CH6);		
	}
	else
	{
			memset(usart7_data.recv_data,0,sizeof(usart7_data.recv_data));
	}
	#else
	uint8_t  temp_data = 0;
	uint16_t sum = 0;
	uint8_t i=0;
	temp_data=usart_data_receive(UART7);
	switch(usart7_data.recv_state)
	{
		case 0:		 	
		if(temp_data==0x7E)		 
		{		   
			usart7_data.recv_state=1;			   
			usart7_data.recv_data[usart7_data.recv_count]=temp_data;		   
			usart7_data.recv_count++;		 
		}		 
		else		 
		{		  
			usart7_data.recv_count=0;		   
			usart7_data.recv_state=0;				 
		}	 	 
		break; 
		
		case 1:			 
		usart7_data.recv_data[usart7_data.recv_count]=temp_data;		 
		usart7_data.recv_count++;   
		if(usart7_data.recv_count >= USART7_FRAME_LENGTH)		 
		{
				
			usart7_data.recv_count=0;
		  usart7_data.recv_state=0;				 	
			for(i = 0;i < USART7_FRAME_LENGTH-1;i++)	      
			{
			    sum = sum + usart7_data.recv_data[i];
		    }				
			sum = sum & 0xff;			
			if(sum == usart7_data.recv_data[USART7_FRAME_LENGTH-1])				
			{					  
				//UpdataUsart7CMD(&SYS_Data,&usart7_data);						
				usart7_data.recv_count = 0;
				usart7_data.recv_state = 0;		
				usart7_data.RecvOkFlag = 1;	
			}
			else
			{
				usart7_data.recv_count = 0;
				usart7_data.recv_state = 0;		
				usart7_data.RecvOkFlag = 0;	
			}
		}	 
		break;	
	}

	#endif
}



/*
 *@ 函数名称: USART0_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart2_data)
 *@ 功能描述：发送  //测距数据发送
 *@ 参数说明: 
 *@ 返回数据: 无
*/

void USART0_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart0_data)
{
	uint8_t i=0;
	usart0_data->send_data[0] = 0x55;
	usart0_data->send_data[1] = 0x00;
	usart0_data->send_data[2] = 0x02;
	usart0_data->send_data[3] = 0x00;
	usart0_data->send_data[4] = 0x00;
	usart0_data->send_data[5] = 0x57;
	
	for(i = 0; i < 6; i++)
	{ 
	  usart_data_transmit(USART0,usart0_data->send_data[i]);
	  while (RESET == usart_flag_get(USART0, USART_FLAG_TBE)); /* Wait Tx data register empty */
	}
}

/*
 *@ 函数名称: USART1_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart1_data)
 *@ 功能描述：发送  //主控数据发送
 *@ 参数说明: 
 *@ 返回数据: 无
*/

void USART1_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart1_data)
{
	uint8_t i=0;
	uint8_t sum=0;
	Float_4byte DTtempx;
	Float_4byte DTtempy;
	DTtempx.fData = sys_cmd->DTData.anglex.fData;
	DTtempy.fData = sys_cmd->DTData.angley.fData;
	usart1_data->send_count = USART1_SEND_LENGTH;
	//电调镜数据转发给MCUA
	
	usart1_data->send_data[0] = 0x7F;
	usart1_data->send_data[1] = 0xF7;
	usart1_data->send_data[2] = sys_cmd->DTData.workState.now;
	usart1_data->send_data[3] = DTtempx.float_div.byte4;
	usart1_data->send_data[4] = DTtempx.float_div.byte3;
	usart1_data->send_data[5] = DTtempx.float_div.byte2;
	usart1_data->send_data[6] = DTtempx.float_div.byte1;
	usart1_data->send_data[7] = DTtempy.float_div.byte4;
	usart1_data->send_data[8] = DTtempy.float_div.byte3;
	usart1_data->send_data[9] = DTtempy.float_div.byte2;
	usart1_data->send_data[10]= DTtempy.float_div.byte1;
	usart1_data->send_data[11]= sys_cmd->DTData.Error;
	
	//调焦平台数据转发给MCUA
  usart1_data->send_data[12]= (sys_cmd->FocusData.FocusStase);
	usart1_data->send_data[13]= (sys_cmd->FocusData.angle >> 8) & 0xff;
	usart1_data->send_data[14]= (sys_cmd->FocusData.angle) & 0xff; 
	
  //滤光片数据转发给MCUA
   usart1_data->send_data[15]= (sys_cmd->Axiscorrect.AXIS_Correct_State);  //光轴矫正状态
	 usart1_data->send_data[16]= (sys_cmd->FilterData.FilterNum.now);//滤光片序号
	 usart1_data->send_data[17]= (sys_cmd->FilterData.Error);//滤光片故障
	//发送精跟状态
	usart1_data->send_data[18] = sys_cmd->FTData.Search_stat;
	usart1_data->send_data[19] = sys_cmd->FTData.Tracking_stat;

	  
	for(i=0;i<usart1_data->send_count-1;i++)
	{
	  sum=sum+usart1_data->send_data[i];
	}
	sum = sum & 0xff;
	usart1_data->send_data[20] = sum;
	USART1_DMA_Send(usart1_data->send_data,usart1_data->send_count);
//	for(i = 0; i < usart1_data->send_count; i++)
//	{ 
//		usart_data_transmit(USART1,usart1_data->send_data[i]);
//		while (RESET == usart_flag_get(USART1, USART_FLAG_TBE)); /* Wait Tx data register empty */
//	}
}

/*
 *@ 函数名称: USART2_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart2_data)
 *@ 功能描述：发送  //滤光片数据发送
 *@ 参数说明: 
 *@ 返回数据: 无
*/

void USART2_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart2_data)
{
	uint8_t i=0;
	uint8_t sum=0;
	usart2_data->send_data[0] = 0x7E;
	usart2_data->send_data[1] = sys_cmd->FilterData.workState.set;
	usart2_data->send_count = USART2_SEND_LENGTH;
	#if GW_3
	switch(sys_cmd->FilterData.workState.set)
	{
		case 0x00 : //空闲模式
		usart2_data->send_data[2] = 0x00;
		usart2_data->send_data[3] = 0x00;
		usart2_data->send_data[4] = 0x00;
		usart2_data->send_data[5] = 0x00;
		usart2_data->send_data[6] = 0x00;
		usart2_data->send_count = USART2_SEND_LENGTH;
		break;
		case 0x01 : //开环模式
		usart2_data->send_data[2] = (sys_cmd->FilterData.AngleGuid.x) >> 8 ; //高位在前
		usart2_data->send_data[3] = (sys_cmd->FilterData.AngleGuid.x) & 0xff;
		usart2_data->send_data[4] =  0x00;
		usart2_data->send_data[5] =  0x00;
		usart2_data->send_data[6] =  sys_cmd->FilterData.FilterNum.set;
		usart2_data->send_count = USART2_SEND_LENGTH;
		break;
		
		case 0x02 : //光轴校正控制
		usart2_data->send_data[2] = 0x00; //高位在前
		usart2_data->send_data[3] = 0x00;
		usart2_data->send_data[4] = (sys_cmd->Axiscorrect.Move_Distance) >> 8;
		usart2_data->send_data[5] = (sys_cmd->Axiscorrect.Move_Distance) & 0xff;
		usart2_data->send_data[6] =  0x00;
		usart2_data->send_count = USART2_SEND_LENGTH;

		break;
		
	}  
	#else
	switch(sys_cmd->FilterData.workState.set)
	{
		case 0x00 : //空闲模式
		usart2_data->send_data[2] = 0x00;
		usart2_data->send_data[3] = 0x00;
		usart2_data->send_data[4] = 0x00;
		usart2_data->send_data[5] = 0x00;
		usart2_data->send_data[6] = 0x00;
		usart2_data->send_count = USART2_SEND_LENGTH;
		break;
		
		case 0x01 : //开环模式
		usart2_data->send_data[2] = 0x00 ; //高位在前
		usart2_data->send_data[3] = 0x00 ;
		usart2_data->send_data[4] = (sys_cmd->Axiscorrect.Move_Distance) >> 8;
		usart2_data->send_data[5] = (sys_cmd->Axiscorrect.Move_Distance) & 0xff;
		usart2_data->send_data[6] =  sys_cmd->FilterData.FilterNum.set;
		usart2_data->send_count = USART2_SEND_LENGTH;
		break;	
	}  
	#endif
	for(i=0;i<usart2_data->send_count-1;i++)
	{
	  sum=sum+usart2_data->send_data[i];
	}
	sum = sum & 0xff;
	usart2_data->send_data[7] = sum;
	//USART2_DMA_Send(usart2_data->send_data,usart2_data->send_count);
	for(i = 0; i < usart2_data->send_count; i++)
	{ 
	  usart_data_transmit(USART2,usart2_data->send_data[i]);
	  while (RESET == usart_flag_get(USART2, USART_FLAG_TBE)); /* Wait Tx data register empty */
	}
}

/*
 *@ 函数名称: USART3_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart3_data)
 *@ 功能描述：发送  //给FPGA发送
 *@ 参数说明: 
 *@ 返回数据: 无
*/

void USART3_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart3_data)
{
	uint8_t i=0;
	uint8_t sum=0;
	usart3_data->send_count = USART3_SEND_LENGTH;
	usart3_data->send_data[0] = 0x7E;
	usart3_data->send_data[1] = 0xE7;
	usart3_data->send_data[2] = 0x01;
	usart3_data->send_data[3] = 0x00;
	usart3_data->send_data[4] = 0x1C;
	usart3_data->send_data[5] = 0x42;
	usart3_data->send_data[6] = 0xAA;
	usart3_data->send_data[7] = 0x00;
	usart3_data->send_data[8] = 0x00;
	usart3_data->send_data[9] = 0x00;
	usart3_data->send_data[10] = 0x00;
	usart3_data->send_data[11] = sys_cmd->CMD_TO_FPGA >>8 & 0xff;
	usart3_data->send_data[12] = sys_cmd->CMD_TO_FPGA  & 0xff;
 	switch(sys_cmd->CMD_TO_FPGA) 
	{
		case 0x0301 : //模拟增益
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = sys_cmd->FTCameraData.Gain >> 8 & 0xff;
		usart3_data->send_data[19] = sys_cmd->FTCameraData.Gain  & 0xff;
		break; 
		
		case 0x0302 : //黑电平校正
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x38;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = sys_cmd->FTCameraData.correctFlag & 0xff;
		break;
		
	    case 0x0303 : //黑电平校正值
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x3C;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = sys_cmd->FTCameraData.correctValue & 0xff;
		break;
		
		case 0x0304 : //曝光模式
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x40;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = sys_cmd->FTCameraData.ShutsetFlag;
		break;
		
		case 0x0305 : //曝光时间
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x44;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = sys_cmd->FTCameraData.Shut_time >> 8 & 0xff;
		usart3_data->send_data[19] = sys_cmd->FTCameraData.Shut_time & 0xff;
		break;
		
	    case 0x0306 : //曝光使能
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x01;
		usart3_data->send_data[15] = 0x40;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		if(sys_cmd->FTCameraData.ShutsetFlag == 0)
		{
			usart3_data->send_data[19] = 0x01 ; // 曝光使能
		}
		else
		{
			usart3_data->send_data[19] = 0x00 ;//  曝光失能
		}
		break;

		case 0x0307 : //自动增益
		usart3_data->send_data[13] = 0x57;
		usart3_data->send_data[14] = 0x01;
		usart3_data->send_data[15] = 0x44;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0;
		if(sys_cmd->FTCameraData.GainSetflag == 0)   //自动增益
		{
			usart3_data->send_data[19] = 0x01 ; 
		}
		else
		{
			usart3_data->send_data[19] = 0x00 ;//  手动增益
		}
		break; 


		case 0x0401 : //目标搜索开启
		usart3_data->send_data[13] = 0x01;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break; 
		
//		case 0x0403 : //目标跟踪
//		usart3_data->send_data[14] = (sys_cmd->FTData.Target.x >> 8) & 0xff ;
//		usart3_data->send_data[15] = sys_cmd->FTData.Target.x & 0xff;
//		usart3_data->send_data[16] = (sys_cmd->FTData.Target.y >> 8) & 0xff ;
//		usart3_data->send_data[17] = sys_cmd->FTData.Target.y & 0xff;
//		usart3_data->send_data[18] = sys_cmd->FTData.TagetID;
//		usart3_data->send_data[19] = 0x00;
//		break;
		
	    case 0x0403 : //停止搜索与跟踪
		usart3_data->send_data[13] = 0x02;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;

		case 0x0404 : //偏心跟踪
		usart3_data->send_data[13] =  sys_cmd->FTData.PositionBiasSet;
		usart3_data->send_data[14] = (sys_cmd->FTData.BiasData.x >> 8) & 0xff;
		usart3_data->send_data[15] = (sys_cmd->FTData.BiasData.x) & 0xff;
		usart3_data->send_data[16] = (sys_cmd->FTData.BiasData.y >> 8) & 0xff;
		usart3_data->send_data[17] = (sys_cmd->FTData.BiasData.y) & 0xff;
		usart3_data->send_data[18] = 0x00;		
		usart3_data->send_data[19] = 0x00;
		break;
		
		case 0x0405 : //数据记录
		usart3_data->send_data[13] = sys_cmd->FTData.SaveDataFlag;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;
		
		case 0x0406 : //图像存储
		usart3_data->send_data[13] = sys_cmd->FTData.SaveImagFlag;
		usart3_data->send_data[14] = sys_cmd->FTData.SaveImagStyle;
		usart3_data->send_data[15] = 0x00;		
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;
		
		case 0x0407 : //算法参数配置
		usart3_data->send_data[13] = 0x00;		
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;

	    case 0x0408 : //激光出光状态
		usart3_data->send_data[13] = sys_cmd->LaserState;		
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;

		case 0x0409 : //波门位置设置
		usart3_data->send_data[13] = (sys_cmd->FTCameraData.Window_Position.x >> 8) & 0xff;
		usart3_data->send_data[14] = (sys_cmd->FTCameraData.Window_Position.x) & 0xff;
		usart3_data->send_data[15] = (sys_cmd->FTCameraData.Window_Position.y >> 8) & 0xff;
		usart3_data->send_data[16] = (sys_cmd->FTCameraData.Window_Position.y) & 0xff;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;
		
		case 0x0410 : //图像算法模式设置
		usart3_data->send_data[13] = sys_cmd->FTData.AlgorithmMode;
		usart3_data->send_data[14] = 0x00;
		usart3_data->send_data[15] = 0x00;
		usart3_data->send_data[16] = 0x00;
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;

		case 0x0411 : //测距值发送
		usart3_data->send_data[13] = (sys_cmd->FTData.Distance >> 24) & 0xff;
		usart3_data->send_data[14] = (sys_cmd->FTData.Distance >> 16) & 0xff;
		usart3_data->send_data[15] = (sys_cmd->FTData.Distance >> 8) & 0xff;
		usart3_data->send_data[16] = (sys_cmd->FTData.Distance) & 0xff;	
		usart3_data->send_data[17] = 0x00;
		usart3_data->send_data[18] = 0x00;
		usart3_data->send_data[19] = 0x00;
		break;


	}
	for(i=20;i<24;i++)
	{
		usart3_data->send_data[i] = 0x00;
	}
	for(i=0;i<usart3_data->send_count-3;i++)
	{
	  sum=sum + usart3_data->send_data[i];
	}
	sum = sum & 0xff;
	usart3_data->send_data[25] = sum ;
	usart3_data->send_data[26] = 0x55;
	usart3_data->send_data[27] = 0xAA;
	
	USART3_DMA_Send(usart3_data->send_data,usart3_data->send_count);
//	for(i = 0; i < usart3_data->send_count; i++)
//	{ 
//	usart_data_transmit(UART3,usart3_data->send_data[i]);
//	while (RESET == usart_flag_get(UART3, USART_FLAG_TBE)); /* Wait Tx data register empty */
//  }
}

/*
 *@ 函数名称: USART5_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart5_data)
 *@ 功能描述：发送  //调焦机构
 *@ 参数说明: 
 *@ 返回数据: 无
*/
int iii = 0;
void USART5_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart5_data)
{
	uint8_t i=0;
    
	switch(sys_cmd->FocusData.workState.set)
	{
		  case Focus_sts: //状态获取
//			usart5_data->send_count = 6;
//			usart5_data->send_data[0] = 0x31;
//	    usart5_data->send_data[1] = 0x20;
//	    usart5_data->send_data[2] = 0x73;
//	    usart5_data->send_data[3] = 0x74;
//		  usart5_data->send_data[4] = 0x73;
//		  usart5_data->send_data[5] = 0x0A;
			sprintf((char *)usart5_data->send_data,"1 sts\n1 sts\n");
			usart5_data->send_count = strlen((const char *)usart5_data->send_data);
			break;

        case Focus_zsp: //零位设置
//			usart5_data->send_count = 13;
//			usart5_data->send_data[0] = 0x31;
//	    usart5_data->send_data[1] = 0x20;
//	    usart5_data->send_data[2] = 0x7A;
//	    usart5_data->send_data[3] = 0x65;
//		  usart5_data->send_data[4] = 0x72;
//		  usart5_data->send_data[5] = 0x6F;
//			usart5_data->send_data[6] = 0x20;
//	    usart5_data->send_data[7] = 0x73;
//	    usart5_data->send_data[8] = 0x74;
//	    usart5_data->send_data[9] = 0x61;
//		  usart5_data->send_data[10] = 0x72;
//		  usart5_data->send_data[11] = 0x74;
//      usart5_data->send_data[11] = 0x0A;
        	sprintf((char *)usart5_data->send_data,"1 cfg zsp=%f\n1 cfg zsp=%f\n",sys_cmd->FocusData.angleFloat,sys_cmd->FocusData.angleFloat);
			usart5_data->send_count = strlen((const char *)usart5_data->send_data);
			break;	
	    case Focus_save: //保存参数
			sprintf((char *)usart5_data->send_data,"1 sav\n1 sav\n");
			usart5_data->send_count = strlen((const char *)usart5_data->send_data);
			break;
				
		case 0x11 : // 相对位置运行调焦+
		// usart5_data->send_count = 16;
		// usart5_data->send_data[0] = 0x31;
		// usart5_data->send_data[1] = 0x20;
		// usart5_data->send_data[2] = 0x72;
		// usart5_data->send_data[3] = 0x6D;
		// usart5_data->send_data[4] = 0x76;
		// usart5_data->send_data[5] = 0x20;
		// usart5_data->send_data[6] = 0x35;
		// usart5_data->send_data[7] = 0x30;
		// usart5_data->send_data[8] = 0x30;
		// usart5_data->send_data[9] = 0x30;
		// usart5_data->send_data[10] = 0x0A;
		
		// usart5_data->send_data[11] = 0x30;
		// usart5_data->send_data[12] = 0x00;
		// usart5_data->send_data[13] = 0x72;
		// usart5_data->send_data[14] = 0x6D;
		// usart5_data->send_data[15] = 0x76;
		// usart5_data->send_data[16] = 0x20;
		// usart5_data->send_data[17] = 0x35;
		// usart5_data->send_data[18] = 0x30;
		// usart5_data->send_data[19] = 0x30;
		// usart5_data->send_data[20] = 0x00;
		sprintf((char *)usart5_data->send_data,"1 rmv %d\n1 rmv %d\n",sys_cmd->FocusData.PositonGuide,sys_cmd->FocusData.PositonGuide);
		usart5_data->send_count = strlen((const char *)usart5_data->send_data);

		break;
		
		case 0x22 : // 相对位置运行调焦-
		// usart5_data->send_count = 17;
		// usart5_data->send_data[0] = 0x31;
		// usart5_data->send_data[1] = 0x20;
		// usart5_data->send_data[2] = 0x72;
		// usart5_data->send_data[3] = 0x6D;
		// usart5_data->send_data[4] = 0x76;
		// usart5_data->send_data[5] = 0x20;
		// usart5_data->send_data[6] = 0x2D;
		// usart5_data->send_data[7] = 0x35;
		// usart5_data->send_data[8] = 0x30;
		// usart5_data->send_data[9] = 0x30;
		// usart5_data->send_data[10] = 0x30;
		// usart5_data->send_data[11] = 0x0A;

		// usart5_data->send_data[12] = 0x30;
		// usart5_data->send_data[13] = 0x00;
		// usart5_data->send_data[14] = 0x72;
		// usart5_data->send_data[15] = 0x6D;
		// usart5_data->send_data[16] = 0x76;
		// usart5_data->send_data[17] = 0x20;
		// usart5_data->send_data[18] = 0x2D;
		// usart5_data->send_data[19] = 0x35;
		// usart5_data->send_data[20] = 0x30;
		// usart5_data->send_data[21] = 0x30;
		// usart5_data->send_data[22] = 0x30;	
		// usart5_data->send_data[23] = 0x00;
		sprintf((char *)usart5_data->send_data,"1 rmv %d\n1 rmv %d\n",sys_cmd->FocusData.PositonGuide,sys_cmd->FocusData.PositonGuide);
		usart5_data->send_count = strlen((const char *)usart5_data->send_data);
		break;		
	}
	#if USART5_RX_BY_IDLE_DMA
	USART5_DMA_Send(usart5_data->send_data,usart5_data->send_count);
	#else
	  for(i = 0; i < usart5_data->send_count; i++)
		{ 
			usart_data_transmit(USART5,usart5_data->send_data[i]);
			while (RESET == usart_flag_get(USART5, USART_FLAG_TBE)); /* Wait Tx data register empty */
		}
	#endif


}

/*
 *@ 函数名称: USART6_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart6_data)
 *@ 功能描述：发送  //电调镜
 *@ 参数说明: 
 *@ 返回数据: 无
*/

void USART6_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart6_data)
{	
	uint8_t i=0;
	uint8_t sum=0;
	usart6_data->send_count = USART6_SEND_LENGTH;
	usart6_data->send_data[0] = 0x7E;
	usart6_data->send_data[6] = sys_cmd->DTData.workState.set;
	switch(sys_cmd->DTData.workState.set)
	{
		case 0x00 :
	    usart6_data->send_data[1] = (sys_cmd->DTData.angleGuide.x)>>8 & 0xff;  //高位在前
	    usart6_data->send_data[2] = (sys_cmd->DTData.angleGuide.x) & 0xff;
		usart6_data->send_data[3] = (sys_cmd->DTData.angleGuide.y)>>8 & 0xff;
	    usart6_data->send_data[4] = (sys_cmd->DTData.angleGuide.y ) & 0xff;
		usart6_data->send_data[5] = 0x00;
		break;
	}
	  
	for(i=1;i<usart6_data->send_count -1;i++)
	{
	  sum=sum+usart6_data->send_data[i];
	}
	sum = sum & 0xff;
	usart6_data->send_data[7] = sum ;
	
	USART6_DMA_Send(usart6_data->send_data,usart6_data->send_count);
	// for(i = 0; i < usart6_data->send_count; i++)
	// { 
	// 	usart_data_transmit(UART6,usart6_data->send_data[i]);
	// 	while (RESET == usart_flag_get(UART6, USART_FLAG_TBE)); /* Wait Tx data register empty */
	// }
}
/*
 *@ 函数名称: USART7_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart7_data)
 *@ 功能描述：发送  //电调镜
 *@ 参数说明: 
 *@ 返回数据: 无
*/

void USART7_SendComBusFrame(ISYS_RCV *sys_cmd, UsartData_Type *usart7_data)
{	
	uint8_t i=0;
	uint8_t sum=0;
	usart7_data->send_count = USART7_SEND_LENGTH;
	usart7_data->send_data[0] = 0x7E;
	usart7_data->send_data[1] = sys_cmd->DTData.workState.set;
	switch(sys_cmd->DTData.workState.set)
	{
		case 0x02 :
	  usart7_data->send_data[2] = (sys_cmd->DTData.Guildx.float_div.byte4);  //高位在前
	  usart7_data->send_data[3] = (sys_cmd->DTData.Guildx.float_div.byte3);
	  usart7_data->send_data[4] = (sys_cmd->DTData.Guildx.float_div.byte2);
	  usart7_data->send_data[5] = (sys_cmd->DTData.Guildx.float_div.byte1);
	  usart7_data->send_data[6] = (sys_cmd->DTData.Guildy.float_div.byte4);  //高位在前
	  usart7_data->send_data[7] = (sys_cmd->DTData.Guildy.float_div.byte3);
	  usart7_data->send_data[8] = (sys_cmd->DTData.Guildy.float_div.byte2);
	  usart7_data->send_data[9] = (sys_cmd->DTData.Guildy.float_div.byte1);
	  usart7_data->send_data[10] = 0x00;
		break;
		
		case 0x01 :
		for(i=2;i<11;i++)
		{
			usart7_data->send_data[i] = 0x00;
		}
		break;
	}
	  
	for(i=0;i<usart7_data->send_count -1;i++)
	{
	  sum=sum+usart7_data->send_data[i];
	}
	sum = sum & 0xff;
	usart7_data->send_data[USART7_SEND_LENGTH-1] = sum ;

	#if USART7_RX_BY_IDLE_DMA
	USART7_DMA_Send(usart7_data->send_data,usart7_data->send_count);
	#else
	for(i = 0; i < usart7_data->send_count; i++)
	{ 
		usart_data_transmit(UART7,usart7_data->send_data[i]);
		while (RESET == usart_flag_get(UART7, USART_FLAG_TBE)); /* Wait Tx data register empty */
	}
	#endif
}


/*
 *@ 函数名称: UpdataUsart2CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart2_cmd)
 *@ 功能描述：解析串口2（系统）通讯指令
 *@ 参数说明: 
 *@ 返回数据: 无
*/
int16_t last_state = 0;
void UpdataUsart1CMD(ISYS_RCV *sys_cmd,UsartData_Type *usart1_cmd)
{
   int16_t DTtempX;
    int16_t DTtempY;
	uint16_t cmd_ident=(usart1_cmd->recv_data[11]); //报文头
	uint16_t mod = usart1_cmd->recv_data[12];
	sys_cmd->FrameLen = (usart1_cmd->recv_data[3]<<8 + usart1_cmd->recv_data[4]); //帧长		  
	switch (cmd_ident)
	{
		case 0x01:
		if(mod == 0x10)
		{
			sys_cmd->DataFlow.Forcus =true;
			sys_cmd->FocusData.workState.set = Focus_sts;
		}

		else if(mod == 0x07)   //激光出光状态
		{
			sys_cmd->DataFlow.PrecisionImge = true;
			sys_cmd->CMD_TO_FPGA = 0x0408;
			sys_cmd->LaserState = usart1_cmd->recv_data[13];  //1 ：开始出光 0 结束出光
		}
		break;
		case 0x05:     
		if(mod == 0x14)	//精跟调焦平台
		{
			if(usart1_cmd->recv_data[13] == 0x11)
			{
			   sys_cmd->FocusData.workState.set = 0x11;    //调焦+	
			   sys_cmd->FocusData.PositonGuide = 2000;//脉冲数 
			}
			else if(usart1_cmd->recv_data[13] == 0x22)
			{
				sys_cmd->FocusData.workState.set = 0x22;    //调焦-	
				sys_cmd->FocusData.PositonGuide = -2000;//脉冲数 
			}
			else if(usart1_cmd->recv_data[13] == 0x33)
			{
				sys_cmd->FocusData.workState.set = 0x33;    //零位设置	
			}
			else if(usart1_cmd->recv_data[13] == 0x44)
			{
				sys_cmd->FocusData.workState.set = 0x44;    //保存参数	
			}
			else if(usart1_cmd->recv_data[13] == 0x55)
			{
				sys_cmd->FocusData.workState.set = 0x55;    //状态查询	
			}
			sys_cmd->DataFlow.Forcus =true;
	
		}
		else if(mod == 0x15)	//精跟图像板-目标搜索开启
		{
			sys_cmd->DataFlow.PrecisionImge =true;
			sys_cmd->FTData.workState.set = usart1_cmd->recv_data[13]; //01开启
			sys_cmd->CMD_TO_FPGA = 0x0401;
		}
		
		else if(mod == 0x16)	//精跟图像板-目标搜索停止
		{
			sys_cmd->DataFlow.PrecisionImge =true;
			sys_cmd->FTData.workState.set = usart1_cmd->recv_data[13];   //02 停止
			sys_cmd->CMD_TO_FPGA = 0x0403;
		}
		else if(mod == 0x17)	//偏心跟踪
		{
			sys_cmd->DataFlow.PrecisionImge =true;
			sys_cmd->FTData.workState.set = 0x04;
			sys_cmd->FTData.PositionBiasSet =  usart1_cmd->recv_data[13];
			sys_cmd->FTData.BiasData.x =  (usart1_cmd->recv_data[14] << 8) + (usart1_cmd->recv_data[15]) ;
			sys_cmd->FTData.BiasData.y =  (usart1_cmd->recv_data[16] << 8) + (usart1_cmd->recv_data[17]) ;
			sys_cmd->CMD_TO_FPGA = 0x0404;
		}
		else if(mod == 0x18)	//数据记录
		{
			sys_cmd->DataFlow.PrecisionImge =true;
			sys_cmd->FTData.workState.set = 0x18;
			sys_cmd->FTData.SaveDataFlag = usart1_cmd->recv_data[13];   //0 停止  1 记录
			sys_cmd->CMD_TO_FPGA = 0x0405;
			
		}
		else if(mod == 0x19)	//图像储存
		{
			sys_cmd->DataFlow.PrecisionImge = true;
			sys_cmd->FTData.workState.set = 0x19;
			sys_cmd->FTData.SaveImagFlag = usart1_cmd->recv_data[13];   //0 停止  1 开始
			sys_cmd->FTData.SaveImagStyle = usart1_cmd->recv_data[14];  // 0 yuv格式  1 h264格式
			sys_cmd->CMD_TO_FPGA = 0x0406;
		}
//		else if(mod == 0x20)	//算法参数配置
//		{
//			sys_cmd->DataFlow.PrecisionImge = true;
//			sys_cmd->CMD_TO_FPGA = 0x0407;
//		}
		else if(mod == 0x20)	//算法模式设置
		{
			sys_cmd->DataFlow.PrecisionImge = true;
			sys_cmd->FTData.AlgorithmMode = usart1_cmd->recv_data[13]; //00 01 02 03 
			sys_cmd->CMD_TO_FPGA = 0x0410;
		}
		else if(mod == 0x21)   //测距数据发送
		{
			sys_cmd->DataFlow.PrecisionImge =true;    
			sys_cmd->CMD_TO_FPGA = 0x0411;
			sys_cmd->FTData.Distance = (usart1_cmd->recv_data[13]<<24) + (usart1_cmd->recv_data[14]<<16) + (usart1_cmd->recv_data[15]<<8) + (usart1_cmd->recv_data[16]); //测距值
		} 

		else if(mod == 0x07) //波门位置设置
		{
			sys_cmd->DataFlow.FTCamera = true;
			sys_cmd->FTCameraData.Window_Position.x = (usart1_cmd->recv_data[13]<<8) + (usart1_cmd->recv_data[14]); //X轴位置
			sys_cmd->FTCameraData.Window_Position.y  =  (usart1_cmd->recv_data[15]<<8) + (usart1_cmd->recv_data[16]);        //Y轴位置
			sys_cmd->CMD_TO_FPGA = 0x0409;

		}
		else if(mod == 0x08)	//曝光设置
		{
			sys_cmd->DataFlow.FTCamera = true;
			sys_cmd->FTCameraData.ShutsetFlag = usart1_cmd->recv_data[13]; //曝光标志设置 0自动 1手动
			sys_cmd->FTCameraData.Shut_time = (usart1_cmd->recv_data[14]<<8) + (usart1_cmd->recv_data[15]); //曝光时间 us
			sys_cmd->CMD_TO_FPGA = 0x0306;
		}
		else if(mod == 0x09)	//增益设置
		{
			sys_cmd->DataFlow.FTCamera = true;
			sys_cmd->FTCameraData.GainSetflag = usart1_cmd->recv_data[13]; //增益标志设置 0自动 1手动			   
			sys_cmd->FTCameraData.Gain = (usart1_cmd->recv_data[14]<<8) + (usart1_cmd->recv_data[15]); //增益值设置 0.01 范围0-2400
			if(sys_cmd->FTCameraData.Gain > 2000)
			{
				sys_cmd->FTCameraData.Gain = 2000;
			}
			sys_cmd->CMD_TO_FPGA = 0x0307;
		}
		break;

		case 0x08:   //电调镜
		sys_cmd->DataFlow.DT = true;
		#if GW_3
        if(mod == 0x01) //电调镜指向
		{
			sys_cmd->DTData.workState.set = 0x02;
			DTtempX = (usart1_cmd->recv_data[13]<<8) + (usart1_cmd->recv_data[14]);
			DTtempY = (usart1_cmd->recv_data[15]<<8) + (usart1_cmd->recv_data[16]);
			sys_cmd->DTData.Guildx.fData =  (float32_t)(DTtempX); //X轴 
			sys_cmd->DTData.Guildy.fData =  (float32_t)(DTtempY); //Y轴 
			if(sys_cmd->DTData.Guildx.fData >1500)
			{
				sys_cmd->DTData.Guildx.fData  = 1500;
			}
			else if(sys_cmd->DTData.Guildx.fData  < -1500)
			{
				sys_cmd->DTData.Guildx.fData = -1500;
			}

			if(sys_cmd->DTData.Guildy.fData  >1500)
			{
				sys_cmd->DTData.Guildy.fData = 1500;
			}
			else if(sys_cmd->DTData.Guildy.fData < -1500)
			{
				sys_cmd->DTData.Guildy.fData = -1500;
			}


		}
		if(mod == 0x01) //电调镜模式
		{
			sys_cmd->DTData.workState.set = 0x01;
		}
		#else
		if(mod == 0x01) //电调镜指向
		{
			sys_cmd->DTData.workState.set = 0x00;
			sys_cmd->DTData.angleGuide.x =  (usart1_cmd->recv_data[13]<<8) + (usart1_cmd->recv_data[14]); //X轴 
			sys_cmd->DTData.angleGuide.y =  (usart1_cmd->recv_data[15]<<8) + (usart1_cmd->recv_data[16]); //Y轴 
			if(sys_cmd->DTData.angleGuide.x >1500)
			{
				sys_cmd->DTData.angleGuide.x = 1500;
			}
			else if(sys_cmd->DTData.angleGuide.x < -1500)
			{
				sys_cmd->DTData.angleGuide.x = -1500;
			}

			if(sys_cmd->DTData.angleGuide.y >1500)
			{
				sys_cmd->DTData.angleGuide.y = 1500;
			}
			else if(sys_cmd->DTData.angleGuide.y < -1500)
			{
				sys_cmd->DTData.angleGuide.y = -1500;
			}


		}
		if(mod == 0x02) //电调镜模式
		{
			sys_cmd->DTData.workState.set = 0x01;
		}
		#endif
		break;		
		case 0x09:     //滤光片

		#if GW_3
		if(mod == 0x01)	
		{
			sys_cmd->FilterData.workState.set = 0x01;
			sys_cmd->DataFlow.Filter = true;
			sys_cmd->FilterData.workState.set = true;
			sys_cmd->FilterData.FilterNum.set = usart1_cmd->recv_data[13];   //1-3序号
		}
		if(mod == 0x02)	  //光轴校正控制
		{
			sys_cmd->FilterData.workState.set = 0x02;
			sys_cmd->DataFlow.Axis_correct = true;
			sys_cmd->Axiscorrect.Move_Distance = (usart1_cmd->recv_data[13]<<8) + (usart1_cmd->recv_data[14]); //移动位移  um
			if(sys_cmd->Axiscorrect.Move_Distance >0)
			{
				sys_cmd->Axiscorrect.Move_Distance = 18;
			}
			else if(sys_cmd->Axiscorrect.Move_Distance < 0)
			{
				sys_cmd->Axiscorrect.Move_Distance = -16;
			}

		}
		#else
		if(mod == 0x01)	
		{
			sys_cmd->FilterData.workState.set = 0x01;
			sys_cmd->DataFlow.Filter = true;
			sys_cmd->FilterData.workState.set = true;
			sys_cmd->FilterData.FilterNum.set = usart1_cmd->recv_data[13];   //1-3序号
		}
		if(mod == 0x02)	  //光轴校正控制
		{
			sys_cmd->FilterData.workState.set = 0x01;
			sys_cmd->Axiscorrect.AXIS_Correct_State = (usart1_cmd->recv_data[13]<<8) + (usart1_cmd->recv_data[14]); //移动位移  um
			if(last_state != sys_cmd->Axiscorrect.AXIS_Correct_State)
			{
				sys_cmd->DataFlow.Filter = true;
			}
			if(sys_cmd->Axiscorrect.AXIS_Correct_State == 0)
			{
				sys_cmd->Axiscorrect.Move_Distance = -2000;
			}
			else if(sys_cmd->Axiscorrect.AXIS_Correct_State == 1)
			{
				sys_cmd->Axiscorrect.Move_Distance = 2000;
			}
			last_state = sys_cmd->Axiscorrect.AXIS_Correct_State;

		}
		#endif
		break;	
	}
}


uint16_t usart1_send_count=0;
uint32_t usart1_send_count11=0;
bool flagfocus = false;
void Updata_UsartCmd(void)
{ 
  /********解析接收的数据***********************/	
	if(usart1_data.RecvOkFlag)	 
	{		 
		usart1_send_count=0;	 
		usart1_data.RecvOkFlag=0;
		UpdataUsart1CMD(&SYS_Data,&usart1_data);  //解析来自系统的指令	  
	}
	if(usart2_data.RecvOkFlag)	 
	{		  
		usart2_data.RecvOkFlag = false;
		UpdataUsart2CMD(&SYS_Data,&usart2_data);  //解析来自滤光片的数据
	}
	if(usart3_data.RecvOkFlag)	 
	{		  
		usart3_data.RecvOkFlag = false;
		UpdataUsart3CMD(&SYS_Data,&usart3_data);  //解析来自FPGA的数据
	}
	#if GW_3
	if(usart7_data.RecvOkFlag)	 
	{		  
		usart7_data.RecvOkFlag = false;
		UpdataUsart7CMD(&SYS_Data,&usart7_data);  //解析来自电调镜数据
	}
	#else
    if(usart6_data.RecvOkFlag)	 
	{		  
		usart6_data.RecvOkFlag = false;
		UpdataUsart6CMD(&SYS_Data,&usart6_data);  //解析来自电调镜数据
	}
	#endif

	  /***************给分系统发送指令  ***********/	
		#if GW_3
		//滤光片数据
		if(SYS_Data.DataFlow.Filter) 
		{	
			USART2_SendComBusFrame(&SYS_Data, &usart2_data);
			SYS_Data.DataFlow.Filter=false;
		}
		//光轴校正数据
		if(SYS_Data.DataFlow.Axis_correct) 
		{	
			USART2_SendComBusFrame(&SYS_Data, &usart2_data);
			SYS_Data.DataFlow.Axis_correct=false;
		}
		//电调镜数据发送
		if(SYS_Data.DataFlow.DT) 		  
		{	
			USART7_SendComBusFrame(&SYS_Data,&usart7_data);
			SYS_Data.DataFlow.DT = false;	 
		}
		#else
		//滤光片数据
		if(SYS_Data.DataFlow.Filter) 
		{	
			USART2_SendComBusFrame(&SYS_Data, &usart2_data);
			SYS_Data.DataFlow.Filter=false;
		}
		//调焦机构
		if(SYS_Data.DataFlow.Forcus) 
		{
				SYS_Data.DataFlow.Forcus=false;
				gpio_bit_write(GPIOB, GPIO_PIN_5,SET);   //将485使能引脚拉?
				USART5_SendComBusFrame(&SYS_Data, &usart5_data);
				//delay_1ms(1000);    //GD32F470  USE_STDPERIPH_DRIVER.GD32F4XX_CL	
				gpio_bit_write(GPIOB, GPIO_PIN_5,RESET);   //将485使能引脚拉低
		}
		else
		{
			SYS_Data.FocusData.workState.set = Focus_sts;

			// if (flagfocus)
			// {
			// 	SYS_Data.FocusData.workState.set = Focus_Plus;
			// }
			// flagfocus =false;
			
			SYS_Data.DataFlow.Forcus = true;
		}

		// {
		// 	SYS_Data.DataFlow.Forcus = true;
		// 	SYS_Data.FocusData.workState.set = Focus_sts;
		// }
		//电调镜数据发送
		if(SYS_Data.DataFlow.DT) 		  
		{	
			USART6_SendComBusFrame(&SYS_Data,&usart6_data);
			SYS_Data.DataFlow.DT = false;	 
		}
		#endif
		
		//发给FPGA相机信息
		if(SYS_Data.DataFlow.FTCamera)  
		{		
			SYS_Data.DataFlow.FTCamera = false;
			USART3_SendComBusFrame(&SYS_Data, &usart3_data);
		}
		//发送相机的需要连发3条指令
		if(SYS_Data.CMD_TO_FPGA == 0x0306)
		{
			SYS_Data.CMD_TO_FPGA = 0x0304;
			SYS_Data.DataFlow.FTCamera = true;
		}
		else if(SYS_Data.CMD_TO_FPGA == 0x0304)
		{
			SYS_Data.CMD_TO_FPGA = 0x0305;
			SYS_Data.DataFlow.FTCamera = true;
		}

		if(SYS_Data.CMD_TO_FPGA == 0x0307)
		{
			SYS_Data.CMD_TO_FPGA = 0x0301;
			SYS_Data.DataFlow.FTCamera = true;
		}



		
		//发给FPGA的图像板信息
		if(SYS_Data.DataFlow.PrecisionImge)  
		{		
			SYS_Data.DataFlow.PrecisionImge = false;
			USART3_SendComBusFrame(&SYS_Data, &usart3_data);
		}	
		
		if(SYS_Data.FilterData.Selftest == true)
		{		
				if(usart3_data.recv_data[19] == 1)
				{
						SYS_Data.DataFlow.Filter = true;
						SYS_Data.FilterData.workState.set = 0x01;
						SYS_Data.FilterData.FilterNum.set = 0x01;
					  SYS_Data.FilterData.Selftest = false;
				}
		}

	
	/***************回传信息给MCUA***********/

	if((usart1_send_count>=10))//20Hz一次返回周期上报信息
	{
		usart1_send_count=0;
		USART1_SendComBusFrame(&SYS_Data,&usart1_data); //返回数据给综控
	}
	 //gpio_bit_write(GPIOB, GPIO_PIN_5,RESET);   //将485使能引脚拉低
}
