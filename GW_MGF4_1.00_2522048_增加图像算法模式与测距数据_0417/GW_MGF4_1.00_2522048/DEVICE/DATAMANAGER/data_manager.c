#include "data_manager.h"
#include "datastore.h"
#include "controllogic.h"

extern IFSM_RCV FSM_Data;


void Usart_UpDate(uint8_t *pRcvData)
{
   uint8_t  Model=0;
	// uint16_t  CalValue_x=0;
	 Float_4byte MasterData={0};
   Model=(uint8_t)pRcvData[33];
	 //CalValue_x=pRcvData
   if(Model==3) //定点引导
	 {
	   FSM_Data.workState=Mode_Point;
	   MasterData.float_div.byte1=pRcvData[9];
		 MasterData.float_div.byte2=pRcvData[10];
		 MasterData.float_div.byte3=pRcvData[11];
		 MasterData.float_div.byte4=pRcvData[12];
		 FSM_Data.pidx.Kp=MasterData.fData;
		
		 MasterData.float_div.byte1=pRcvData[13];
		 MasterData.float_div.byte2=pRcvData[14];
		 MasterData.float_div.byte3=pRcvData[15];
		 MasterData.float_div.byte4=pRcvData[16];
		 FSM_Data.pidx.Ki=MasterData.fData;
		 
		 MasterData.float_div.byte1=pRcvData[17];
		 MasterData.float_div.byte2=pRcvData[18];
		 MasterData.float_div.byte3=pRcvData[19];
		 MasterData.float_div.byte4=pRcvData[20];
		 FSM_Data.pidx.Kd=MasterData.fData;
		 
		 MasterData.float_div.byte1=pRcvData[1];
		 MasterData.float_div.byte2=pRcvData[2];
		 MasterData.float_div.byte3=pRcvData[3];
		 MasterData.float_div.byte4=pRcvData[4];
		 if((MasterData.fData>-8000)&&(MasterData.fData<8000))
		 {
		  FSM_Data.angleGuide.x=MasterData.fData;		 
		 }
	 }
		 if(Model==4) //正弦
	 {
	   FSM_Data.workState=Mode_XSinWave;
		 
		 MasterData.float_div.byte1=pRcvData[1];
		 MasterData.float_div.byte2=pRcvData[2];
		 MasterData.float_div.byte3=pRcvData[3];
		 MasterData.float_div.byte4=pRcvData[4];
		 if((MasterData.fData>0)&&(MasterData.fData<300))
		 {
		  FSM_Data.Freq=MasterData.fData;		 
		 }
		 MasterData.float_div.byte1=pRcvData[5];
		 MasterData.float_div.byte2=pRcvData[6];
		 MasterData.float_div.byte3=pRcvData[7];
		 MasterData.float_div.byte4=pRcvData[8];
		 if((MasterData.fData>0)&&(MasterData.fData<8000))
		 {
		  FSM_Data.AMPL=MasterData.fData;		 
		 }
		 		 
	 }
 
}















