#include "controllogic.h"
#include "pid.h"
#include "motor.h"
#include "combus.h"
#include "positiondata.h" 

//快反镜定义结构
#define RCV_SENSOR {{32768, 32768}, {0.0f, 0.0f}, 0.0f} 
IFSM_LC   LC_Data;
volatile IFSM_RCV FSM_Data = {  Mode_Point,      
                                1,                                              
                                RCV_SENSOR,         
                               { 0, 0 },     
                               { 0, 0 },           
                               { 0, 0 },            
                               PIDX_DEFAULTS,      
                               PIDY_DEFAULTS,       
                               1000,               
                               0,                   
                               0                   
};
//光武伺服
ISYS_RCV SYS_Data;
FT_Camera_ENUM FT_Camera_mode;
extern bool RunningFlag;
uint16_t Tick=0;

void MessageRunning(void)
{
	
	if(RunningFlag)
	{	  	
    RunningFlag=false;	
    Updata_UsartCmd();                              //解析串口数据 
	}
}


