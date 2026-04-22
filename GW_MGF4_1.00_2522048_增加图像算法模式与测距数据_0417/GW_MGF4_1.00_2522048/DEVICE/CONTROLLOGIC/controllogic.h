#ifndef CONTROLLOGIC_H
#define CONTROLLOGIC_H

//#include "rkx_gd32f470vx.h"
#include "datastore.h"
#include "pid.h"
#include "stdbool.h"

typedef enum
{
    
    Mode_Nodriver = 0x00,    // ????
    Mode_OpenLoop = 0x03,    // ????
    Mode_Calib = 0x05,       // ????
    Mode_Point = 0x01,       // ????
    Mode_XSinWave = 0x04,  // X?????
    Mode_Speed = 0x02,  // ????
    Mode_DoubleLoopControl = 0x06, // ??????????a
}FSM_SYS_ENUM;

typedef enum
{
    
    Simulation_gain = 0x01,    // 模拟增益
    Black_level_correct = 0x02,//黑电平校正
    Black_level_correctValue = 0x03, //黑电平校正值
    Shutter_mode = 0x04,       // 曝光模式
    Shutter_time = 0x05,  // 曝光时间
}FT_Camera_ENUM;

typedef enum
{
	Focus_Plus = 0x11, //调焦+
    Focus_Reduce = 0x22, //调焦-
	Focus_zsp = 0x33,//零位设置
	Focus_save = 0x44,//保存参数
	Focus_sts  = 0x55, //状态查询
}Focus_ENUM;
//*************?????*****************//
typedef volatile struct{
    Struct2Float Eddy; //?????
    Struct2Float Angle;// ??????? --?? :1"
    float temp; //?? ?
}RCV_Sensor;

typedef volatile struct
{
    unsigned char   workState;        // 0:?????PID?? ?????
    unsigned char   fsmAddress;       // ?????
    RCV_Sensor      sensorData;       // ?????
    Struct2int      angleGuide;       // ??????? ?? :1"
    Struct2Float    angleLast;        // ??????? ?? :1"
    Struct2Float    angleMiss;        // ???? ?? :1"   --- ???
    PID             pidx;             // X???PID??
    PID             pidy;             // Y???PID??
    float           AMPL;             // ???? --- "
    float           Freq;             // ???? --- Hz
    float           Period;           // ???? --- S
}IFSM_RCV;

typedef volatile struct
{
    Struct2Float    speedNow;             // ???? --- "
   
}IFSM_LC;  //关于LC算法的结构体


extern volatile IFSM_RCV  FSM_Data;


typedef volatile struct
{
	uint16_t  Head;     //帧头2字节
	uint8_t   Version;  //协议版本1字节
	uint16_t  FrameLen; //帧长2字节
	uint16_t  Cmdtype;  //指令类型2字节

		
}MCUB_RCV_MCUA; //MCU接收

typedef volatile struct
{
    Struct2int angleGuide;//引导角度
	Float_4byte Guildx;//引导角度X
	Float_4byte Guildy;//引导角度y
	Float_4byte anglex;//实际角度
	Float_4byte angley;//实际角度
	Float_4byte MissAnglex;//脱靶量X
	Float_4byte MissAngley;//脱靶量Y
	Struct2Uint8 workState; // 当前返回模式
	uint16_t   Error;     //故障位
}DT_RCV; //电调镜结构


typedef volatile struct
{
	Struct2Uint8 workState; // 工作模式
	int32_t   PositonGuide;//引导位置脉冲数
	int16_t   angle;//实际角度
	float     angleFloat;//原始实际角度
	uint8_t   FocusStase; //状态
	uint8_t   DeviceID;  //设备号反馈
	uint8_t   FeedBack_ID;  //反馈号

}Focus_RCV; //调焦结构体


typedef volatile struct
{
    Struct2Uint8 workState;// 滤光片工作模式
	Struct2int AngleGuid;  //电机引导位置
	Struct2int Angle;  //实际引导位置
	Struct2Uint8 FilterNum;//滤光片序号	
	uint8_t FilterState;   //滤光片状态
	uint8_t Error;    //故障位  
	uint8_t AxiCorrectState;    //故障位 
	uint8_t Selftest;  //自检
}FilterPlate_RCV; //滤光片结构体

typedef volatile struct
{
	Struct2Uint16 Target;//坐标信息
    uint8_t   TagetID;   //目标ID
	uint8_t   PositionBiasSet;//设置偏心跟踪位置
	Struct2int BiasData;//像素偏移
	uint8_t   SaveDataFlag; //启动记录标志
    uint8_t   SaveImagFlag; //启动图像存储标志
	uint8_t   SaveImagStyle; //图像存储格式
	uint8_t   Search_stat;//图像搜索状态
    uint8_t   Tracking_stat;//图像跟踪状态
	Struct2Uint8 workState;// 滤光片工作模式
	uint16_t  cmd;
	uint8_t   AlgorithmMode;//  //算法模式
		uint32_t  Distance; //测距值
}FineTracking_RCV; //精跟图像结构体

typedef volatile struct
{
	uint8_t   wokemode; //工作模式
	uint16_t  Gain;     //增益
	uint16_t  Cmd_addr; //命令地址
	uint8_t   correctValue; //校正值
	uint8_t   correctFlag; //校正标志
	uint8_t   ShutsetFlag;//曝光模式
	uint16_t  Shut_time;//曝光时间
	uint8_t   GainSetflag;//增益设置标志
	uint8_t   Version;  //协议版本1字节
	uint16_t  FrameLen; //帧长2字节
	uint8_t   SendId;   //发送方标识1字节
	uint8_t   RcvId;    //接收方标识1字节
	uint16_t  Cmd;  //指令类型2字节
	uint32_t  ShutTime_now; //相机曝光时间
    Struct2int Window_Position; //波门位置设置
}FTCamera_RCV; //精跟相机结构体

typedef volatile struct
{
	uint16_t  Head;     //帧头2字节
	uint8_t   Version;  //协议版本1字节
	uint16_t  FrameLen; //帧长2字节
	uint8_t   SendId;   //发送方标识1字节
	uint8_t   RcvId;    //接收方标识1字节
	uint32_t  Reserve;  //保留字节4字节
	uint16_t  Cmdtype;  //指令类型2字节
	uint8_t   Checksum; //校验和
	uint16_t  End;      //帧尾2字节

	
}CoarseTracking_RCV; //粗跟图像结构体


typedef volatile struct
{
	uint16_t  Head;     //帧头2字节
	uint8_t   Version;  //协议版本1字节
	uint16_t  FrameLen; //帧长2字节
	uint8_t   SendId;   //发送方标识1字节
	uint8_t   RcvId;    //接收方标识1字节
	uint32_t  Reserve;  //保留字节4字节
	uint16_t  Cmdtype;  //指令类型2字节
	uint8_t   Checksum; //校验和
	uint16_t  End;      //帧尾2字节

	
}CTCamera_RCV; //粗跟相机


typedef volatile struct
{
	uint16_t  Head;     //帧头2字节
	uint8_t   Version;  //协议版本1字节
	uint16_t  FrameLen; //帧长2字节
	uint8_t   SendId;   //发送方标识1字节
	uint8_t   RcvId;    //接收方标识1字节
	uint32_t  Reserve;  //保留字节4字节
	uint16_t  Cmdtype;  //指令类型2字节
	uint8_t   Checksum; //校验和
	uint16_t  End;      //帧尾2字节
	
}FOG_RCV; //光纤陀螺

typedef volatile struct
{
	int16_t Move_Distance; 
	int16_t AXIS_Correct_State;
}AXIS_CORRECT_RCV; //光轴校正

typedef volatile struct
{
    unsigned char   workState;     
	Cmd_flow        DataFlow;     //数据流向             
	uint8_t         SystemMod;    //系统工作模式
	IFSM_RCV        FsmData;      //精跟快反数据 
	FOG_RCV         FOGData;      //光纤陀螺数据
	CTCamera_RCV    CTCameraData; //粗跟相机数据
	CoarseTracking_RCV  CTData;   //粗跟图像数据
	FTCamera_RCV    FTCameraData; //精跟相机数据
	FineTracking_RCV FTData;      //精跟图像数据
	FilterPlate_RCV  FilterData;  //滤光片数据
	Focus_RCV        FocusData;    //调焦数据
	DT_RCV           DTData;       //电调镜数据
	AXIS_CORRECT_RCV Axiscorrect;  //
	uint32_t         workTime;
	bool             SeifCheckFlag;
	uint16_t         FrameLen; //帧长2字节
	uint16_t         CMD_TO_FPGA;
	uint8_t          LaserState;  
}ISYS_RCV; 

typedef volatile struct
{
	uint8_t  Workmode;
	
	uint8_t cautuMode;
	uint8_t   Checksum; //校验和
	uint16_t  End;      //帧尾2字节
	
}SYS_RCV; //转台接口



void SystemRunning(void);
void MessageRunning(void);



#endif 
