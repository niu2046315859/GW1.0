#include "positiondata.h" 
#include "gd32f4xx.h"
#include "controllogic.h"
#include "pid.h"

extern float  Pos_Coeff[401];
uint16_t  pinlv_cnt_sum=555;
uint16_t   line_time=400;
uint16_t   up_time=470;

float Position_N[555]={0};
float Position_X[555]={0};
int16_t Angle_X[555]={0};
int16_t pro_Init[555]={0};
float SpeedBuf[455]={0};
float Step_Volue_up=0;
float Step_Volue_down=0;
float Volume_X=6380;
extern IFSM_LC   LC_Data;
extern IFSM_RCV FSM_Data;
extern uint16_t Tick;
float GuideX=0;
uint16_t t_h=60;
uint16_t t_l=0;
uint16_t v_control_x=75;
float  diff=0;
float A_V_X=0; //匀速段平均速度
float Sum_V=0;
float Speed_Max=-30;
float Speed_Min=-30;
float Diffv_Buf[555]={0};
float V_Control=750;
float S_V_Diff=0;
float S_V_Diff_Last=0; //上一次的调节误差
float Tj_Degree=0; //调节程度判断 >0本轮调节变好，否则变坏
float Linearity=0.003;//线性度
void TriGuide_Step(float *pGuide, uint16_t count ,float ppvolue );
float Adjust_Max=0;
float Adjust_Min=0;
uint16_t  Adjust_Count=0;//调节计数
uint16_t Tj_Cnt_Ser=50; //一共调节的数
uint16_t Tj_K=10; //一次调节的数
float zj=5;

void Speed_Running(void)
{
	 gpio_bit_set(GPIOE, GPIO_PIN_4);
	t_l=t_h+line_time;
	diff=v_control_x*3600/10000;
  GuideX=(float)Position_X[Tick]+(float)Pos_Coeff[Tick];
	Angle_X[Tick]=FSM_Data.sensorData.Angle.x;
	
	DRVStartPID(GuideX,0);		
	LC_Data.speedNow.x=(FSM_Data.sensorData.Angle.x-FSM_Data.angleLast.x)*10000/360;
	FSM_Data.angleLast.x=FSM_Data.sensorData.Angle.x;
	
	if(Tick<t_h)
	{
	  
	}
	
	if((Tick>t_h)&&(Tick<=t_l))
	{		
	 SpeedBuf[Tick-t_h-1]=LC_Data.speedNow.x;
	 Sum_V=Sum_V+LC_Data.speedNow.x;	
	 Diffv_Buf[Tick-t_h-1]=LC_Data.speedNow.x-V_Control;
		
	 if(Speed_Min>Diffv_Buf[Tick-t_h-1])
	 {
	 Speed_Min=Diffv_Buf[Tick-t_h-1];
	 }
	 if(Speed_Max<Diffv_Buf[Tick-t_h-1])
	 {
	 Speed_Max=Diffv_Buf[Tick-t_h-1];	 
	 }		
   
	}
   if(Tick==(t_l+1))
	{
		Adjust_Count++;
	  A_V_X=Sum_V/line_time;
		Sum_V=0;
		S_V_Diff=Speed_Max-Speed_Min;
		Speed_Min=Diffv_Buf[0];
		Speed_Max=Diffv_Buf[0];
		Tj_Degree=S_V_Diff-S_V_Diff_Last;
		//if(A_V_X>)	  
  }	
	
	
  if(Adjust_Count>=36) //5S判断调节一次
	 {		
		 if(Tick==(t_l+2))
  	{
						
		  if(Tj_Degree>0) //说明调节变好
	 	 {
			uint16_t i=0;
			if(Tj_Cnt_Ser*Tj_K<470)
			{
		  for(i=Tj_Cnt_Ser*Tj_K;i<(Tj_Cnt_Ser+1)*Tj_K;i++)
			 {
			   Pos_Coeff[i]=Pos_Coeff[i]+zj;
			   
			 }
		  }
			
		 }
		 else //没有效果
		{
			uint16_t i=0;
		 if(Tj_Cnt_Ser*Tj_K<470)
			{
		  for(i=Tj_Cnt_Ser*Tj_K;i<(Tj_Cnt_Ser+1)*Tj_K;i++)
			 {
			   Pos_Coeff[i]=Pos_Coeff[i]-zj;
			   
			 }
		  }
		 
		}
		 
		 S_V_Diff_Last=S_V_Diff; 
		 Tj_Cnt_Ser++;  //调节下一批
		if(Tj_Cnt_Ser*Tj_K>500)Tj_Cnt_Ser=0;
    }
	 if(Tick==(t_l+4))
	 {
	  Adjust_Max=V_Control+Linearity*V_Control;
		Adjust_Min=V_Control-Linearity*V_Control;
		if(A_V_X>Adjust_Max)
		{	 
		Volume_X=Volume_X-10;
		}
		if(A_V_X<Adjust_Min)
		{
		Volume_X=Volume_X+10;
		}
		if(Volume_X>8000)
	  {
	   Volume_X=8000;
	  }
		Adjust_Count=0;		
	  
	 }
		
	  
	}
	
	TriGuide_Step(Position_X, Tick ,Volume_X ); 
	gpio_bit_reset(GPIOE, GPIO_PIN_4);
	
//	gpio_bit_toggle(GPIOE, GPIO_PIN_4);
}






float buf[555]={0};
void Position_Init(void)
{
	
  int i=0;
	Step_Volue_up=2*Volume_X/up_time;
	Step_Volue_down=2*Volume_X/(pinlv_cnt_sum-up_time);
  for(i=0;i<pinlv_cnt_sum;i++)
  {
		if(i<up_time)
		{
		buf[i]=-Volume_X+Step_Volue_up*i;
		}
	  else
		{
		buf[i]=Volume_X-Step_Volue_down*(i-up_time);
		}
	
	
	}
  for(i=0;i<pinlv_cnt_sum;i++)
  {
		Position_X[i]=(int16_t)buf[i];
	}
	
}


void TriGuide_Step(float *pGuide, uint16_t count ,float ppvolue )
{
 //pGuide
	 int i=0;
	 i=count;
	Step_Volue_up=2*ppvolue/up_time;
	Step_Volue_down=2*ppvolue/(pinlv_cnt_sum-up_time);
  
		if(i<up_time)
		{
		pGuide[i]=-ppvolue+Step_Volue_up*i;
		}
	  else
		{
		pGuide[i]=ppvolue-Step_Volue_down*(i-up_time);
		}
		
}


float  Pos_Coeff[401]={0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0,
0};
