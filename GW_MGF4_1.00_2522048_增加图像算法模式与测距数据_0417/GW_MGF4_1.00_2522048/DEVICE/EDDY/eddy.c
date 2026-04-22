
/***************************************************

 * @brief   电涡流传感器初始化及读取数据
 
 * @date    2022/10/31

 * @author  CHENJIA

****************************************************/

#include "eddy.h"
#include "rkx_gd32f470vx.h"

void delay_spi(uint16_t spi_d)
{
    uint16_t count=0;
	 for(count=0;count<spi_d;count++)
	  {}

}



/*
 *@ 函数名称: Eddy_Init()
 *@ 功能描述: 初始化电涡流IO口及其配置
 *@ 参数说明: 无
 *@ 返回数据: 无
*/
void Eddy_Init(void)
{
  spi_parameter_struct spi_init_struct;
	rcu_periph_clock_enable(RCU_GPIOA);
	rcu_periph_clock_enable(RCU_GPIOC);
	gpio_af_set(GPIOA, GPIO_AF_5, GPIO_PIN_5 | GPIO_PIN_6 );
  gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_5 | GPIO_PIN_6 );
  gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_5 );

		
	gpio_mode_set(GPIOC, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_4 );   /*设置LED引脚为输出模式*/
	gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, GPIO_PIN_4);   /*设置LED引脚为推挽输出，速度为50M*/
	gpio_bit_reset(GPIOC, GPIO_PIN_4);   /*将STE引脚拉低*/
  
    rcu_periph_clock_enable(RCU_SPI0);  //开启SPI0时钟
	/* SPI0 parameter config */
    spi_init_struct.trans_mode           = SPI_TRANSMODE_FULLDUPLEX;  //配置SPI为全双工模式
    spi_init_struct.device_mode          = SPI_MASTER;  // 配置SPI为主机
    spi_init_struct.frame_size           = SPI_FRAMESIZE_16BIT;  // 配置SPI一次传输16bit数据
    spi_init_struct.clock_polarity_phase = SPI_CK_PL_LOW_PH_1EDGE;  //配置SPI时钟极性为高，在第二时钟读取数据
    spi_init_struct.nss                  = SPI_NSS_SOFT;  //配置SPI采用软件控制
    spi_init_struct.prescale             = SPI_PSC_64;   //配置SPI32分频
    spi_init_struct.endian               = SPI_ENDIAN_MSB;   // 配置SPI先发高位
    spi_init(SPI0, &spi_init_struct);  //初始化配置SPI0配置
	  spi_enable(SPI0);//使能SPI0


//  rcu_periph_clock_enable(RCU_GPIOA);
//  rcu_periph_clock_enable(RCU_GPIOC);
//  
//	
//	gpio_mode_set(GPIOA, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_5 );   
//	gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, GPIO_PIN_5);  
//	gpio_bit_reset(GPIOA, GPIO_PIN_5);   

//  rcu_periph_clock_enable(RCU_GPIOA);
// 	gpio_mode_set(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO_PIN_6 );   
//	gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, GPIO_PIN_6);   /*设置LED引脚为推挽输出，速度为50M*/
////	gpio_bit_reset(GPIOA, GPIO_PIN_6);   /*将STE引脚拉低*/
//	gpio_input_bit_get(GPIOA, GPIO_PIN_6);
//	gpio_mode_set(GPIOC, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_4 );   /*设置LED引脚为输出模式*/
//	gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, GPIO_PIN_4);   /*设置LED引脚为推挽输出，速度为50M*/
//	gpio_bit_reset(GPIOC, GPIO_PIN_4);   /*将STE引脚拉低*/


}


uint16_t r=0;
uint8_t SPI2_ReadData(uint8_t data)
{
   uint8_t i;
   uint8_t rxdata=0;
	
   for(i=0;i<4;i++)
	 {
/********************产生时钟信号***********************/	
		 
	  gpio_bit_reset(GPIOA, GPIO_PIN_5); 
    delay_spi(5);
	
		gpio_bit_set(GPIOA, GPIO_PIN_5); 
		delay_spi(5);
   // delay_ns(5);
	/********************读取数据***********************/		

		// rxdata<<=1;  
	  if(1==gpio_input_bit_get(GPIOA, GPIO_PIN_6))
		{
			r++;
		rxdata|=0x01;		
    }
		rxdata<<=1;   
	  }
   return rxdata;
		
}
	 




#if ENABLE_AD4020
/*******************************************************************************
 *@ ????: GetEddyData --- AD4020
 *@ ????: ???????
 *@ ????: ?
 *@ ????: EddyData:???????
 *@ ????: ??X??Y??????,?????(????)???
*******************************************************************************/

Struct2Uint16 GetEddyData(void)
{
	    int32_t eddy_data;
	    uint16_t i=0;
      uint16_t eddy_buf[2]={0};   
      Struct2Uint16 EddyData;		
      gpio_bit_set(GPIOC, GPIO_PIN_4);   /*将STE引脚拉高*/
      delay_ns(30);
	    while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_TBE)){};
      spi_i2s_data_transmit(SPI0, 0x0000);
	
			while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE))
      {
				i++;
			if(i>200)
			{
			 break;
			}
			}
			i=0;
			eddy_buf[0]=spi_i2s_data_receive(SPI0);
			while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_TBE)){};	
	    spi_i2s_data_transmit(SPI0, 0x0000);
		
		  while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE))
			{
				i++;
			if(i>200)
			{
			 break;
			}
			}
      i=0;			
			eddy_buf[1]=spi_i2s_data_receive(SPI0);
			eddy_data=((long)eddy_buf[0]<<4) + ((long)eddy_buf[1]>>12);
			
      eddy_data = eddy_data < 0x00080000?((eddy_data + 0x00080000)&0x000FFFFF) : ((eddy_data - 0x00080000)&0x000FFFFF);
			EddyData.x=(uint16_t)(eddy_data>>4);	
				
			gpio_bit_reset(GPIOC, GPIO_PIN_4);   /*将STE引脚拉低*/
	   
	 
			
	 
//   gpio_bit_set(GPIOC, GPIO_PIN_4);   /*将STE引脚拉低*/
//	// delay_ns(60);
//	 delay_spi(60);
//	 eddy_buf[0]=SPI2_ReadData(0xff);
//	 eddy_buf[1]=SPI2_ReadData(0xff);
//	 eddy_buf[2]=SPI2_ReadData(0xff);
//	 eddy_buf[3]=SPI2_ReadData(0xff);
//	 eddy_buf[4]=SPI2_ReadData(0xff);
////	 
//   delay++;
//	 delay++;
//	 delay++;
//	 delay++;
//	 delay_ns(5);
//	 gpio_bit_reset(GPIOC, GPIO_PIN_4);   /*将STE引脚拉低*/
//   delay_spi(60);

			return EddyData;
    
}


#endif


/*******************************************************************************
 *@ ????: UpdateSample
 *@ ????: ?????
 *@ ????: ?
 *@ ????: angleAD --- ????? ????
 *@ ????: ??????????,???????????
*******************************************************************************/
uint16_t limit_up = 62000;
uint16_t limit_down = 3000;
float ZeroX=0;
extern float AD[61];
extern float An[61];
Struct2Float CalcAngle(Struct2Float adXY)
{
    // TODO: ???????
	  //float k_cal_x,k_cal_z;
    Struct2Float angelXY = { 0.0f, 0.0f }; // ???????
    Struct2Float  ad = adXY;
    int iii;
  
    if(ad.x>=limit_up)
        {
            ad.x=limit_up;
        }
        if(ad.x<=limit_down)
        {
          ad.x=limit_down;
        }
       iii=(int)(ad.x-3000)*0.001;
       if(iii>=60)
       {
           iii=60;
       }
       //k_cal_x=ad.x-(float)(AD[iii]);
       //k_cal_z=An[iii+1]-An[iii];
     
       //angelXY.x=(float)(-(k_cal_x*0.001*k_cal_z+An[iii]+ZeroX));
         
    return angelXY;
}

/*******************************************************************************
 *@ ????: UpdateSample
 *@ ????: ?????
 *@ ????: ?
 *@ ????: angleAD --- ????? ????
 *@ ????: ??????????,???????????
*******************************************************************************/
Struct4Float UpdateSample(void)
{
   
    Struct4Float  angleAD  = { 0.0, 0.0, 0.0, 0.0 }; // ???
    Struct2Float  gEddy_XY = { 0.0, 0.0 };           // ????
    Struct2Float  angle    = { 0.0, 0.0 };           // ????
    Struct2Uint16 eddy;    // ??AD?

    //电涡流传感器值 --- 16位AD
    eddy = GetEddyData(); // ??????
    gEddy_XY.x = eddy.x; // ??????
    gEddy_XY.y = eddy.y; // ??????

    // 计算转换角度 --- 
    angle = CalcAngle(gEddy_XY); // ?????
    angleAD.A = gEddy_XY.x;
    angleAD.B = gEddy_XY.y;
    angleAD.C = angle.x;
    angleAD.D = angle.y;

    return angleAD;
}


















