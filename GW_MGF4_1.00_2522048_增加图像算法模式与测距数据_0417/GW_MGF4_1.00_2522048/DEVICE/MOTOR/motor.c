
/***************************************************

 * @brief £ºµç»úÊ¹ÄÜÒı½Å³õÊ¼»¯¼°DAĞ¾Æ¬³õÊ¼»¯
 
 * @date  £º 2022/10/31

 * @author£º CHENJIA
****************************************************/


#include "motor.h"
#include "gd32f4xx.h"




void Motor_Init(void)
{
  rcu_periph_clock_enable(RCU_MOTOR); 	/*Ê¹ÄÜGPIOÊ±ÖÓ */
	gpio_mode_set(GPIO_MOTOR, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, PIN_MOTOR );   /*ÉèÖÃLEDÒı½ÅÎªÊä³öÄ£Ê½*/
	gpio_output_options_set(GPIO_MOTOR, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, PIN_MOTOR);   /*ÉèÖÃLEDÒı½ÅÎªÍÆÍìÊä³ö£¬ËÙ¶ÈÎª50M*/
	gpio_bit_reset(GPIO_MOTOR, PIN_MOTOR);   /*½«MOTORÒı½ÅÀ­µÍ*/
}


void Motor_Control(uint8_t state)
{ 
 if(state==1)
 {
   gpio_bit_set(GPIO_MOTOR, PIN_MOTOR);   /**/
 }
 else
 {
  gpio_bit_reset(GPIO_MOTOR, PIN_MOTOR);   /*Í*/
 }

}

void Tpc116s_Init(void)
{
	
	rcu_periph_clock_enable(RCU_GPIOB);
#if SIMULA_SPI	  //IO¿ÚÄ£ÄâSPI
	

    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_15 );   /*ÉèÖÃDAÒı½ÅÎªÊä³öÄ£Ê½*/
  	gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_15);   /*ÉèÖÃLEDÒı½ÅÎªÍÆÍìÊä³ö£¬ËÙ¶ÈÎª50M*/
  	gpio_bit_reset(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_15);   /**/
	
		
#else
   gpio_af_set(GPIOB, GPIO_AF_5, GPIO_PIN_13 | GPIO_PIN_15 );
   gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_13 | GPIO_PIN_15 );
   gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_13 | GPIO_PIN_15);
	

	 gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_12 );   /*ÉèÖÃDAÒı½ÅÎªÊä³öÄ£Ê½*/
	 gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_25MHZ, GPIO_PIN_12);   /*ÉèÖÃLEDÒı½ÅÎªÍÆÍìÊä³ö£¬ËÙ¶ÈÎª50M*/
 	 gpio_bit_reset(GPIOB, GPIO_PIN_12);   /**/
  
	
	  rcu_periph_clock_enable(RCU_SPI1);  //¿ªÆôSPI1Ê±ÖÓ
	  spi_i2s_deinit(SPI1);
  	spi_struct_para_init(&spi_init_struct);
	/* SPI1 parameter config */
    spi_init_struct.trans_mode           = SPI_TRANSMODE_FULLDUPLEX;  //ÅäÖÃSPIÎªÈ«Ë«¹¤Ä£Ê½
    spi_init_struct.device_mode          = SPI_MASTER;  // ÅäÖÃSPIÎªÖ÷»ú
    spi_init_struct.frame_size           = SPI_FRAMESIZE_8BIT;  // ÅäÖÃSPIÒ»´Î´«Êä8bitÊı¾İ
    spi_init_struct.clock_polarity_phase = SPI_CK_PL_LOW_PH_1EDGE;  //ÅäÖÃSPIÊ±ÖÓ¼«ĞÔÎª¸ß£¬ÔÚµÚ¶şÊ±ÖÓ¶ÁÈ¡Êı¾İ
    spi_init_struct.nss                  = SPI_NSS_SOFT;  //ÅäÖÃSPI²ÉÓÃÈí¼ş¿ØÖÆ
    spi_init_struct.prescale             = SPI_PSC_64;   //ÅäÖÃSPI32·ÖÆµ
    spi_init_struct.endian               = SPI_ENDIAN_MSB;   // ÅäÖÃSPIÏÈ·¢¸ßÎ»
    spi_init(SPI1, &spi_init_struct);  //³õÊ¼»¯ÅäÖÃSPI1ÅäÖÃ
	  spi_enable(SPI1);//Ê¹ÄÜSPI1 
		
		
#endif		
	
	
}

void SPI_WriteData(uint16_t data)
{

     uint16_t i;
     uint16_t  delay=0;
/******************????***********************/

  for(i=0;i<8;i++)
     {
  
   gpio_bit_set(GPIOB, GPIO_PIN_13);  
			 delay++;
			 delay++;
   if(data&0x80)
         {
        //  SPI_DIN_1;
	 gpio_bit_set(GPIOB, GPIO_PIN_15);   /*½«LEDÒı½ÅÀ­µÍ*/				 
         }
    else
          {
       // SPI_DIN_0;
	 gpio_bit_reset(GPIOB, GPIO_PIN_15);   /*½«LEDÒı½ÅÀ­µÍ*/				
          }

    data<<=1;
   gpio_bit_reset(GPIOB, GPIO_PIN_13);   /*½«LEDÒı½ÅÀ­µÍ*/
   
       delay++;
       delay++;
      
      

     }

}



void TPC116S_WriteData(uint16_t data)
{
	
   uint16_t  delay=0;
	 gpio_bit_reset(GPIOB, GPIO_PIN_12);   /*½«LEDÒı½ÅÀ­µÍ*/
#if SIMULA_SPI	  //IO¿ÚÄ£ÄâSPI
    delay++;
    delay++;
	  delay++;
    delay++;
	  SPI_WriteData(0x00);
  	SPI_WriteData(data>>8);
	  SPI_WriteData(data&0xff);  	
#else 
  	while(RESET == spi_i2s_flag_get(SPI1, SPI_FLAG_TBE)){};
	  spi_i2s_data_transmit(SPI1, 0x00);
	  while(RESET == spi_i2s_flag_get(SPI1, SPI_FLAG_TBE)){};	
	  spi_i2s_data_transmit(SPI1, data>>8);	
 	  while(RESET == spi_i2s_flag_get(SPI1, SPI_FLAG_TBE)){};	
    spi_i2s_data_transmit(SPI1, data&0xff);
#endif		
		 delay++;
     delay++;	
	   delay++;
     
	  gpio_bit_set(GPIOB, GPIO_PIN_12);   /**/
 
}



int  bc=0; 
//extern int  MOT_DIR;
//extern int protect_flag;
int protect_cnt_x = 0;
void DAC_OutPut(uint16_t nChannel, int16_t nData)
{

    switch(nChannel)
    {
        case 1:
        {
           
                TPC116S_WriteData(27500+bc+nData);          
          
        }
        case 2:
        {
           // TPC116S_WriteData(Uint16 data);
            break;
        }
    }

  
}



