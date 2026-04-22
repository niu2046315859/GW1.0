#ifndef MOTOR_H
#define MOTOR_H
#include "gd32f4xx.h"




#define RCU_MOTOR      RCU_GPIOB
#define GPIO_MOTOR      GPIOB
#define PIN_MOTOR        GPIO_PIN_11


#define DA_SYNC_H        GPIO_BOP(GPIOB) = GPIO_PIN_12; 
#define DA_SYNC_L        GPIO_BC(GPIOB) = GPIO_PIN_12;

#define SIMULA_SPI  1 
 

void Motor_Init(void);
void Motor_Control(uint8_t state);
void Tpc116s_Init(void);
void TPC116S_WriteData(uint16_t data);
void DAC_OutPut(uint16_t nChannel, int16_t nData);






#endif 





