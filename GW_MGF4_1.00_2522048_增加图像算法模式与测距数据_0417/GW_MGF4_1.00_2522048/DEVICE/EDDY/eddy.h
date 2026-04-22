
#ifndef EDDY_H
#define EDDY_H

#include "rkx_gd32f470vx.h"
//#include "datastore.h"



#define   ENABLE_AD4020 1
#define   SPI_STE_H  GPIO_BOP(GPIOA) = GPIO_PIN_7; 
#define   SPI_STE_L  GPIO_BC(GPIOA) = GPIO_PIN_7;   






void Eddy_Init(void);

//Struct2Uint16 GetEddyData(void);
// Struct4Float UpdateSample(void);










#endif 




