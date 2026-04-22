/*!
    \file    led.h
    \brief   library optional for gd32f4xx

    \version 2016-08-15, V1.0.0, firmware for GD32F4xx
    \version 2018-12-12, V2.0.0, firmware for GD32F4xx
    \version 2020-09-30, V2.1.0, firmware for GD32F4xx
    \version 2022-03-09, V3.0.0, firmware for GD32F4xx
*/



#ifndef LED_H
#define LED_H

#define RCU_LED       RCU_GPIOE
#define GPIO_LED      GPIOE
#define PIN_LED       GPIO_PIN_4
#define LED_ON        GPIO_BC(GPIOC) = GPIO_PIN_0 
#define LED_OFF       GPIO_BOP(GPIOC) = GPIO_PIN_0   


void Led_Init(void);






#endif /* GD32F4XX_LIBOPT_H */





