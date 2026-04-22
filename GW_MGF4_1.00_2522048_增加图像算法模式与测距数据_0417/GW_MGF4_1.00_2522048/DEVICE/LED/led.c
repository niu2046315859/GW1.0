
#include "led.h"
#include "gd32f4xx.h"


/*
 *@ 函数名称: Led_Init()
 *@ 功能描述: 初始化LED端口配置
 *@ 参数说明: 无
 *@ 返回数据: 无
*/

void Led_Init(void)
{
	rcu_periph_clock_enable(RCU_GPIOC); 	/*使能GPIO时钟 */
	gpio_mode_set(GPIOC, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_8 );   /*设置LED灯使能引脚为输出模式*/
	gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_8);   /*设置LED引脚为推挽输出，速度为50M*/
	gpio_bit_set(GPIOC, GPIO_PIN_8);   /*将LED使能引脚拉高?*/

	rcu_periph_clock_enable(RCU_GPIOB); 	/*使能GPIO时钟 */
	gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_5);   /*设置485使能引脚为输出模式*/
	gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_5);   /*设置485使能引脚为推挽输出，速度为50M*/
	gpio_bit_set(GPIOB, GPIO_PIN_5);   /*将485使能引脚拉高?*/	
}



















