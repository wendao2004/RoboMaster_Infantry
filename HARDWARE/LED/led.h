#ifndef __LED_H
#define __LED_H	 
#include "sys.h" 

//LED端口定义
#define LED_R PHout(12)	
#define LED_G PHout(11)		 
#define LED_B PHout(10)	

#define LED_ON 		1
#define LED_OFF 	0

#define	LED_SLOWFLASH			1
#define	LED_SHORTFLASH		2
#define	LED_FASTFLASH			3

void LED_Init(void);//初始化		
void LED_Control(void);
void Led_Flash1(void); //LED 2次快闪
void Led_Flash2(void); //LED 慢闪
void Led_Flash3(void); //LED 频闪

#endif

















