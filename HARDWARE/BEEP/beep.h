

#ifndef __BEEP_H
#define __BEEP_H	 
#include "sys.h"

#define BEEP_ON 	TIM4->CCER|=1<<8
#define BEEP_OFF 	TIM4->CCER&=~(1<<8)

#define	BEEP_NOP						0
#define	BEEP_SLOW1FLASH			1
#define	BEEP_SHORT2FLASH		2
#define	BEEP_FAST1FLASH			3
#define	BEEP_FASTFLASH			4
#define	BEEP_SHORT1FLASH		5

	   

extern unsigned char BEEP_state;//¶¨Òåled×´Ì¬
extern unsigned short int BEEP_timetick;

void BEEP_Init(void);	//³õÊ¼»¯		

void BEEP_Control(void);

void BEEP_ShortRing(void);

void BEEP_Flash1(void); //LED 1´ÎÂýÉÁ
void BEEP_Flash2(void); //LED 2´Î¿ìÉÁ
void BEEP_Flash3(void); //LED ÆµÉÁ
void BEEP_Flash4(void); //LED ÆµÉÁ
void BEEP_Flash5(void); //·äÃùÆ÷¶ÌÏìÒ»Éù

#endif


/*************************************END************************************/

