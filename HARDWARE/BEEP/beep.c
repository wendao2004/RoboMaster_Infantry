
#include "beep.h"

unsigned char BEEP_state;//定义led状态
unsigned short int BEEP_timetick;

//初始化PB8为输出口.并使能这个口的时钟		    
//蜂鸣器初始化
void BEEP_Init(void)
{
	u16 arr;
	u16 psc;
//TIM14 PWM部分初始化 
//PWM输出初始化
//arr：自动重装值
//psc：时钟预分频数	 					 
	//此部分需手动修改IO口设置
	RCC->APB1ENR|=1<<2; 	//TIM4时钟使能    
	RCC->AHB1ENR|=1<<3;   //使能PORTD时钟	
	GPIO_Set(GPIOD,PIN14,GPIO_MODE_AF,GPIO_OTYPE_PP,GPIO_SPEED_100M,GPIO_PUPD_PU);//复用功能,上拉输出
	GPIO_AF_Set(GPIOD,14,2);	//PD14,AF2 
	
//	Fpwm=84M/psc/arr=328.125Khz.
	arr=999;psc=83;
	TIM4->ARR=arr;			//设定计数器自动重装值 
	TIM4->PSC=psc;			//预分频器不分频 
	
//	TIM4->CCMR1|=6<<4;  	//CH1 PWM1模式		 
//	TIM4->CCMR1|=1<<3; 	//CH1 预装载使能	   
//	TIM4->CCER|=1<<0;   	//OC1 输出使能	
//	TIM4->CCER|=1<<1;   	//OC1 低电平有效	   
/////////////////////////////////////////////////											  
//	TIM4->CCMR1|=6<<12;  	//CH2 PWM1模式		 
//	TIM4->CCMR1|=1<<11; 	//CH2 预装载使能	
//	TIM4->CCER|=1<<4;   	//OC2 输出使能	  
//	TIM4->CCER|=1<<5;   	//OC2 低电平有效	 
////////////////////////////////////////////////////
	TIM4->CCMR2|=6<<4;  	//CH3 PWM1模式		 
	TIM4->CCMR2|=1<<3; 		//CH3 预装载使能	 
	TIM4->CCER|=0<<8;   	//OC3 输出不使能	 
	TIM4->CCER|=0<<9;   	//OC3 高电平有效	 
	TIM4->CCR3=arr/2;
	
////////////////////////////////////////////////
//	TIM4->CCMR2|=6<<12;  	//CH4 PWM1模式		 
//	TIM4->CCMR2|=1<<11; 		//CH4 预装载使能	 
//	TIM4->CCER|=1<<12;   	//OC4 输出使能	 
//	TIM4->CCER|=1<<13;   	//OC4 低电平有效	
	
	TIM4->CR1|=1<<7;   		//ARPE使能 
	TIM4->CR1|=1<<0;    	//使能定时器4 

}

void BEEP_ShortRing(void)
{
	BEEP_timetick=0;BEEP_state=BEEP_SHORT1FLASH;
}

void BEEP_Control(void)
{
	switch(BEEP_state)
	{
		case BEEP_SLOW1FLASH:		BEEP_Flash1();break;
		case BEEP_SHORT2FLASH:	BEEP_Flash2();break;
		case BEEP_FAST1FLASH:		BEEP_Flash3();break;
		default:break;
	}
	if(BEEP_timetick>0) BEEP_timetick++;
	if(BEEP_timetick>=100)
	{
		BEEP_timetick = 0;//2s一个周期 	
	}	
	
}

void BEEP_Flash1(void) //LED 1次慢闪
{
	if(BEEP_timetick == 1)
	{
		BEEP_ON;
	}
	else if(BEEP_timetick == 25)
	{
		BEEP_OFF;BEEP_timetick=0;BEEP_state=BEEP_NOP;
	}
}

void BEEP_Flash2(void) //LED 2次快闪
{
	if(BEEP_timetick == 40)
	{
		BEEP_ON;
	}
	else if(BEEP_timetick == 50)
	{
		BEEP_OFF;
	}
	else if(BEEP_timetick == 60)
	{
		BEEP_ON;
	}
	else if(BEEP_timetick == 70)
	{
		BEEP_OFF;BEEP_timetick=0;BEEP_state=BEEP_NOP;
	}
}

void BEEP_Flash3(void) //LED 1次慢闪
{
	if(BEEP_timetick == 1)
	{
		BEEP_ON;
	}
	else if(BEEP_timetick == 5)
	{
		BEEP_OFF;BEEP_timetick=0;BEEP_state=BEEP_NOP;
	}
}



/*************************************END************************************/

