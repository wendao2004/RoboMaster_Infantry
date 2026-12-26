
#include "sys.h"
#include "delay.h"   
#include "key.h"
#include "timer.h"
#include "PWM_Motor.h"




void PWM1_Motor_Init(void)
{	u16 arr;
	u16 psc;
//TIM14 PWM部分初始化 
//PWM输出初始化
//arr：自动重装值
//psc：时钟预分频数	 					 
	//此部分需手动修改IO口设置
	RCC->APB2ENR|=1<<1; 	//TIM8时钟使能    
	RCC->AHB1ENR|=1<<2;   //使能PORTC时钟
	RCC->AHB1ENR|=1<<8;   //使能PORTI时钟
	GPIO_Set(GPIOC,PIN6,GPIO_MODE_AF,GPIO_OTYPE_PP,GPIO_SPEED_25M,GPIO_PUPD_PU);//复用功能,上拉输出
	GPIO_Set(GPIOI,PIN6|PIN7,GPIO_MODE_AF,GPIO_OTYPE_PP,GPIO_SPEED_25M,GPIO_PUPD_PU);//复用功能,上拉输出
	GPIO_AF_Set(GPIOC,6,3);	//PC6,AF3 
	GPIO_AF_Set(GPIOI,6,3);	//PI6,AF3
	GPIO_AF_Set(GPIOI,7,3);	//PI7,AF3
	
//	Fpwm=168M/psc/arr=328.125Khz.
	arr=19999;psc=167;
	TIM8->ARR=arr;			//设定计数器自动重装值 
	TIM8->PSC=psc;			//预分频器不分频 
	
	TIM8->CCMR1|=6<<4;  	//CH1 PWM1模式		 
	TIM8->CCMR1|=1<<3; 	//CH1 预装载使能	   
	TIM8->CCER|=1<<0;   	//OC1 输出使能	
	TIM8->CCER|=0<<1;   	//OC1 高电平有效	  
	TIM8->CCR1=1650;	
/////////////////////////////////////////////////											  
	TIM8->CCMR1|=6<<12;  	//CH2 PWM1模式		 
	TIM8->CCMR1|=1<<11; 	//CH2 预装载使能	
	TIM8->CCER|=1<<4;   	//OC2 输出使能	  
	TIM8->CCER|=0<<5;   	//OC2 高电平有效	 
	TIM8->CCR2=1000;
////////////////////////////////////////////////////
	TIM8->CCMR2|=6<<4;  	//CH3 PWM1模式		 
	TIM8->CCMR2|=1<<3; 		//CH3 预装载使能	 
	TIM8->CCER|=1<<8;   	//OC3 输出使能	 
	TIM8->CCER|=0<<9;   	//OC3 高电平有效	 
	TIM8->CCR3=1000;
////////////////////////////////////////////////
//	TIM8->CCMR2|=6<<12;  	//CH4 PWM1模式		 
//	TIM8->CCMR2|=1<<11; 		//CH4 预装载使能	 
//	TIM8->CCER|=1<<12;   	//OC4 输出使能	 
//	TIM8->CCER|=1<<13;   	//OC4 低电平有效	
	
	
	TIM8->BDTR|=1<<15;		//开启OC和OCN输出
	TIM8->EGR|=1<<0;  		//初始化所有的寄存器
	TIM8->CR1|=1<<7;   		//ARPE使能 
	TIM8->CR1|=1<<0;    	//使能定时器4 
	
}

void PWM2_Motor_Init(void)
{	u16 arr;
	u16 psc;
//TIM14 PWM部分初始化 
//PWM输出初始化
//arr：自动重装值
//psc：时钟预分频数	 					 
	//此部分需手动修改IO口设置
	RCC->APB2ENR|=1<<0; 	//TIM1时钟使能    
	RCC->AHB1ENR|=1<<4;   //使能PORTE时钟
	GPIO_Set(GPIOE,PIN9|PIN11|PIN13|PIN14,GPIO_MODE_AF,GPIO_OTYPE_PP,GPIO_SPEED_25M,GPIO_PUPD_PU);//复用功能,上拉输出
	GPIO_AF_Set(GPIOE,9,1);		//PE9 ,AF3 
	GPIO_AF_Set(GPIOE,11,1);	//PE11,AF3
	GPIO_AF_Set(GPIOE,13,1);	//PE13,AF3
	GPIO_AF_Set(GPIOE,14,1);	//PE14,AF3
//	Fpwm=168M/psc/arr=328.125Khz.
	arr=19999;psc=167;
	TIM1->ARR=arr;			//设定计数器自动重装值 
	TIM1->PSC=psc;			//预分频器不分频 
	
	TIM1->CCMR1|=6<<4;  	//CH1 PWM1模式		 
	TIM1->CCMR1|=1<<3; 	//CH1 预装载使能	   
	TIM1->CCER|=1<<0;   	//OC1 输出使能	
	TIM1->CCER|=0<<1;   	//OC1 高电平有效	  
	TIM1->CCR1=1500;	
/////////////////////////////////////////////////											  
	TIM1->CCMR1|=6<<12;  	//CH2 PWM1模式		 
	TIM1->CCMR1|=1<<11; 	//CH2 预装载使能	
	TIM1->CCER|=1<<4;   	//OC2 输出使能	  
	TIM1->CCER|=0<<5;   	//OC2 高电平有效	 
	TIM1->CCR2=2000;
////////////////////////////////////////////////////
	TIM1->CCMR2|=6<<4;  	//CH3 PWM1模式		 
	TIM1->CCMR2|=1<<3; 		//CH3 预装载使能	 
	TIM1->CCER|=1<<8;   	//OC3 输出使能	 
	TIM1->CCER|=0<<9;   	//OC3 高电平有效	 
	TIM1->CCR3=1000;
////////////////////////////////////////////////
	TIM1->CCMR2|=6<<12;  	//CH4 PWM1模式		 
	TIM1->CCMR2|=1<<11; 	//CH4 预装载使能	 
	TIM1->CCER|=1<<12;   	//OC4 输出使能	 
	TIM1->CCER|=0<<13;   	//OC4 低电平有效	
	TIM1->CCR4=1000;
	
	TIM1->BDTR|=1<<15;		//开启OC和OCN输出
	TIM1->EGR|=1<<0;  		//初始化所有的寄存器
	
	TIM1->CR1|=1<<7;   		//ARPE使能 
	TIM1->CR1|=1<<0;    	//使能定时器4 
}

























