#include "key.h"
#include "delay.h" 

#define KEY_CK_TIMES	10   //检测10次，共50ms，连续，防抖。
#define KEY_OUT_TIMES	400

u16 KEY_Times=0; 
u16 KEY_Flag=2; 

//按键初始化函数
void KEY_Init(void)
{
	RCC->AHB1ENR|=1<<0;     //使能PORTA时钟 
	GPIO_Set(GPIOA,PIN0,GPIO_MODE_IN,0,0,GPIO_PUPD_PU);	//PA0设置上拉输入
} 

void KEY_Scan(void)
{
	if(KEY==0) 
	{	
		if(KEY_Times<KEY_OUT_TIMES && KEY_Flag==2) 	KEY_Times++;
		if(KEY_Times>KEY_CK_TIMES) 								{ KEY_Flag=1; KEY_Times=0;}
	}
	else {KEY_Times=0;if(KEY_Flag==0)KEY_Flag=2;}
}











