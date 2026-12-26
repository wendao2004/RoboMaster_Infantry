#include "led.h" 
unsigned char LED_state=1;//定义led状态
unsigned short int LED_timetick;

//初始化PF9和PF10为输出口.并使能这两个口的时钟		    
//LED IO初始化
void LED_Init(void)
{    	 

	RCC->AHB1ENR|=1<<7;//使能PORTH时钟 
	GPIO_Set(GPIOH,PIN10|PIN11|PIN12,GPIO_MODE_OUT,GPIO_OTYPE_PP,GPIO_SPEED_100M,GPIO_PUPD_PU); //PA8设置
	LED_R=LED_OFF;//LED0关闭
	LED_G=LED_OFF;//LED1关闭
	LED_B=LED_OFF;//LED2关闭
}


void LED_Control(void)
{
	switch(LED_state)
	{
		case LED_SLOWFLASH:		Led_Flash1();break;
		case LED_SHORTFLASH:	Led_Flash2();break;
		case LED_FASTFLASH:		Led_Flash3();break;
		default:break;
	}
	LED_timetick++;
	if(LED_timetick>=200)
	{
		LED_timetick = 0;//1s一个周期 	
	}	
}

void Led_Flash1(void) //LED 1次慢闪
{
	if(LED_timetick == 0)
	{
		LED_G=LED_ON;
	}
	else if(LED_timetick == 100)
	{
		LED_G=LED_OFF;
	}
}

void Led_Flash2(void) //LED 2次快闪
{
	if(LED_timetick == 40)
	{
		LED_G=LED_ON;
	}
	else if(LED_timetick == 50)
	{
		LED_G=LED_OFF;
	}
	else if(LED_timetick == 60)
	{
		LED_G=LED_ON;
	}
	else if(LED_timetick == 70)
	{
		LED_G=LED_OFF;
	}
}

void Led_Flash3(void) //LED 频闪
{
	if(LED_timetick%10 == 0 )
	{
		LED_G=!LED_G;
	}
}




