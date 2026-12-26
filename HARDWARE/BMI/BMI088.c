#include "sys.h"
#include "delay.h"
#include "spi.h"
#include "MahonyAHRS.h"
#include "BMI088.h"


float BMI088_ACCEL_SEN = BMI088_ACCEL_3G_SEN;
float BMI088_GYRO_SEN = BMI088_GYRO_2000_SEN;
float BMI088_accelerometer[3];
float BMI088_gyro[3];
float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float Pitch=0.0f;
float Roll=0.0f;
float Yaw=0.0f;




void BMI088_initial(void)
{
	RCC->AHB1ENR|=1<<0;//使能PORTA时钟 
	RCC->AHB1ENR|=1<<1;//使能PORTB时钟 
	GPIO_Set(GPIOA,PIN4,GPIO_MODE_OUT,GPIO_OTYPE_PP,GPIO_SPEED_100M,GPIO_PUPD_PU); //PA4设置
	GPIO_Set(GPIOB,PIN0,GPIO_MODE_OUT,GPIO_OTYPE_PP,GPIO_SPEED_100M,GPIO_PUPD_PU); //PB0设置
	BMI_ACC_CS=1;
	BMI_GYR_CS=1;
	
	SPI1_Init();
	BMI_ACC_CS=0;   //PA4置0，片选加速度计
	SPI1_ReadWriteByte(0x7E & 0x7F);//Bit #0和Bit #1-7，Bit #0是0，表示写 
	SPI1_ReadWriteByte(0xB6);//Bit #8-15
	delay_ms(1);    //延时1ms
	BMI_ACC_CS=1;    //PA4置1，取消片选加速度计

	//加速度计复位后默认是暂停模式，这9行代码，向地址0x7D处写入0x04值，使加速度计进入正常模式
	BMI_ACC_CS=0;    //PA4置0，片选加速度计  
	SPI1_ReadWriteByte(0x7D & 0x7F); //Bit #0和Bit #1-7，Bit #0是0，表示写  
	SPI1_ReadWriteByte(0x04);//Bit #8-15
	delay_ms(1);    //延时1ms
	BMI_ACC_CS=1;    //PA4置1，取消片选加速度计

	//这9行代码，向地址0x14处写入0xB6值，陀螺仪软件复位，使陀螺仪各个寄存器恢复为默认值
	BMI_GYR_CS=0;    //PB0置0，片选陀螺仪   
	SPI1_ReadWriteByte(0x14 & 0x7F);//Bit #0和Bit #1-7，Bit #0是0，表示写 
	SPI1_ReadWriteByte(0xB6);//Bit #8-15
	delay_ms(30);    //延时30ms
	BMI_GYR_CS=1;    //PB0置1，取消片选陀螺仪
		
		
   // HAL_TIM_Base_Start_IT(&htim2);    //使TIM1定时器开始工作，并使能其定时中断
}
void BMI088_Callback(void)
{
	uint8_t i = 0;
	uint8_t buf[8]={0,0,0,0,0,0,0,0};
//	uint8_t pTxData;
//	uint8_t pRxData;

	BMI_ACC_CS=0;    //PA4置0，片选加速度计
	SPI1_ReadWriteByte(0x12 | 0x80);    //Bit #0和Bit #1-7，Bit #0是1，表示读
	SPI1_ReadWriteByte(0xFF);//pRxData=SPI1_ReadWriteByte(0xFF);    //Bit #8-15，无效值
	i = 0;
	while (i < 6)
	{
		buf[i] =SPI1_ReadWriteByte(0xFF);//Bit #16-23，寄存器0x12的值，然后是寄存器0x13、0x14、0x15、0x16、0x17的值
		 i++;
	}
	BMI_ACC_CS=1;    //PA4置1，取消片选加速度计
	
	BMI088_accelerometer[0] = ((int16_t)((buf[1]) << 8) | buf[0]) * BMI088_ACCEL_SEN;
	BMI088_accelerometer[1] = ((int16_t)((buf[3]) << 8) | buf[2]) * BMI088_ACCEL_SEN;
	BMI088_accelerometer[2] = ((int16_t)((buf[5]) << 8) | buf[4]) * BMI088_ACCEL_SEN;

	BMI_GYR_CS=0;    //PB0置0，片选陀螺仪
	SPI1_ReadWriteByte(0x00 | 0x80);    //Bit #0和Bit #1-7，Bit #0是1，表示读
	i = 0;
	while (i < 8)
	{
		buf[i] =SPI1_ReadWriteByte(0xFF);//Bit #8-15，寄存器0x00的值，然后是寄存器0x01、0x02、0x03、0x04、0x05、0x06、0x07的值
		i++;
	}
	BMI_GYR_CS=1;    //PB0置1，取消片选陀螺仪
	
	if(buf[0] == 0x0F)	//buf[0]储存GYRO_CHIP_ID，应该为0x0F，判断我们读取到的是不是陀螺仪的值。
	{
		BMI088_gyro[0] = ((int16_t)((buf[3]) << 8) | buf[2]) * BMI088_GYRO_SEN;
		BMI088_gyro[1] = ((int16_t)((buf[5]) << 8) | buf[4]) * BMI088_GYRO_SEN;
		BMI088_gyro[2] = ((int16_t)((buf[7]) << 8) | buf[6]) * BMI088_GYRO_SEN;
	}
 
	MahonyAHRSupdateIMU(quat, BMI088_gyro[0], BMI088_gyro[1], BMI088_gyro[2], BMI088_accelerometer[0], BMI088_accelerometer[1], BMI088_accelerometer[2]);    //对得到的加速度计、陀螺仪数据进行计算得到四元数
	get_angle(quat, &Yaw, &Roll,&Pitch );    //对四元数计算得到欧拉
}





