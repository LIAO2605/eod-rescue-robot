#include "system_init.h"

int8_t angle;

int main(void)
{		
	system_Init();
	contral_motor_Init();
	claw_Init();
	MOTOR5_Init();  // 载物台的旋转  定时器4
	Arm_Rotate7();
	//UART2_SendString((u8 *)"G0000#005P1660T1000!#003P1540T1000!#004P2060T1000!#002P1860T1000!#001P1700T1000!#000P1540T1000!");
	delay_ms(10);
	gyro_update();
	delay_ms(10);
	gyro_update();
	delay_ms(10);	
	//UART2_SendString((u8 *)"#000P0500T1000!");
		//Arm_Rotate6();
	//delay_ms(1000);
  
//	Arm_Rotate2();
//	delay_ms(1000);
//	Arm_Rotate4();
//	
	//delay_ms(1000);
	//Arm_Rotate2();
//	delay_ms(1000);
//	delay_ms(1000);
	//delay_ms(1000);
//	Arm_Rotate3();
//	delay_ms(1000);
//	delay_ms(1000);
//	delay_ms(1000);
//	Arm_Rotate2();
//	delay_ms(1000);
//	delay_ms(1000);
//	delay_ms(1000);
//	Arm_Rotate4();
	  //delay_ms(1000);
		
  	//Arm_Rotate11();
  while(1)              //主代码
	{
		if(Serial1_GetRxFlag() == 1)
		{
			uart_handle();
			UART_SendPacket2UP(0x01);
		}
		else if (clickKEY1() == 1)
		{
			UART_SendPacket2UP(0x02);
			delay_ms(20);
		}
	}
	
} 

void test(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOG,ENABLE);	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC,ENABLE);	
	
	// dir
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOG,&GPIO_InitStructure);
	// stp
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOC,&GPIO_InitStructure);	
	// enm
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_5;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOC,&GPIO_InitStructure);		
	
	GPIO_ResetBits(GPIOG,GPIO_Pin_7);
	GPIO_ResetBits(GPIOC,GPIO_Pin_6);	
	GPIO_ResetBits(GPIOC,GPIO_Pin_5);	
	
	while(1)
	{
		MOTOR_STEP3=1;
		delay_us(400);
		MOTOR_STEP3=0;
		delay_us(400);
	}
}
