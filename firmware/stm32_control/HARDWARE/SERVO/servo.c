#include "servo.h"

//TIM5_CH2    PA1    servo1  Y

/********************************
函数功能 : 舵机1的初始化
输入参数 : 无
输出参数 ；无
*********************************/
void Servo1_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5,ENABLE);
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_1;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	// 72 000 000/7200             50             100us        200
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period=200-1;
	TIM_TimeBaseInitStructure.TIM_Prescaler=7200-1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM5,&TIM_TimeBaseInitStructure);
	
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode=TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity=TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState=TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse=0;
	TIM_OC2Init(TIM5,&TIM_OCInitStructure);
	
	TIM_OC2PreloadConfig(TIM5,ENABLE);
	TIM_ARRPreloadConfig(TIM5,ENABLE);
	
	TIM_Cmd(TIM5,ENABLE);
}
//TIM5_CH3    PA2    servo2  Y
/********************************
函数功能 : 舵机2的初始化
输入参数 : 无
输出参数 ；无
*********************************/
void Servo2_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5,ENABLE);
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period=200-1;
	TIM_TimeBaseInitStructure.TIM_Prescaler=7200-1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM5,&TIM_TimeBaseInitStructure);
	
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode=TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity=TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState=TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse=0;
	TIM_OC3Init(TIM5,&TIM_OCInitStructure);
	
	TIM_OC3PreloadConfig(TIM5,ENABLE);
	TIM_ARRPreloadConfig(TIM5,ENABLE);
	
	TIM_Cmd(TIM5,ENABLE);
}
//TIM5_CH4    PA3    servo3  Y
/********************************
函数功能 : 舵机3的初始化
输入参数 : 无
输出参数 ；无
*********************************/
void Servo3_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5,ENABLE);
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period=200-1;
	TIM_TimeBaseInitStructure.TIM_Prescaler=7200-1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter=0;
	TIM_TimeBaseInit(TIM5,&TIM_TimeBaseInitStructure);
	
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode=TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity=TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState=TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse=0;
	TIM_OC4Init(TIM5,&TIM_OCInitStructure);
	
	TIM_OC4PreloadConfig(TIM5,ENABLE);
	TIM_ARRPreloadConfig(TIM5,ENABLE);
	
	TIM_Cmd(TIM5,ENABLE);
}
/*************************
	 x = K*angle + 0.5
	 0---0.5/20           
   1.5/90 = 2.5/180
	 90--1.5/20


100us    10

0.5ms   0
1ms     45

10 = 45* +5

200
*************************/
/********************************
函数功能 : 舵机1的控制函数
输入参数 : 角度
输出参数 ；无
*********************************/
void SERVO1_CONTRAL(uint8_t angle)
{
	float temp ;
	temp = 0.074*angle + 5;
	TIM_SetCompare2(TIM5,(uint16_t)temp);
}
/********************************
函数功能 : 舵机2的控制函数
输入参数 : 角度
输出参数 ；无
*********************************/
void SERVO2_CONTRAL(uint8_t angle)
{
	float temp ;
	temp = 0.074*angle + 5;
	TIM_SetCompare3(TIM5,(uint16_t)temp);
}
/********************************
函数功能 : 舵机3的控制函数
输入参数 : 角度
输出参数 ；无
*********************************/
void SERVO3_CONTRAL(uint8_t angle)
{
	float temp ;
	temp = 0.074*angle + 5;
	TIM_SetCompare4(TIM5,(uint16_t)temp);
}

void Arm_Rotate1()//松开爪子
{
	UART2_SendString((u8 *)"#005P1660T1000!");
}
void Arm_Rotate2()//抓取
{
	UART2_SendString((u8 *)"#005P1660T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#000P2080T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#002P1100T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#003P0945T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#001P0900T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#004P2045T1000!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#005P0880T1000!");

}
void Arm_Rotate3() //识别
{
	UART2_SendString((u8 *)"#002P1620T0800!");
	delay_ms(50);
	UART2_SendString((u8 *)"#001P1580T0800!");
	delay_ms(50);
	UART2_SendString((u8 *)"#003P1300T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#000P2020T1000!");
	delay_ms(500);
	UART2_SendString((u8 *)"#001P1140T1000!");
	delay_ms(100);
	UART2_SendString((u8 *)"#002P1320T1210!");
	delay_ms(50);
	UART2_SendString((u8 *)"#003P0850T1000!");
	delay_ms(100);
	UART2_SendString((u8 *)"#004P1860T1000!");
	UART2_SendString((u8 *)"#004P1860T1000!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#005P1690T1000!");
	
	

}
void Arm_Rotate4()//放下
{
	delay_ms(1000);
	delay_ms(1000);
	UART2_SendString((u8 *)"#001P1280T0500!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#000P1035T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#001P1260T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#002P1380T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#003P1045T1210!");
	//delay_ms(1000);

//	delay_ms(1000);
//	UART2_SendString((u8 *)"#001P1220T1000!");
//	delay_ms(1000);
//	UART2_SendString((u8 *)"#000P1780T1000!");
	

}
void Arm_Rotate5()//二维码
{
//		UART2_SendString((u8 *)"#001P1740T1000!");
//		delay_ms(50);
//		UART2_SendString((u8 *)"#000P0900T1000!");
//		delay_ms(1000);
//	  UART2_SendString((u8 *)"#004P0700T0400!");
//		delay_ms(500);
//	  UART2_SendString((u8 *)"#003P0900T1000!");
//		delay_ms(50);
//		UART2_SendString((u8 *)"#002P1580T1000!");
//		delay_ms(50);
//		UART2_SendString((u8 *)"#005P2500T1000!");
			UART2_SendString((u8 *)"#000P0875T1000!");
			//UART2_SendString((u8 *)"#000P2180T1000!");
			delay_ms(50);
			UART2_SendString((u8 *)"#001P1540T1000!");
			delay_ms(1000);
			UART2_SendString((u8 *)"#002P1180T1000!");
			delay_ms(50);
			UART2_SendString((u8 *)"#001P1020T1000!");
			delay_ms(50);
			UART2_SendString((u8 *)"#003P1380T1000!");
	
}

void Arm_Rotate6() //物料
{
	
	UART2_SendString((u8 *)"#005P1660T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#001P1600T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#002P1660T1000!");
  delay_ms(50);
	delay_ms(50);
	UART2_SendString((u8 *)"#003P1340T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#000P2220T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#001P1600T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#002P1180T0800!");
	delay_ms(50);
	UART2_SendString((u8 *)"#001P1190T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#003P0850T0900!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#005P0940T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#003P0770T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#005P0850T0800!");
}

void Arm_Rotate7() //复位
{
//	UART2_SendString((u8 *)"#004P2080T1000!");
//	delay_ms(50);
//	UART2_SendString((u8 *)"#001P1380T1000!");
//	delay_ms(10);
//	UART2_SendString((u8 *)"#002P2485T1000!");
//	delay_ms(1000);
//	UART2_SendString((u8 *)"#000P1540T1000!");
//	delay_ms(50);
//	UART2_SendString((u8 *)"#003P2060T1000!");
//	delay_ms(50);
//	UART2_SendString((u8 *)"#001P1060T1000!");
		UART2_SendString((u8 *)"#005P1660T1000!");
	delay_ms(10);
	UART2_SendString((u8 *)"#003P1540T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#004P2080T1000!");
	delay_ms(50);

	delay_ms(50);
	UART2_SendString((u8 *)"#002P1700T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#001P1490T1000!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#000P1540T1000!");

}

void Arm_Rotate8()//调整机械臂到靶心识别高度
{
	UART2_SendString((u8 *)"#000P2212T0800!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#001P1460T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#002P1860T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#003P1570T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#004P2080T1000!");
//	delay_ms(50);
}

void Arm_Rotate9()//2复位
{
	UART2_SendString((u8 *)"#005P1690T1000!");
	delay_ms(10);
	UART2_SendString((u8 *)"#003P1540T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#004P2080T1000!");
	delay_ms(50);

	delay_ms(50);
	UART2_SendString((u8 *)"#002P1860T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#001P1700T1000!");
	delay_ms(1000);
	UART2_SendString((u8 *)"#000P1540T1000!");
}
void Arm_Rotate10()
{
	delay_ms(50);
	UART2_SendString((u8 *)"#001P1460T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#003P1260T1000!");
  delay_ms(1000);
	delay_ms(1000);
	UART2_SendString((u8 *)"#000P1540T1000!");
	delay_ms(50);
	UART2_SendString((u8 *)"#002P1340T1000!");
}

void Arm_Rotate11()//调整机械臂到靶心
{
	//UART2_SendString((u8 *)"#000P2195T0800!");
	//delay_ms(50);
	UART2_SendString((u8 *)"#003P1800T0500!");
	delay_ms(1000);
	delay_ms(500);
	UART2_SendString((u8 *)"#003P1560T0800!");
	delay_ms(50);
//	delay_ms(50);
}
void Arm_Rotate12()//抬起
{
	UART2_SendString((u8 *)"#001P1700T0800!");
	delay_ms(1000);
	//UART2_SendString((u8 *)"#000P1540T1000!");
	delay_ms(50);
//	delay_ms(50);
}