#include "headfile.h"
#include "SEEKFREE_FONT.h"
#include "ServoMotor.h"


#define S_MOTOR_PIN    PWM4_MODULE3_CHA_C31    //定义舵机引脚
#define diancitie      C27

uint16 duty;


void Servomotor_init()
{
	
	 pwm_init(S_MOTOR_PIN, 330, 45000);    // 舵机初始化
	 gpio_init(diancitie,GPO,0,GPIO_PIN_CONFIG);   //电磁铁初始化	
	
}


void ServoMotor_Control(int flag)
{    
	if (flag==11)
	{
		duty =17000; 	    
		duty += 1;    //限幅
		if(17000 > duty) duty =17000;	//控制舵机达到指定位置
		
		pwm_duty(S_MOTOR_PIN, duty);
		gpio_set(diancitie,1);   //电磁铁通电
	}	
	
 if (flag==00)
 {
		 duty =45000;
	   duty += 1;
		 if(45000 < duty) duty =45000; //控制舵机达到指定位置		
	 
	   pwm_duty(S_MOTOR_PIN, duty);
		 gpio_set(diancitie,0);
 }
	if (flag==10)
	{
		duty =17000; 	    
		duty += 1;    //限幅
		if(17000 > duty) duty =17000;	//控制舵机达到指定位置
		
		pwm_duty(S_MOTOR_PIN, duty);
		gpio_set(diancitie,0);   //电磁铁通电
	}	
	
 if (flag==01)
 {
		 duty =45000;
	   duty += 1;
		 if(45000 < duty) duty =45000; //控制舵机达到指定位置	
	 
	   pwm_duty(S_MOTOR_PIN, duty);
		 gpio_set(diancitie,1);
 } 

 
}



void PickUp()
{
	
  ServoMotor_Control(10);	
//	systick_delay_ms(500);
	ServoMotor_Control(11);
  systick_delay_ms(200);			
  ServoMotor_Control(01);					
  
}



void LayDown()
{
	
  ServoMotor_Control(11);	
  systick_delay_ms(80);			
  ServoMotor_Control(10);			
//  systick_delay_ms(500);	
  ServoMotor_Control(00);	
  
}


void ServoMotor_Text()     //抓取测试
{
	systick_delay_ms(1000);	  
	PickUp();
	systick_delay_ms(1000);			
	LayDown();
	systick_delay_ms(1000);	
}