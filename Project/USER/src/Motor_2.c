#include "Motor.h"
#include "headfile.h"

#define  PWM_Right1_A    PWM1_MODULE3_CHA_D0    //右前正转
#define  PWM_Right1_B    PWM2_MODULE3_CHB_D3    //右前反转   
#define  PWM_Right2_A    PWM1_MODULE0_CHB_D13   //右后正转 
#define  PWM_Right2_B    PWM1_MODULE0_CHA_D12   //右后反转
#define  PWM_left1_A    PWM1_MODULE3_CHB_D1     //左前正转
#define  PWM_left1_B    PWM2_MODULE3_CHA_D2     //左前反转
#define  PWM_left2_A    PWM1_MODULE1_CHA_D14    //左后正转
#define  PWM_left2_B    PWM1_MODULE1_CHB_D15    //左后反转

int motor_step=0;       //增量式标志位

float Constrain_Float(float amt, float low, float high)    //限幅
{
    return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}


void MotorInit(void)   //电机初始化
{
	  pwm_init(PWM_Right1_A , FREQ, 0);	
    pwm_init(PWM_Right1_B , FREQ, 0);
    pwm_init(PWM_Right2_A , FREQ, 0);
	  pwm_init(PWM_Right2_B , FREQ, 0);	
	
		pwm_init(PWM_left1_A , FREQ, 0);	
    pwm_init(PWM_left1_B , FREQ, 0);
    pwm_init(PWM_left2_A , FREQ, 0);
	  pwm_init(PWM_left2_B , FREQ, 0);
}


int leftAA,rightAA,leftBB,rightBB; 

void Motor_PidCorrect(void)    //电机增量式匀速
{	
	
	leftAA=Rate_SControl(Chasu_Control(PidIncCtrl1(QIWANG-g_SpeedGetLeft1)));
	rightAA=-Rate_SControl(-Chasu_Control2(PidIncCtrl2(QIWANG-g_SpeedGetRight1)));
	
	leftBB=Rate_SControl(Chasu_Control(PidIncCtrl3(QIWANG-g_SpeedGetLeft2)));
	rightBB=-Rate_SControl(-Chasu_Control2(PidIncCtrl4(QIWANG-g_SpeedGetRight2)));
	
//	leftAA=Turn_Rate_Control1(PidIncCtrl1(QIWANG-g_SpeedGetLeft1));
//	rightAA=Turn_Rate_Control2(PidIncCtrl2(QIWANG-g_SpeedGetRight1));
//	
////	leftBB=Turn_Rate_Control1(PidIncCtrl3(QIWANG-g_SpeedGetLeft2));
////	rightBB=Turn_Rate_Control2(PidIncCtrl4(QIWANG-g_SpeedGetRight2));
////	
//	
//	leftBB=PidIncCtrl3(QIWANG-g_SpeedGetLeft2);
//	rightBB=PidIncCtrl4(QIWANG-g_SpeedGetRight2);
	Motor_Output(leftAA,rightAA,leftBB,rightBB);
	
}	
void Motor_PidCorrect2(void)    //电机增量式匀速
{	

	leftAA=Chasu_Control(PidIncCtrl1(QIWANG-g_SpeedGetLeft1));
	rightAA=Chasu_Control(PidIncCtrl2(QIWANG-g_SpeedGetRight1));
	
	leftBB=Chasu_Control(PidIncCtrl3(QIWANG-g_SpeedGetLeft2));
	rightBB=Chasu_Control(PidIncCtrl4(QIWANG-g_SpeedGetRight2));	
	
}	
	
void Motor_Output(int32 leftA, int32 rightA, int32 leftB, int32 rightB)  //电机输出
{
	
	leftA=Constrain_Float(leftA, MOTOR_MIN, MOTOR_MAX);     //左轮占空输出限幅
	leftB=Constrain_Float(leftB, MOTOR_MIN, MOTOR_MAX); 	
	rightA=Constrain_Float(rightA, MOTOR_MIN, MOTOR_MAX);   //右轮占空输出限幅
	rightB=Constrain_Float(rightB, MOTOR_MIN, MOTOR_MAX);
	
	if(leftA >= 0)
	{
		pwm_duty(PWM_left1_A,leftA);
	  pwm_duty(PWM_left1_B,0);
	}
	else
  {
	  pwm_duty(PWM_left1_B,-leftA);
	  pwm_duty(PWM_left1_A,0);
	}
	
	if(rightA >= 0)
	{
	  pwm_duty(PWM_Right1_A,rightA);
		pwm_duty(PWM_Right1_B,0);
	}
	else
	{
	  pwm_duty(PWM_Right1_B,-rightA);
		pwm_duty(PWM_Right1_A,0);
	}
	
	if(leftB >= 0)
	{
	  pwm_duty(PWM_left2_A,leftB);
		pwm_duty(PWM_left2_B,0);
	}
	else
	{ 
	  pwm_duty(PWM_left2_B,-leftB);
		pwm_duty(PWM_left2_A,0);
	}
	
	if(rightB >= 0)
	{
	  pwm_duty(PWM_Right2_A,rightB);
		pwm_duty(PWM_Right2_B,0);
	}
	else
	{
	  pwm_duty(PWM_Right2_B,-rightB);
		pwm_duty(PWM_Right2_A,0);
	}
}


void Motor_Restrict(float leftA, float rightA, float leftB, float rightB)   
{
    static float leftALast = 0, rightALast = 0, leftBLast = 0, rightBLast = 0;
	
    leftA = leftALast + Constrain_Float(leftA - leftALast, -5000, 5000);
    rightA = rightALast + Constrain_Float(rightA - rightALast, -5000, 5000);
    leftB = leftBLast + Constrain_Float(leftB - leftBLast, -5000, 5000);
    rightB = rightBLast + Constrain_Float(rightB - rightBLast, -5000, 5000);

    Constrain_Float(leftA, MOTOR_MIN, MOTOR_MAX);      //防止电机转速反差过大
    Constrain_Float(rightA, MOTOR_MIN, MOTOR_MAX);
    Constrain_Float(leftB, MOTOR_MIN, MOTOR_MAX);
    Constrain_Float(rightB, MOTOR_MIN, MOTOR_MAX);

    leftALast = leftA;
    rightALast = rightA;
    leftBLast = leftB;
    rightBLast = rightB;
}

	 
void Motor_Stop(void) 
{	
	  pwm_duty(PWM_Right1_A,0);
	  pwm_duty(PWM_Right1_B,0);
    pwm_duty(PWM_left1_A,0);
	  pwm_duty(PWM_left1_B,0);
      			
	  pwm_duty(PWM_Right2_A,0);
	  pwm_duty(PWM_Right2_B,0);
    pwm_duty(PWM_left2_A,0);
	  pwm_duty(PWM_left2_B,0);	
} 

    

void Motor_Quickstop2(void) 
{	
	 	Motor_Stop();
	
  	pwm_duty(PWM_Right1_A,0);
	  pwm_duty(PWM_Right1_B,4000);
    pwm_duty(PWM_left1_A,0);
	  pwm_duty(PWM_left1_B,4000);
      			
	  pwm_duty(PWM_Right2_A,0);
	  pwm_duty(PWM_Right2_B,4000);
    pwm_duty(PWM_left2_A,0);
	  pwm_duty(PWM_left2_B,4000);	
	
	  systick_delay_ms(100);		
  	Motor_Stop();
} 



void bianmaqitext()
{
	
	systick_delay_ms(3000);	
		
  while(Real_Distance<=2)
	{
		KP=45;
		motor_step=1;                    //中断里直跑			
	}
  motor_step=0; 
	Motor_Quickstop() ;
	
//	lcd_showstr(0,6,"Distance:");
//  lcd_showfloat(90,6,Distance_Integral,5,3);	
	lcd_showstr(0,2,"Distance:");
  lcd_showfloat(90,2,Real_Distance,3,3);  //路程
	
	systick_delay_ms(50000);
}


void slow_down()
{
	QIWANG=25;
	
	KI=50;
	KI2=50;
	KI3=50;
	KI4=50;
}

void speed_up()
{
	QIWANG=75;
	
	KI=50;
	KI2=50;
	KI3=50;
	KI4=50;
}




void Motor_Quickstop()    //急停
{	
	QIWANG=0;
	KP=600;   //300
	KI=50;   //50
	KD=10;
	
	KP2=600;   //300
	KI2=50;   //50
	KD2=10;
	
	KP3=600;   //300
	KI3=50;   //50
	KD3=10;
	
	KP4=600;   //300
	KI4=50;   //50
	KD4=10;
}
//void canshu()     //参数回归
//{
//	QIWANG=60;
//	
//	KP=0;     //15      
//	KI=20;    //0.9
//	KD=0;	

//	KP2=0;     //15       
//	KI2=20;    //0.9
//	KD2=0;	

//	KP3=1600;     //15      
//	KI3=25;    //0.9
//	KD3=0;	

//	KP4=1600;     //15       
//	KI4=25;    //0.9
//	KD4=0;

//}

void canshu()     //参数回归
{
	QIWANG=75;
	
	KP=0;     //15      
	KI=35;    //0.9
	KD=0;	

	KP2=0;     //15       
	KI2=60;    //0.9
	KD2=0;	

	KP3=1600;     //15      
	KI3=65;    //0.9
	KD3=0;	

	KP4=1600;     //15       
	KI4=35;    //0.9
	KD4=0;

}



void motor_en()
{	
		static int motor_en_i=0;
		if(motor_step==1)
		{
			Motor_PidCorrect();
			motor_en_i=0;
		}	
		else if(motor_step==0)
		{	
			if(motor_en_i==0)	
			{	
				Motor_Stop();
				motor_en_i=1;
			}
		}
		
//		switch(motor_step)
//		{
//			case 0:
//				Motor_Stop();
//				motor_step=99;
//				break;
//			case 1:
//				Motor_PidCorrect();
//				break;
//			default:
//				break;
//		}	
}







//void Motor_Angle_PidCorrect(void)    //横跑匀速
//{	
//	int leftA1,rightA1,leftB2,rightB2; 

//	leftA1=Turn_angle_Control(PidIncCtrl1(QIWANG-g_SpeedGetLeft1));
//	rightA1=-Turn_angle_Control2(PidIncCtrl2(QIWANG-g_SpeedGetRight1));
//	
//	leftB2=-Turn_angle_Control3(PidIncCtrl3(QIWANG-g_SpeedGetLeft2));
//	rightB2=Turn_angle_Control4(PidIncCtrl4(QIWANG-g_SpeedGetRight2));
//	
//	Motor_Output(leftA1,rightA1,leftB2,rightB2);
//	
//}	