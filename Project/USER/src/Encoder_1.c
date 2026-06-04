#include "Encoder.h"
#include "headfile.h"

//编码器
#define  ENCODER_Left1_A         QTIMER2_TIMER0_C3     //左前
#define  ENCODER_Left1_B         QTIMER2_TIMER3_C25
#define  ENCODER_Left2_A         QTIMER1_TIMER0_C0     //左后
#define  ENCODER_Left2_B         QTIMER1_TIMER1_C1
#define  ENCODER_Right1_A        QTIMER3_TIMER2_B18     //右前
#define  ENCODER_Right1_B        QTIMER3_TIMER3_B19
#define  ENCODER_Right2_A        QTIMER1_TIMER2_C2     //右后
#define  ENCODER_Right2_B        QTIMER1_TIMER3_C24


int g_SpeedGetLeft1,g_SpeedGetLeft2;  //四电机编码器读值
int g_SpeedGetRight1,g_SpeedGetRight2;
int status1;

int encoder_step=1;    //编码器标志位


float real_speed1,real_speed2;
double Distance_Integral;
double Real_Distance,Average_Pulse;


void Encoder_init()      	//编码器初始化   一个QTIMER可以 创建两个正交解码
{   
    qtimer_quad_init(QTIMER_2,ENCODER_Left1_A,ENCODER_Left1_B);
    qtimer_quad_init(QTIMER_3,ENCODER_Right1_A,ENCODER_Right1_B); 
	
	  qtimer_quad_init(QTIMER_1,ENCODER_Left2_A,ENCODER_Left2_B);
    qtimer_quad_init(QTIMER_1,ENCODER_Right2_A,ENCODER_Right2_B);		
}


void SpeedGet1(void)            //编码器采集滤波 前两轮
{
    static int g_SpeedGetRight1_temp;
    static int g_SpeedGetLeft1_temp;
    
    g_SpeedGetRight1 = qtimer_quad_get(QTIMER_3,ENCODER_Right1_A);	    //编码器右前
//    if(gpio_get(B19) == 1)
//        g_SpeedGetRight = -g_SpeedGetRight;
	
	if(status1==1)
	{
		g_SpeedGetLeft1 = qtimer_quad_get(QTIMER_2,ENCODER_Left1_A);       //编码器左前
	}
	else
	{
    g_SpeedGetLeft1 = -qtimer_quad_get(QTIMER_2,ENCODER_Left1_A);
	}

//    if(gpio_get(C1) == 0)
//        g_SpeedGetLeft = -g_SpeedGetLeft;

    g_SpeedGetRight1 = g_SpeedGetRight1_temp * 0.3 + g_SpeedGetRight1*0.7;
    g_SpeedGetLeft1 = g_SpeedGetLeft1_temp * 0.3 + g_SpeedGetLeft1*0.7;
	
    g_SpeedGetRight1_temp = g_SpeedGetRight1;
    g_SpeedGetLeft1_temp = g_SpeedGetLeft1;

    real_speed1 = (g_SpeedGetLeft1 + g_SpeedGetRight1) / 2;
//    qtimer_quad_clear(QTIMER_1,ENCODER_Right1_A);   //清空编码器计数值
//    qtimer_quad_clear(QTIMER_1,ENCODER_Left1_A);	
}	
	

 void SpeedGet2(void)            //编码器采集滤波 后两轮
{
      
	  static int g_SpeedGetRight2_temp;
    static int g_SpeedGetLeft2_temp;
	
    g_SpeedGetRight2 = qtimer_quad_get(QTIMER_1,ENCODER_Right2_A);	    //编码器右后
//    if(gpio_get(B19) == 1)
//        g_SpeedGetRight = -g_SpeedGetRight;
	
    g_SpeedGetLeft2 = -qtimer_quad_get(QTIMER_1,ENCODER_Left2_A);       //编码器左后
//    if(gpio_get(C1) == 0)
//        g_SpeedGetLeft = -g_SpeedGetLeft;
	
    g_SpeedGetRight2 = g_SpeedGetRight2_temp * 0.3 + g_SpeedGetRight2*0.7;
    g_SpeedGetLeft2 = g_SpeedGetLeft2_temp * 0.3 + g_SpeedGetLeft2*0.7;
	
    g_SpeedGetRight2_temp = g_SpeedGetRight2;
    g_SpeedGetLeft2_temp = g_SpeedGetLeft2;

    real_speed2 = (g_SpeedGetLeft2 + g_SpeedGetRight2) / 2;
//    qtimer_quad_clear(QTIMER_1,ENCODER_Right2_A);  //清空编码器计数值
//    qtimer_quad_clear(QTIMER_1,ENCODER_Left2_A);

}


float Route_Count()    //计算瞬时路程
{
	  SpeedGet1();
	  SpeedGet2();
	
	  Average_Pulse=(real_speed1+real_speed2)/2;	
	  Distance_Integral +=Average_Pulse;
	
	  Real_Distance = (float)Distance_Integral * Unit_Range_Pulse; 
	  Clear_Encoder();
	
		return Real_Distance;
}


void Clear_Encoder()     //清空编码器计数值
{		
    qtimer_quad_clear(QTIMER_2,ENCODER_Left1_A);
	  qtimer_quad_clear(QTIMER_1,ENCODER_Left2_A);   
	
    qtimer_quad_clear(QTIMER_3,ENCODER_Right1_A);  
	  qtimer_quad_clear(QTIMER_1,ENCODER_Right2_A);
}



