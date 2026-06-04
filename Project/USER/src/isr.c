/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		isr
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/

int text_angle1;
int bmx055;

#include "isr.h"
float Angle_Count_flag2,angle_nowcoord2;
extern float coord_x_integral,coord_y_integral;
extern unsigned char label_num,big_num;
int time_send_i=0,time_int_i=0;
uint8 last_posex=99,last_posey=99,dt_posex=99,dt_posey=99;
#define DATA_SEND_UART USART_6

void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler();     //调用SDK自带的中断函数 这个函数最后会调用我们设置的回调函数
    __DSB();                    //数据同步隔离
}

uint8_t stepp = 0;

void PIT_IRQHandler(void)
{
    if(PIT_FLAG_GET(PIT_CH0))
    {
        PIT_FLAG_CLEAR(PIT_CH0);
									

			
			if(BMX055_step==1)      //获取陀螺仪零漂值
			{
				BMX055_i++;
				if(BMX055_i==1000)
				{		
					BMX055_lingpiao=myCar_yaw;
					dt_myCar_yaw=BMX055_lingpiao/1000;
					BMX055_step=0;	
					bmx055=1;
				}		
			}
			bmx055++;
			myCar_yaw_Change=myCar_yaw-dt_myCar_yaw*bmx055*1;   //陀螺仪去零漂


	
	
  			Get_Car_Angle();   //获取陀螺仪偏航角
			
				if(encoder_step==1)     //编码器标志位
				{			
					Route_Count();        //计算瞬时路程					
					Coord_Count();	      //获取编码器坐标值
				}
				
				
			
		  	status1 = gpio_get(C25);

		   
    }
    
		
		
		
    if(PIT_FLAG_GET(PIT_CH1))
    {
        PIT_FLAG_CLEAR(PIT_CH1);

			
			
			
			
//		Motor_Angle_PidCorrect();	//横向跑
			
			
			

			

			
			
			
//		if(angle_step==1)
//		{
//			Angle_run(Change_Angle(angle_nowcoord));
//		}
//			




		motor_en();
	
//	 Angle_run(Turn_Rate_Control(Change_Angle(85)));	    //角度测试	
	
//	 Motor_PidCorrect();                                 //直跑测试	
	
	
	
//		else if(motor_step==2)
//		{
//      Motor_PidCorrect2();			
//		}
		
			
    Data_Send_Line(USART_6);   //上位机	
		
		
		
		

		
		
//if(Real_Distance<=0.5)   //急停测试
//{
//  KI=0.9;
//  Motor_PidCorrect();
//}
//else
//{
//	QIWANG=0;
//	KI=100;
//  Motor_PidCorrect();
//	
//}








//Angle_run(Change_Angle(45));		
		
			
		
		
	time_send_i++;
	if(time_send_i%20==0)
	{
		if(stuck_i) 
			{
				dt_posex=pose_x-last_posex;
				dt_posey=pose_y-last_posey;
				last_posex=pose_x;
				last_posey=pose_y;
				if(dt_posex==0&&dt_posey==0) 
				{
						if(10>=pose_x&&pose_x>=3) 	rightmove_i=1;
						else if(-10<=pose_x&&pose_x<=-3) 	leftmove_i=1;
						if((abs(pose_y-4))<=2&&abs(pose_x)<=2) 
						{
							stuck_i=0;	
							dt_posex=99;
							dt_posey=99;
							last_posex=99;
							last_posey=99;
						}
				}
			 }
		
			if(time_send_i==200)	
		{
			time_send_i=0;
			time_int_i++;
			send_msg(DATA_SEND_UART, time_int_i, time_send_i*5);
		}
	}

//		if(time_send_i%25==0)
//	{
//			
//			time_send_i=0;		
//	}
		
		
		
		
//	if(Angle_Count_flag2==0)    //测试角度
//	{	
//	 angle_nowcoord2=Angle_Count(4,4);    //计算目标角度	
//	 Angle_Count_flag2=1;
//	}		
//	 Angle_run(Turn_Rate_Control(Change_Angle(80)));
//	 text_angle1=myCar_yaw-angle_nowcoord2;			
//	
	
	
	
	


	
	
//      Motor_Output(6000,6000, 6000,6000);
			
			
//			Angle_Control3(angle_coord);
			
			
//			xyz_pid(6000,4000,0);
			

			  
    }
    
    if(PIT_FLAG_GET(PIT_CH2))
    {
        PIT_FLAG_CLEAR(PIT_CH2);
    }
    
    if(PIT_FLAG_GET(PIT_CH3))
    {
        PIT_FLAG_CLEAR(PIT_CH3);
        //pit_start(PIT_CH0);
       
        
    }

    __DSB();
}

void GPIO1_Combined_0_15_IRQHandler(void)
{
    if(GET_GPIO_FLAG(B17))
    {
        CLEAR_GPIO_FLAG(B17);//清除中断标志位
    }
        if(GET_GPIO_FLAG(B1))
    {
        CLEAR_GPIO_FLAG(B1);//清除中断标志位
    }
        if(GET_GPIO_FLAG(B0))
    {
        CLEAR_GPIO_FLAG(B0);//清除中断标志位
    }
        if(GET_GPIO_FLAG(B15))
    {
        CLEAR_GPIO_FLAG(B15);//清除中断标志位
    }
//    DisableGlobalIRQ();//关闭全部中断，防止打断debug
//    while(DebugUI());
//    EnableGlobalIRQ(0); 
}


void GPIO2_Combined_16_31_IRQHandler(void)
{
    if(GET_GPIO_FLAG(C16))
    {
        CLEAR_GPIO_FLAG(C16);//清除中断标志位
    }
    
    
}



void GPIO2_Combined_0_15_IRQHandler(void)
{
    if(GET_GPIO_FLAG(MT9V03X_VSYNC_PIN))
    {
        //不用清除标志位，标志位在mt9v03x_vsync函数内部会清除
        if(1 == flexio_camera_type)mt9v03x_vsync();
    }
    if(GET_GPIO_FLAG(SCC8660_VSYNC_PIN))
    {
        //不用清除标志位，标志位在scc8660_vsync函数内部会清除
        if(2 == flexio_camera_type)scc8660_vsync();
    }
}



/*
中断函数名称，用于设置对应功能的中断函数
Sample usage:当前启用了周期定时器中断
void PIT_IRQHandler(void)
{
    //务必清除标志位
    __DSB();
}
记得进入中断后清除标志位
CTI0_ERROR_IRQHandler
CTI1_ERROR_IRQHandler
CORE_IRQHandler
FLEXRAM_IRQHandler
KPP_IRQHandler
TSC_DIG_IRQHandler
GPR_IRQ_IRQHandler
LCDIF_IRQHandler
CSI_IRQHandler
PXP_IRQHandler
WDOG2_IRQHandler
SNVS_HP_WRAPPER_IRQHandler
SNVS_HP_WRAPPER_TZ_IRQHandler
SNVS_LP_WRAPPER_IRQHandler
CSU_IRQHandler
DCP_IRQHandler
DCP_VMI_IRQHandler
Reserved68_IRQHandler
TRNG_IRQHandler
SJC_IRQHandler
BEE_IRQHandler
PMU_EVENT_IRQHandler
Reserved78_IRQHandler
TEMP_LOW_HIGH_IRQHandler
TEMP_PANIC_IRQHandler
USB_PHY1_IRQHandler
USB_PHY2_IRQHandler
ADC1_IRQHandler
ADC2_IRQHandler
DCDC_IRQHandler
Reserved86_IRQHandler
Reserved87_IRQHandler
GPIO1_INT0_IRQHandler
GPIO1_INT1_IRQHandler
GPIO1_INT2_IRQHandler
GPIO1_INT3_IRQHandler
GPIO1_INT4_IRQHandler
GPIO1_INT5_IRQHandler
GPIO1_INT6_IRQHandler
GPIO1_INT7_IRQHandler
GPIO1_Combined_0_15_IRQHandler
GPIO1_Combined_16_31_IRQHandler
GPIO2_Combined_0_15_IRQHandler
GPIO2_Combined_16_31_IRQHandler
GPIO3_Combined_0_15_IRQHandler
GPIO3_Combined_16_31_IRQHandler
GPIO4_Combined_0_15_IRQHandler
GPIO4_Combined_16_31_IRQHandler
GPIO5_Combined_0_15_IRQHandler
GPIO5_Combined_16_31_IRQHandler
WDOG1_IRQHandler
RTWDOG_IRQHandler
EWM_IRQHandler
CCM_1_IRQHandler
CCM_2_IRQHandler
GPC_IRQHandler
SRC_IRQHandler
Reserved115_IRQHandler
GPT1_IRQHandler
GPT2_IRQHandler
PWM1_0_IRQHandler
PWM1_1_IRQHandler
PWM1_2_IRQHandler
PWM1_3_IRQHandler
PWM1_FAULT_IRQHandler
SEMC_IRQHandler
USB_OTG2_IRQHandler
USB_OTG1_IRQHandler
XBAR1_IRQ_0_1_IRQHandler
XBAR1_IRQ_2_3_IRQHandler
ADC_ETC_IRQ0_IRQHandler
ADC_ETC_IRQ1_IRQHandler
ADC_ETC_IRQ2_IRQHandler
ADC_ETC_ERROR_IRQ_IRQHandler
PIT_IRQHandler
ACMP1_IRQHandler
ACMP2_IRQHandler
ACMP3_IRQHandler
ACMP4_IRQHandler
Reserved143_IRQHandler
Reserved144_IRQHandler
ENC1_IRQHandler
ENC2_IRQHandler
ENC3_IRQHandler
ENC4_IRQHandler
TMR1_IRQHandler
TMR2_IRQHandler
TMR3_IRQHandler
TMR4_IRQHandler
PWM2_0_IRQHandler
PWM2_1_IRQHandler
PWM2_2_IRQHandler
PWM2_3_IRQHandler
PWM2_FAULT_IRQHandler
PWM3_0_IRQHandler
PWM3_1_IRQHandler
PWM3_2_IRQHandler
PWM3_3_IRQHandler
PWM3_FAULT_IRQHandler
PWM4_0_IRQHandler
PWM4_1_IRQHandler
PWM4_2_IRQHandler
PWM4_3_IRQHandler
PWM4_FAULT_IRQHandler
Reserved171_IRQHandler
GPIO6_7_8_9_IRQHandler*/



