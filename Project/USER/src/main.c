/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		main
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.24
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/


//整套推荐IO查看Projecct文件夹下的TXT文本



//打开新的工程或者工程移动了位置务必执行以下操作
//第一步 关闭上面所有打开的文件
//第二步 project  clean  等待下方进度条走完



#include "headfile.h"
#include "string.h"
#include "stdio.h"
#include "math.h"



void CarInformationInit(int mode)
{
    flash_init();
    if(mode==0)//写入扇区
    {
        int FlashSector_Now = 1014;
        int Flash_Addr_Now = 0;
        //float扇区处理
        for(int i = 3; i < 7; i++)
        {
            for(int j = 0; j < 10; j++)
            {
                iValuable[i][j] = float_conversion_uint32(fValuable[i][j]);
            }
        }
        for(int i = 0; i < 10; i++)
        {
            flash_erase_sector(FlashSector_Now);
            flash_page_program(FlashSector_Now, 0, &iValuable[i][0], 10);
            FlashSector_Now++;
        }
        for(int i = 0; i < 3; i++)
        {
            for(int j = 0; j < 10; j++)
            {
                *iValue[i][j] = iValuable[i][j];
            }
        }
        for(int i = 3; i < 7; i++)
        {
            for(int j = 0; j < 10; j++)
            {
                *fValue[i][j] = uint32_conversion_float(iValuable[i][j]);
            }
        }
    }
    else//读取扇区
    {
        int FlashSector_Now = 1014;
        int Flash_Addr_Now = 0;
        SCB_InvalidateDCache();//清空cache
        for(int i = 0; i < 10; i++)
        {
            flash_read_page(FlashSector_Now, 0, &iValuable[i][0], 10);
            FlashSector_Now++;
        }
        for(int i = 0; i < 3; i++)
        {
            for(int j = 0; j < 10; j++)
            {
                *iValue[i][j] = iValuable[i][j];
            }
        }
        for(int i = 3; i < 7; i++)
        {
            for(int j = 0; j < 10; j++)
            {
                *fValue[i][j] = uint32_conversion_float(iValuable[i][j]);
            }
        }
    }

}



int main(void)
{
	
    DisableGlobalIRQ();
    board_init();   //务必保留，本函数用于初始化MPU 时钟 调试串口

    MotorInit();	
    lcd_init();
		Beep_Init();
		Encoder_init();
	  DialInit();//拨码初始化
	  Servomotor_init();//舵机初始化
		MyKeyInit();
	
		CarInformationInit(0); //0写入  1读取
  	pit_init();                      //初始化pit外设   周期定时器中断  	
	  pit_interrupt_ms(PIT_CH0,5);     //初始化pit通道0 周期
  	pit_interrupt_ms(PIT_CH1,5); 
  	NVIC_SetPriority(PIT_IRQn,15);   //设置中断优先级 范围0-15 越小优先级越高 四路PIT共用一个PIT中断函数
    UartData_init();
	


	
	  m=555;aa=1;bb=2;cc=0;dd=0;
	

  	uint8 ErrLoop = 0;    //陀螺仪初始化
	  simiic_init();
    while(BMX055_init() == 0)
		{                
      ErrLoop++;
      if(ErrLoop == 5)
			{
        lcd_showint16(60,0,m);//初始化失败
				//如果tft屏显示555则陀螺仪初始化失败
				systick_delay_ms(500);
			}
    }
//		GyroOffset_init();//陀螺仪零飘初始化			
    EnableGlobalIRQ(0);
    lcd_clear(YELLOW);	  
			
			
		int bi = 5,ts=1;
		int dial,dial_last;

		while(1)
			{		
//  			DebugUI();

	//			angleText();
//				ServoMotor_Text();
	//			gpio_set(C7,1);   //电磁铁通电
	//  Data_Send_Line(USART_6);   //上位机
				
				
	//  Data_Send_MotoPWM();

				
				
	//			angleText();


	//bianmaqitext();	
			

























				test_key();            //****************************************************************流程

//  			DebugUI();    


//if(Real_Distance>=5)       // 1.直跑急停测试
//{
//	QIWANG=0;
//	KP=600;   //300
//	KI=50;   //50
//	KD=10;
//	
//	KP2=600;   //300
//	KI2=50;   //50
//	KD2=10;
//	
//	KP3=600;   //300
//	KI3=50;   //50
//	KD3=10;
//	
//	KP4=600;   //300
//	KI4=50;   //50
//	KD4=10;
//}

//  yidian();                // 3.起跑(1,1)坐标点测试

//  yidian();                // 4.发车点（1,,-2）测试

//	rukujiaozheng();         // 5.入库测试
   	
//	ervoMotor_Text();        //抓取测试

//	angleText();             //转向跑测试

//  bianmaqitext();	         //计编码器脉冲数

//	if(Real_Distance>=2&&Real_Distance<5)     //减速测试
//	{
//		QIWANG=35;
//	  KI3=50;
//   	KI4=50;
//  	KI3=50;
//  	KI4=50;
//	}

//	if(g_SpeedGetLeft1>=75)    //急停测试
//	{
//		QIWANG=0;
//		KP=600;   //300
//		KI=50;   //50
//		KD=10;
//		
//		KP2=600;   //300
//		KI2=50;   //50
//		KD2=10;
//		
//		KP3=600;   //300
//		KI3=50;   //50
//		KD3=10;
//		
//		KP4=600;   //300
//		KI4=50;   //50
//		KD4=10;
//	}















//				 get_information_1();
//				 dd=Turn_x_Control2();
//				 xyz_pid2(1*dd,1*cc,0);
























		



//while(stuck_i)
//			{
//				get_information();
////				dt_posex=pose_x-last_posex;
////				dt_posey=pose_y-last_posey;
////				last_posex=pose_x;
////				last_posey=pose_y;
//				xx=Turn_x_Control();
//				yy=Turn_y_Control();
//				xyz_pid2(xx,yy,0);
//				if(rightmove_i) 
//				{
//					xyz_pid2(5000,0,0);
//					systick_delay_ms(50);
//					Motor_Stop();
//					rightmove_i=0;
//				}
//				else if(leftmove_i)
//				{
//					xyz_pid2(-5000,0,0);
//					systick_delay_ms(50);
//					Motor_Stop();
//					leftmove_i=0;
//				}
//			}
		
		
		
		
		
		
		
		
		
		

		dial=GetDial();           //拨码显示tft屏
 //   if(dial_last!=dial)lcd_clear(YELLOW);	 //拨码清屏
//    if((dial&0x08)==0x08)	
		if((dial&0x04)==0x04)     //测试用
		{
			
			lcd_showstr(0,0,"leftA1:");
			lcd_showint16(90,0,yellow_angle_error);  
			
			lcd_showstr(0,2,"l_ro:");
			lcd_showint16(90,2,yellow_angle_error);  

			lcd_showstr(0,4,"yellow:");
			lcd_showint16(90,4,yellow_angle_error);  
		

			lcd_showstr(0,6,"Distance:");
			lcd_showfloat(90,6,Distance_Integral,5,3);			

		}
		if((dial&0x02)==0x02)
		{
			
			lcd_showstr(0,0,"Yaw:");
			lcd_showfloat(90,0,myCar_yaw_Change,3,3);      //偏航角	  
			lcd_showstr(0,2,"Distance:");
			lcd_showfloat(90,2,Real_Distance,3,3);         //路程
			lcd_showstr(0,4,"Coord_x:");
			lcd_showfloat(90,4,coord_x_integral,3,3);      //x坐标
			lcd_showstr(0,6,"Coord_y:");
			lcd_showfloat(90,6,coord_y_integral,3,3);      //y坐标
			
		}
		if((dial&0x01)==0x01)   
		{		
			
			lcd_showstr(0,0,"Encoder1:");
			lcd_showint16(90,0,g_SpeedGetLeft1);           //tft屏显示编码器数值
			lcd_showstr(0,2,"Encoder2:");
			lcd_showint16(90,2,g_SpeedGetRight1);
			lcd_showstr(0,4,"Encoder3:");
			lcd_showint16(90,4,g_SpeedGetLeft2);
			lcd_showstr(0,6,"Encoder4:");
			lcd_showint16(90,6,g_SpeedGetRight2);			
			
		}
		dial_last=dial;			
   }
}



