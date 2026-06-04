#include  "Debug_UI.h"

//如果需要修改页数和行数的话
//需要修改名字数组和指针变量数组




int test1,test2,test3,test9,test10,test11;
float	test4,test5,test6,test7,test8;





static int    scanMode   = 0;
static int    scanPeriod = 0;
static int    keySameTimes = 0;
static MYKEY_STATE_e keyValue = 0;
static MYKEY_STATE_e keyValueLast = -1;
static int      lockValue = 0;
static int      lockValueLast = 1;
static int      lineValue = 0;
static int      lineValueLast = 1;
static int      pageValue = 2; //设定首页
static int      pageValueLast = 1;

PIN_enum MYKEY_PTxn[MYKEY_MAX] = {B20,B23,B21,B0,B1};   //按键左右上下中
PIN_enum DIAL_PTxn[DIAL_MAX] = {C16,C18,C26,B22};      //拨码从下往上

#define  BEEP_PIN B10

char valueName[PAGENUM][LINENUM][13] = //各页数据名称
{
    {"test1", "test9", "test10", "test11","0","0","0", "0", "0", "0"},
    {"0","0", "0", "0","0","0","0","0","0","0"},                         
    {"KP", "KI","KP2","KI2","KP3", "KI3", "KP4","KI4",  "QIWANG","0"},                      //直跑增量式参数后轮
    {"Angle_P", "Angle_I", "Angle_D", "RAngle_KP", "RAngle_KD", "0", "Chasu_KP", "Chasu_KD", "RAngle_KP0", "RAngle_KD0"},   //转向环参数     直跑角度、角加速度参数
    {"test5", "0", "0", "0","0", "0", "0","0","0","0"},
    {"test6", "0", "0", "0","0", "0", "0","0", "0", "0"},
    {"test7", "0", "0", "0","0", "0", "0", "0", "0", "0"},
    {"0","0","0", "0", "0", "0","0","0", "0", "0"},
    {"0","0","0", "0", "0", "0", "Value86", "Value87", "Value88", "Value89"},
    {"Value90", "Value91", "Value92", "Value93", "Value94", "Value95", "Value96", "Value97", "Value98", "Value99"},
};

int *iValue[PAGENUM][LINENUM] = //int类型数据
{
    {&test1, &test9, &test10, &test11, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {&KP, &KI, &KP2, &KI2, &KP3, &KI3, &KP4, &KI4, &QIWANG, 0},                //直跑增量式参数后轮
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
};
int32 iValuable[PAGENUM][LINENUM] =     //初始值         75速度直跑
{
    {1, 9, 10, 11, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 35, 0, 60, 1600, 60, 1600, 35, 75, 0},                                  //直跑增量式参数后轮
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
};

//int32 iValuable[PAGENUM][LINENUM] =     //初始值       65速度直跑
//{
//    {1, 9, 10, 11, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 40, 0, 40, 1600, 45, 1600, 45, 65, 0},                                  //直跑增量式参数后轮
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
//};





float *fValue[PAGENUM][LINENUM] = //float类型数据
{
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {&Angle_P, &Angle_I, &Angle_D, &RAngle_KP, &RAngle_KD, 0, &Chasu_KP, &Chasu_KD, &RAngle_KP0, &RAngle_KD0},    //转向环参数     直跑角度、角加速度参数
    {&test5, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {&test6, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {&test7, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
};

float fValuable[PAGENUM][LINENUM] =     //初始值
{
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {1200, 5, 0, 120, 1, 0, 8800, 50, 80, 1},                          //转向环参数     直跑角度、角加速度参数
    {110, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {6.00, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {7.00, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
};

int FlashSector[PAGENUM] =
{
    1014, 1015, 1016, 1017, 1018, 1019, 1020, 1021, 1022, 1023,
};

void Beep_Init()
{
    gpio_init(BEEP_PIN,GPO,0,GPIO_PIN_CONFIG);
}
void Beep_On()
{
    gpio_set(BEEP_PIN,1);
}
void Beep_Off()
{
    gpio_set(BEEP_PIN,0);
}

//void Led_Init()
//{
//    LED_e led = LED_MAX;
//    while(led--)
//    {
//        gpio_init(LED_PTxn[led], GPO, 0,GPIO_PIN_CONFIG);
//    }
//}

//void Led_Run()
//{
//    static int led_timer=0;
//    led_timer++;
//    static LED_e led = LED1;
//    static int flag = 0;
//    if(led_timer == 10)
//    {
//        led_timer = 0;
//        gpio_set(LED_PTxn[LED1],0);
//        gpio_set(LED_PTxn[LED2],0);
//        gpio_set(LED_PTxn[LED3],0);
//        gpio_set(LED_PTxn[led],1);
//        led++;
//        if(led == LED_MAX)
//        {
//            led = LED1;
////            if(flag)
////            {
////                Beep_On();
////                flag=0;
////            }
////            else
////            {                
////                Beep_Off();
////                flag=1;
////            }
//        }
//            
//    }
//}
/**********************拨码功能区*************************/
void DialInit()
{
    DIAL_e dial = DIAL_MAX;
    while(dial--)
    {
        gpio_init(DIAL_PTxn[dial], GPI, 1,GPIO_PIN_CONFIG);
    }
}

uint8  GetDial()
{
    uint8 Value = 0;
    DIAL_e dial = DIAL_MAX;
    while(dial--)
    {
        if(gpio_get(DIAL_PTxn[dial]) == 0) {
            Value |= 1 << dial;
        }
    }
    return Value;
}

/**********************按键功能区*************************/
void MyKeyInit()
{
    MYKEY_e myKey = MYKEY_MAX;
    while(myKey--)
    {
        gpio_init(MYKEY_PTxn[myKey], GPI, 1,GPIO_PIN_CONFIG);
    }
}

MYKEY_STATE_e GetMyKey()
{
    MYKEY_STATE_e keyState = ALLFREE;
    if((gpio_get(MYKEY_PTxn[MYKEY_L]) == 0)||
            (gpio_get(MYKEY_PTxn[MYKEY_R]) == 0)||
            (gpio_get(MYKEY_PTxn[MYKEY_U]) == 0)||
            (gpio_get(MYKEY_PTxn[MYKEY_D]) == 0)||
            (gpio_get(MYKEY_PTxn[MYKEY_M]) == 0))
    {
        if(gpio_get(MYKEY_PTxn[MYKEY_L]) == 0)
            keyState = LPRESS;
        if(gpio_get(MYKEY_PTxn[MYKEY_R]) == 0)
            keyState = RPRESS;
        if(gpio_get(MYKEY_PTxn[MYKEY_U]) == 0)
            keyState = UPRESS;
        if(gpio_get(MYKEY_PTxn[MYKEY_D]) == 0)
            keyState = DPRESS;
        if(gpio_get(MYKEY_PTxn[MYKEY_M]) == 0)
            keyState = MPRESS;
    }
    else   keyState = ALLFREE;
    return keyState;
}






MYKEY_STATE_e keyrun = 0;

void test_key()
{
		static int ts=1;
		keyrun = GetMyKey();
		switch(keyrun)
			{
				case MPRESS:
						if(ts==1)
							{
								get_A4loc();  //开启主摄像头a4识别
								ts=0;
							}
						else if(ts==0)
						{
							  yidian();
							for(i=1;i<flag_lastcoo;i++)              //跑整个搬运流程
							{  
								step=10*i;			
								banyun_ljguihua();
								
								liucheng(coo_xarray[best_i],coo_yarray[best_i]);	//最后是要在搬运最终点处运行banyun_ljguihua()函数以确定下个目标点，因为未知图片被搬何处
							}
						
//								for(i=1;i<=flag_lastcoo;i++)              //跑整个无搬运流程
//								{  
//									step=10*i;	
//									if(i != flag_lastcoo)	liucheng_withoutpack(coo_xarray[city.BestRooting[i]],coo_yarray[city.BestRooting[i]]);	
//									else liucheng_banyun(coo_xarray[city.BestRooting[i]],coo_yarray[city.BestRooting[i]]);
//								}
									rukujiaozheng(); 
						}
						break;
				case LPRESS:
						if(ts==1)					//********************************************纠正测试
						{
//							systick_delay_ms(1000);
							uart_putchar(USART_1,'a');   //开始副纠正摄像头
							ts=0;
						}	
						get_information_1();
				
//							canshu();  
						break;
				case RPRESS:
					
							
							if(ts==1)					//********************************************纠正测试
						{
//							systick_delay_ms(1000);
							uart_putchar(USART_5,'l');   //开始主纠正摄像头黄线纠正
							ts=0;
						}	
						get_information();
				
//						Motor_Quickstop();
				
//						if(ts==1)
//						{
//							get_A4loc();  //开启主摄像头a4识别
//							ts=0;
//						}
//						else if(ts==0)
//						{
//							for(i=1;i<flag_lastcoo;i++)              //跑整个无搬运流程
//							{  
////								lcd_showint8(0,6,coo_xarray[city.BestRooting[i]]);
////								lcd_showint8(0,7,coo_yarray[city.BestRooting[i]]);
//								step=10*i;			
//								liucheng_withoutpack(coo_xarray[city.BestRooting[i]],coo_yarray[city.BestRooting[i]]);	
//							}
//							ruku();
//						}	
						break;
				case UPRESS:
						if(ts==1)					//********************************************纠正测试
						{
//							systick_delay_ms(1000);
							uart_putchar(USART_5,'a');   //开始主纠正摄像头
							stuck_i=1;
							ts=0;
						}	
						get_information();
//						motor_step=1;
						break;
				case DPRESS:
						if(ts==0)					//********************************************纠正测试
						{
							uart_putchar(USART_5,'b');   //开始主摄像头识别
							ts=1;
						}	
						get_result();
//						motor_step=0;
						break;
				case ALLFREE:
						break;
			}
}	











void KeyScan(int Period)
{
    DisableGlobalIRQ();
    if(scanPeriod == Period)
    {
        keyValue = GetMyKey();
        //检测是否长按模式切换
        if((keyValue != ALLFREE) && (keyValue == keyValueLast))
        {
            if(++keySameTimes == Period)
            {
                if(scanMode != 4)
                    scanMode++;
                keySameTimes = 0;
            }
        }
        else
        {
            scanMode = 0;
            keySameTimes = 0;
        }
        //按键动作
        if(keyValue != ALLFREE)
        {
            
            if(keyValue == MPRESS)
            {
                lockValue = (lockValue == 0 ? 1 : 0);
            }
            if(keyValue == UPRESS)
            {
                if(--lineValue == -1)
                {
                    lineValue += LINENUM;
                }
            }
            if(keyValue == DPRESS)
            {
                if(++lineValue ==  LINENUM)
                {
                    lineValue -= LINENUM;
                }
            }
            if(lockValue == 1 && pageValue < 8)
            {
                if(pageValue <= 2)//前3页显示int参数
                {
                    if(iValue[pageValue][lineValue] != 0)
                    {
                        if(keyValue == LPRESS)
                        {
                            (*(iValue[pageValue][lineValue])) -=  pow(10,scanMode/2);
                            iValuable[pageValue][lineValue] = (*(iValue[pageValue][lineValue]));
                            flash_erase_sector(FlashSector[pageValue]);
                            flash_page_program(FlashSector[pageValue],0,&iValuable[pageValue][0],10);
                        }
                        if(keyValue == RPRESS)
                        {
                            (*(iValue[pageValue][lineValue])) +=  pow(10,scanMode/2);
                            iValuable[pageValue][lineValue] = (*(iValue[pageValue][lineValue]));
                            flash_erase_sector(FlashSector[pageValue]);
                            flash_page_program(FlashSector[pageValue],0,&iValuable[pageValue][0],10);
                        }
                    }
                }
                else//后面为float参数
                {
                    if(fValue[pageValue][lineValue] != 0)
                    {
                        if(keyValue == LPRESS)
                        {
                            //以前的学长用的是将浮点数乘100转为int类型存入，取出后除以100（保留两位小数），但偶有出现最后一位小数变动的情况，估计是跟浮点类型在单片机内部存储方式有关，所以我直接存浮点数，虽然第一次存入数据会有最后一位数的波动，后期还待检验
                            (*(fValue[pageValue][lineValue])) -= 1 * pow(10, scanMode/2);
                            fValuable[pageValue][lineValue] = (*(fValue[pageValue][lineValue]));
                            iValuable[pageValue][lineValue] = float_conversion_uint32(fValuable[pageValue][lineValue]);
                            flash_erase_sector(FlashSector[pageValue]);
                            flash_page_program(FlashSector[pageValue],0,&iValuable[pageValue][0],10);
                        }
                        if(keyValue == RPRESS)
                        {
                            (*(fValue[pageValue][lineValue])) += 1 * pow(10, scanMode/2);
                            fValuable[pageValue][lineValue] = (*(fValue[pageValue][lineValue]));
                            iValuable[pageValue][lineValue] = float_conversion_uint32(fValuable[pageValue][lineValue]);
                            flash_erase_sector(FlashSector[pageValue]);
                            flash_page_program(FlashSector[pageValue],0,&iValuable[pageValue][0],10);
                        }
                    }
                }
            }
            else
            {
                if(keyValue == LPRESS)
								{
										if(pageValue <= 0)
										{
												pageValue = 11 ;
										}
										else pageValue--;
								}
								if(keyValue == RPRESS)
								{
										if(pageValue >= 11 )
										{
												pageValue = 0;
										}
										else pageValue++;
								}
                if(lockValue == 1)
                {
                    lockValue = 0;

                }

            }
        }
        
        scanPeriod = 0;
        keyValueLast = keyValue;
    }
    EnableGlobalIRQ(0);
}

/**********************UI功能区*************************/
void PageUI(int mode)//mode为0显示int参数页面，1为float参数页面
{
    int pageTurn = 7 * (lineValue / 7);
    if(lockValue == 1)
        lcd_showstr(0, 0, "PAGE#");
    else
        lcd_showstr(0, 0, "PAGE ");
    lcd_showint32(40, 0, pageValue,2);

    for(int line = 0; line < 7; line++)
    {
        if((pageTurn + line) == LINENUM)
        {
            break;
        }
        if(mode == 0 )
        {
            if(line == lineValue - pageTurn)
            {
                if(iValue[pageValue][lineValue] != 0)
                {
                    lcd_showstr(0, line + 1, "-");
                    lcd_showstr(10, line + 1, valueName[pageValue][lineValue]);
                    lcd_showint32(90, line + 1, *iValue[pageValue][lineValue], 5);
                }
            }
            else
            {
                if(iValue[pageValue][line + pageTurn] != 0)
                {
                    lcd_showstr(10, line + 1, valueName[pageValue][line + pageTurn]);
                    lcd_showint32(90, line +  1, *iValue[pageValue][line + pageTurn], 5);
                }
            }
        }
        else if(mode == 1)
        {
            if(line == lineValue - pageTurn)
            {
                if(fValue[pageValue][lineValue] != 0)
                {
                    lcd_showstr(0, line + 1, "-");
                    lcd_showstr(10, line + 1, valueName[pageValue][lineValue]);
                    lcd_showfloat(80, line + 1, *fValue[pageValue][lineValue],5, 2);
                }
            }
            else
            {
                if(fValue[pageValue][line + pageTurn] != 0)
                {
                    lcd_showstr(10, line  + 1, valueName[pageValue][line + pageTurn]);
                    lcd_showfloat(80, line  + 1,*fValue[pageValue][line + pageTurn],5, 2);
                }
            }
        }
    }
}

//void gray_chart_show()
//{
//    lcd_clear(WHITE);
//    for(int i = 0; i < 255; i += 2)
//    {
//        int num = 127 - (HistoGram[i] + HistoGram[i+1]) / 4 * 5000;
//        if (num > 127) num = 127;
//        if (num < 0) num = 0;
//        for(int j = 127; j >=num ; j--)
//            lcd_drawpoint(i / 2 + 15, j, BLACK);
//        if(i == myCam.image_threshold || i + 1 == myCam.image_threshold)
//        {
//            for(int k = 0; k < 128; k ++)
//            {
//                lcd_drawpoint(i / 2 + 15, k, RED);
//                //lcd_drawpoint(myCam.image_threshold_min / 2 + 20, i, GREEN);
//            }
//        }

//    }

//    lcd_showuint16(0,7,myCam.image_threshold);

//}
extern uint8 uart_str[4];
extern int Zebracrossing_times;
void DebugUI()
{
//    uint8 dial_value;
//    dial_value=GetDial();
//    if(((dial_value>>3) & 0x01) ==1) myCam.openart_dis_en=1;
//    else myCam.openart_dis_en=0;
    scanPeriod++;
    switch(scanMode)
    {
    case 0:
        KeyScan(1);
        break;
    case 1:
        KeyScan(4);
        break;
    case 2:
        KeyScan(6);
        break;
    case 3:
        KeyScan(10);
        break;
    case 4:
        KeyScan(12);
        break;
    default:
        break;
    }

    if((pageValue != pageValueLast)||(lineValueLast != lineValue)||(lockValue != lockValueLast) )
    {
        lcd_clear(WHITE); //清屏
    }

//    static int flag=1;
//    static int start_timer=0;
//            if(start_timer>0&&flag==0)start_timer--;
//            if(start_timer==0&&flag==0)
//            {
//                carStatus = CAR_NORMAL;
//                flag = 1;
//            }
//    if(pageValue > 8 && keyValue == MPRESS && keyValueLast == MPRESS)
//    {
//        flag=0;
//        start_timer=100;
//        if(flag == 1)
//        {
//            //systick_delay_ms(1000);
//            start_timer=100;
//        }

//    }
    if(1)
    {
        switch(pageValue)
        {
        case 0:                 //可改flash int类型参数
            PageUI(0);
            break;
        case 1:                 //可改flash int类型参数
            PageUI(0);
            break;
        case 2:                 //可改flash int类型参数
            PageUI(0);
            break;
        case 3:                 //可改flash float类型参数
            PageUI(1);
            break;
        case 4:                 //可改flash float类型参数
            PageUI(1);
            break;
        case 5:                 //可改flash float类型参数
            PageUI(1);
            break;
        case 6:                 //可改flash float类型参数
            PageUI(1);
            break;
        case 7:                 //可改flash float类型参数
            //PageUI(1);
        {
            lcd_showstr(0,0,"test1:");
            lcd_showint16(90,0,test1);
            lcd_showstr(0,1,"test2:");
            lcd_showint16(90,1,test2);
            lcd_showstr(0,2,"test3:");
            lcd_showint16(90,2,test3);
            lcd_showstr(0,3,"test4:");
            lcd_showint16(90,3,test4);
            lcd_showstr(0,4,"test5:");
            lcd_showint16(90,4,test5);
            lcd_showstr(0,5,"test6:");
            lcd_showint16(90,5,test6);
            lcd_showstr(0,6,"test7:");
						lcd_showint16(90,6,test7);
        }
            break;
        case 8:
        {
//            lcd_showstr(0,0,"gyro_x:");//横滚角速度
//            lcd_showint16(50,0,icm_gyro_x);
//            lcd_showstr(0,1,"gyro_y:");//俯仰角速度
//            lcd_showint16(50,1,icm_gyro_y);
//            lcd_showstr(0,2,"gyro_z:");//偏航角速度
//            lcd_showint16(50,2,icm_gyro_z);
//            lcd_showstr(0,3,"acc_x:");//前向加速度
//            lcd_showint16(50,3,icm_acc_x);
//            lcd_showstr(0,4,"acc_y:");//横向加速度
//            lcd_showint16(50,4,icm_acc_y);
//            lcd_showstr(0,5,"acc_z:");//纵向加速度
//            lcd_showint16(50,5,icm_acc_z);
            lcd_showstr(0,0,"pitch:");//横滚角速度
//            lcd_showint16(90,0,myCar.pitch);
            lcd_showstr(0,1,"roll:");//俯仰角速度
//            lcd_showint16(90,1,myCar.roll);
            lcd_showstr(0,2,"yaw:");//偏航角速度
//            lcd_showint16(90,2,myCar.yaw);
            lcd_showstr(0,3,"pitch_rate:");//前向加速度
//            lcd_showint16(90,3,myCar.pitch_rate);
            lcd_showstr(0,4,"roll_rate:");//横向加速度
//            lcd_showint16(90,4,myCar.roll_rate);
            lcd_showstr(0,5,"yaw_rate:");//纵向加速度
//            lcd_showint16(90,5,myCar.yaw_rate);
//            lcd_showint16(0,6,myCar.pitch_park);
        }
            break;
        case 9:
						{
								lcd_showstr(0,0,"test1:");
								lcd_showint16(90,0,test1);
								lcd_showstr(0,1,"test2:");
								lcd_showint16(90,1,test2);
								lcd_showstr(0,2,"test3:");
								lcd_showint16(90,2,test3);
						
						}
//            if(mt9v03x_csi_finish_flag == 1)//一帧图像刷新一次，参数优先显示,防止卡屏
//            {
//                mt9v03x_csi_finish_flag=0;
//                gray_chart_show();
//            }
            break;
        case 10:
					{
//            if(mt9v03x_csi_finish_flag == 1)//一帧图像刷新一次，参数优先显示,防止卡屏
//            {
//                mt9v03x_csi_finish_flag=0;
//                lcd_displayimage032(image_cache[0],MT9V03X_CSI_W,MT9V03X_CSI_H);
//                Black_show();  
                lcd_showstr(0,6,"Error:");
//                lcd_showint16(50,6,(int16)(60-g_centre_line));
//                lcd_showint16(55,7,myCar.debug_time);
//                lcd_showint16(0,4,myCam.zebra_start_line);
//                lcd_showint16(50,4,myCam.zebra_end_line);
//                lcd_showint16(100,4,myCam.fork_flag);
//                lcd_showint16(0,4,Zebracrossing_times);
//                lcd_showint16(50,4,myCar.debug_flag[2]);
                //lcd_showint16(50,4,myCar.debug_flag[1]);
//                lcd_showint16(50,4,myCam.openart_dis_en);//myCam.openart_dis_en);
//                lcd_showint16(0,4,uart_str[1]);
                
            }
            break;
        case 11:                 //float类型参数展示
						{
//            if(mt9v03x_csi_finish_flag == 1 &&(dial_value&0x01==1))//一帧图像刷新一次，参数优先显示,防止卡屏
//            {
//                mt9v03x_csi_finish_flag=0;
//                lcd_displayimage032(mt9v03x_csi_image[0],MT9V03X_CSI_W,MT9V03X_CSI_H);
//                Black_show();
                //lcd_showint16(100,0,myCam.fork_flag);
//                lcd_showint16(50,5,myCam.Zebracrossing_flag);
//                lcd_showint16(100,5,myCar.tags_flag);
                lcd_showstr(0,7,"g_centre_line-60");
//                lcd_showint16(50,6,myCar.debug_time);
//                lcd_showint16(0,6,g_SpeedGetLeft);
//                lcd_showint16(100,6,g_SpeedGetRight);
//                lcd_showint16(0,7,g_SpeedSetLeft);
//                lcd_showint16(100,7,g_SpeedSetRight);
//                lcd_showint16(0,4,myCar.ad_left);
//                lcd_showint16(50,4,myCar.ad_middle);
//                lcd_showint16(100,4,myCar.ad_right);
                //lcd_showstr(0,5,uart_str);
               
            }
            break;


        default:
            break;
        }
    }


       


    lineValueLast = lineValue;
    pageValueLast = pageValue;
    lockValueLast = lockValue;
    
}
