#include "Uart_data.h"
#include "headfile.h"


int	iii=1,xxx=0;

uint8_t uart1_jz_flag=0,uart_jz_flag=0;

uint8 example_rx_buffer;     //平摄像头串口
lpuart_transfer_t   example_receivexfer;
lpuart_handle_t     example_g_lpuartHandle;


uint8 example_rx_buffer1;    //斜摄像头串口
lpuart_transfer_t   example_receivexfer1;
lpuart_handle_t     example_g_lpuartHandle1;


uint8 example_rx_buffer6;    //上位机串口6
lpuart_transfer_t   example_receivexfer6;
lpuart_handle_t     example_g_lpuartHandle6;


int tuxiang=2;
extern int flag_lastcoo;

char uart_data[16],uart_data6[30],uart_data1[12],coo_i=1,coo_x,coo_y;
int uart_data_i,uart_data_i6,uart_data_i1;


void UartData_init()
{
		  
		//初始化串口5
    uart_init (USART_5, 115200,UART5_TX_C28,UART5_RX_C29);	
    NVIC_SetPriority(LPUART8_IRQn,5);         //设置串口中断优先级 范围0-15 越小优先级越高
    uart_rx_irq(USART_5,1);
		
    
    //配置串口接收的缓冲区及缓冲区长度
    example_receivexfer.dataSize = 1;
    example_receivexfer.data = &example_rx_buffer;
    
    //设置中断函数及其参数
    uart_set_handle(USART_5, &example_g_lpuartHandle, example_uart_callback, NULL, 0, example_receivexfer.data,1);
	
	
  	//初始化串口1
    uart_init (USART_1, 115200,UART1_TX_B12,UART1_RX_B13);	
    NVIC_SetPriority(LPUART8_IRQn,5);         //设置串口中断优先级 范围0-15 越小优先级越高
    uart_rx_irq(USART_1,1);
		
    
    //配置串口接收的缓冲区及缓冲区长度
    example_receivexfer1.dataSize = 1;
    example_receivexfer1.data = &example_rx_buffer1;
    
    //设置中断函数及其参数
    uart_set_handle(USART_1, &example_g_lpuartHandle1, example_uart_callback1, NULL, 0, example_receivexfer1.data,1);


		//初始化串口   波特率为115200 TX为D16 RX为D17//上位机串口6
    uart_init (USART_6, 115200,UART6_TX_B2,UART6_RX_B3);	
    NVIC_SetPriority(LPUART8_IRQn,5);         //设置串口中断优先级 范围0-15 越小优先级越高
    uart_rx_irq(USART_6,1);
		
    
    //配置串口接收的缓冲区及缓冲区长度
    example_receivexfer6.dataSize = 1;
    example_receivexfer6.data = &example_rx_buffer6;
    
    //设置中断函数及其参数
    uart_set_handle(USART_6, &example_g_lpuartHandle6, example_uart_callback6, NULL, 0, example_receivexfer6.data,1);
	
}


void example_uart_callback6(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)//上位机串口6
{
    if(kStatus_LPUART_RxIdle == status)
    {
        //数据已经被写入到了 之前设置的BUFF中
        //本例程使用的BUFF为 example_rx_buffer
        uart_data6[uart_data_i6] = example_rx_buffer6;//将数据取出				
    }
		uart_data_i6++;
		if(uart_data_i6>29) uart_data_i6 = 0;
    handle->rxDataSize = example_receivexfer6.dataSize;  //还原缓冲区长度
    handle->rxData = example_receivexfer6.data;          //还原缓冲区地址		
}


void example_uart_callback1(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData) 		//串口1接收中断函数
{
    if(kStatus_LPUART_RxIdle == status)
    {
        //数据已经被写入到了 之前设置的BUFF中
        //本例程使用的BUFF为 example_rx_buffer
        uart_data1[uart_data_i1] = example_rx_buffer1;//将数据取出				
    }
		uart_data_i1=uart_data_i1+1;
		if(uart_data_i1>10||example_rx_buffer1=='$') 
		{
		uart_data_i1 = 0;	
		uart1_jz_flag=1;
		}			
    handle->rxDataSize = example_receivexfer1.dataSize;  //还原缓冲区长度
    handle->rxData = example_receivexfer1.data;          //还原缓冲区地址		
}



void example_uart_callback(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)			//串口5接收中断函数
{
    if(kStatus_LPUART_RxIdle == status)
    {
        //数据已经被写入到了 之前设置的BUFF中
        //本例程使用的BUFF为 example_rx_buffer
        uart_data[uart_data_i] = example_rx_buffer;//将数据取出				
    }
		uart_data_i=uart_data_i+1;
		if(uart_data_i>14||example_rx_buffer=='$') 
		{	
			uart_data_i = 0;
			uart_jz_flag = 1;
		}
    handle->rxDataSize = example_receivexfer.dataSize;  //还原缓冲区长度
    handle->rxData = example_receivexfer.data;          //还原缓冲区地址		
}


int l_ro = 0;
void get_information()			//串口5纠正信息函数	  平摄像头		
{
	if(uart_data[0] == '#'&& uart_data[14] == '$')       
				{
					if(uart_data[1] == '+' && uart_data[6] == '+')
					{
						pose_x = (uart_data[2] - 0x30)*100+(uart_data[3] - 0x30)*10+(uart_data[4] - 0x30)*1;
						pose_y = (uart_data[7] - 0x30)*100+(uart_data[8] - 0x30)*10+(uart_data[9] - 0x30)*1;
//						l_ro = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						pose_a = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						if(pose_a>=45) pose_a = 90 - pose_a;
//						else pose_a = -1*pose_a;
					}	
					else if(uart_data[1] == '+' && uart_data[6] == '-')
					{
						pose_x = (uart_data[2] - 0x30)*100+(uart_data[3] - 0x30)*10+(uart_data[4] - 0x30)*1;
						pose_y = -1*((uart_data[7] - 0x30)*100+(uart_data[8] - 0x30)*10+(uart_data[9] - 0x30)*1);
//						l_ro = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						pose_a = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						if(pose_a>=45) pose_a = 90 - pose_a;
//						else pose_a = -1*pose_a;
					}	
					else if(uart_data[1] == '-' && uart_data[6] == '-')
					{
						pose_x = -1*((uart_data[2] - 0x30)*100+(uart_data[3] - 0x30)*10+(uart_data[4] - 0x30)*1);
						pose_y = -1*((uart_data[7] - 0x30)*100+(uart_data[8] - 0x30)*10+(uart_data[9] - 0x30)*1);
//						l_ro = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						pose_a = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						if(pose_a>=45) pose_a = 90 - pose_a;
//						else pose_a = -1*pose_a;
					}	
					else
					{
						pose_x = -1*((uart_data[2] - 0x30)*100+(uart_data[3] - 0x30)*10+(uart_data[4] - 0x30)*1);
						pose_y = (uart_data[7] - 0x30)*100+(uart_data[8] - 0x30)*10+(uart_data[9] - 0x30)*1;
//						l_ro = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						pose_a = (uart_data[11] - 0x30)*100+(uart_data[12] - 0x30)*10+(uart_data[13] - 0x30)*1;
//						if(pose_a>=45) pose_a = 90 - pose_a;
//						else pose_a = -1*pose_a;
					}	
//					lcd_showstr(0,1,uart_data);
//					uart_jz_flag=0;
//					memset(uart_data,'\0',sizeof(uart_data));
//					uart_data_i = 0;	
				}
}


void get_information_1()			//串口1纠正信息函数	  斜摄像头		
{
	if(uart_data1[0] == '#'&& uart_data1[10] == '$')       
		{
			if(uart_data1[1] == '+' && uart_data1[6] == '+')
			{
				pose_x = (uart_data1[2] - 0x30)*100+(uart_data1[3] - 0x30)*10+(uart_data1[4] - 0x30)*1;
				pose_y = (uart_data1[7] - 0x30)*100+(uart_data1[8] - 0x30)*10+(uart_data1[9] - 0x30)*1;
			}	
			else if(uart_data1[1] == '+' && uart_data1[6] == '-')
			{
				pose_x = (uart_data1[2] - 0x30)*100+(uart_data1[3] - 0x30)*10+(uart_data1[4] - 0x30)*1;
				pose_y = -1*((uart_data1[7] - 0x30)*100+(uart_data1[8] - 0x30)*10+(uart_data1[9] - 0x30)*1);
			}	
			else if(uart_data1[1] == '-' && uart_data1[6] == '-')
			{
				pose_x = -1*((uart_data1[2] - 0x30)*100+(uart_data1[3] - 0x30)*10+(uart_data1[4] - 0x30)*1);
				pose_y = -1*((uart_data1[7] - 0x30)*100+(uart_data1[8] - 0x30)*10+(uart_data1[9] - 0x30)*1);
			}	
			else
			{
				pose_x = -1*((uart_data1[2] - 0x30)*100+(uart_data1[3] - 0x30)*10+(uart_data1[4] - 0x30)*1);
				pose_y = (uart_data1[7] - 0x30)*100+(uart_data1[8] - 0x30)*10+(uart_data1[9] - 0x30)*1;
			}	
//					lcd_showint8(0,2,pose_x);
//					lcd_showint8(40,2,pose_y);
//			uart1_jz_flag=0;
//					memset(uart_data1,'\0',sizeof(uart_data1));
//					uart_data_i1 = 0;	
		}
}



//unsigned char label_num=0,big_num=0;

//void get_result()			//串口5用,接收识别信息
// {
//		lcd_showstr(0,6,uart_data);
//		
//		switch(uart_data[0])
//    {
//			case '3':
//					tuxiang=1;
//					big_num=3;
//					break;
//			case '2':
//					tuxiang=2;
//					big_num=2;
//					break;
//			case '1':
//					tuxiang=3;
//					big_num=1;
//					break;
//			default:
//					tuxiang=2;
//					big_num=0;
//					break;
//    }
//	 
//		label_num = (uart_data[2] - 0x30)*10 + (uart_data[3] - 0x30);
//		
// }



unsigned char label_num=0,big_num=0;

void get_result()			//串口5用,接收识别信息
 {
	 uint8 get_i=1;
	 while(get_i)
	 { 
			lcd_showstr(0,7,uart_data);
			
			 if(uart_data[1]=='#'&&uart_data[4]=='$')
			 {
					 switch(uart_data[0])
					{
						case '3':
								tuxiang=transport;
								big_num=3;
								break;
						case '2':
								tuxiang=fruit;
								big_num=2;
								break;
						case '1':
								tuxiang=animal;
								big_num=1;
								break;
						default:
								tuxiang=transport;
								big_num=0;
								break;
					}
				 
					label_num = (uart_data[2] - 0x30)*10 + (uart_data[3] - 0x30);
					get_i=0;
			}
	//		memset(uart_data,'\0',sizeof(uart_data));
	//		uart_data_i = 0;
	}
 }

 
 

uint8 msg[18] = {0};
//  @brief      智能视觉组数据转发模块 发送函数
void send_msg(UARTN_enum uartn, uint16 second, uint16 msecond)
{
    //时间信息
    msg[0] = second/100 + '0';
    msg[1] = second%100/10 + '0';
    msg[2] = second%10 + '0';
    msg[3] = '.';
    msg[4] = msecond/100 + '0';
    msg[5] = msecond%100/10 + '0';
    msg[6] = msecond%10 + '0';
    
    //坐标X信息
    msg[7] = ' ';
    msg[8] = coord_x_integral/10 + '0';
    msg[9] = (int)coord_x_integral%10 + '0';
    
    //坐标Y信息
    msg[10] = ' ';
    msg[11] = coord_y_integral/10 + '0';
    msg[12] = (int)coord_y_integral%10 + '0';
    
    //类别 大类信息
    msg[13] = ' ';
    msg[14] = big_num + '0';
    
    //类别 小类信息
    msg[15] = ' ';
    msg[16] = (uint8)label_num%6 + '0';
    
    msg[17] = '\n';
    uart_putbuff(uartn, msg, 18);
}






// void get_result()			//串口5用
// {
//		lcd_showstr(0,6,uart_data);
//	 if(uart_data[0]=='t'&&uart_data[1]=='r'&&uart_data[2]=='a')
//	 {
//			tuxiang=1;
//	 }
//	 else if(uart_data[0]=='f'&&uart_data[1]=='r'&&uart_data[2]=='u')
//	 {
//			tuxiang=2;
//	 }
//	 else if(uart_data[0]=='a'&&uart_data[1]=='n'&&uart_data[2]=='i')
//	 {
//			tuxiang=3;
//	 }
//	 else tuxiang=2;
////		memset(uart_data,'\0',sizeof(uart_data));
////			uart_data_i = 0;
// }


void get_information_loc()		//接收坐标信息
{
	if(uart_data[0] == '#'&& uart_data[7] == '$')
		{		
			
			coo_x = (uart_data[1] - 0x30)*10+(uart_data[2] - 0x30)*1;
			coo_y = (uart_data[4] - 0x30)*10+(uart_data[5] - 0x30)*1;	
			coo_xarray[coo_i] = coo_x;
			coo_yarray[coo_i] = coo_y;
			coo_i = coo_i+1;
			lcd_showint8(0,2,coo_i-1);				
			lcd_showint8(0,3,coo_xarray[coo_i-1]);
			lcd_showint8(0,4,coo_yarray[coo_i-1]);
			memset(uart_data,'\0',sizeof(uart_data));
			uart_data_i = 0;
		}
			//lcd_showstr(2,2,uart_data3);	
}


void lj_run()			//最佳路径规划
{
	double pcross,pmutation;//交叉概率和变异概率
	int MaxEpoc = 150;//最大迭代次数
	int i; 
//	unsigned seed=(unsigned)time(0);
//	srand(seed);
	
	pcross=0.05; pmutation=0.85;
	CalculatDist();//求城市间两两之间的距离
	
	//	city=(PTSP)malloc(sizeof(TSP));
	InitColony();//生成初始种群
	
	CalFitness();//计算适应值,考虑应该在这里面把最优选出来
	
	for(i=0;i<MaxEpoc;i++)
	{
		//	OutPut(city);
		Select();//选择(复制)
		//	CalFitness(city);//计算适应值
		//	OutPut(city);
		Cross(pcross);//交叉
		Mutation(pmutation);//变异
		CalFitness();//计算适应值	
	}
	//OutPut();//输出
}



void draw_line(unsigned int x1,unsigned int y1,unsigned int x2,unsigned int y2, unsigned char color)
{
		unsigned int i1,j1,k1,l1;
		int n1=0;
		unsigned char temp=0;
		if(y2<y1)
				{i1=x1;
				l1=y1;
				x1=x2;
				y1=y2;
				x2=i1;
				y2=l1;}
		k1=y2-y1;
		if (k1==0)
				{if (x1>x2)
						{i1=x1;
						x1=x2;
						x2=i1;}
				 for ( i1=x1;i1<=x2;i1++ )
						lcd_drawpoint(i1,y1,color);
				 }
		else
				 {if(x2>=x1)
						 {temp=1;
						 j1=x2-x1;}
					else
						 j1=x1-x2;
					i1=x1;
					l1=y1;
					lcd_drawpoint(i1,l1,color);
					if(temp&&(k1<=j1))
							while(i1!=x2)
									{if(n1<0)
											{i1=i1+1;
											n1=n1+(y2-l1);}
									 else
											{i1=i1+1;
											l1=l1+1;
											n1=n1+(y2-l1)-(x2-i1);}
									 lcd_drawpoint(i1,l1,color);}
					else if(temp&&(k1>j1))
							while(l1!=y2)
									{j1=x2-i1;
									k1=y2-l1;
									if(n1<0)
											{i1=i1+1;
											l1=l1+1;
											n1=n1+k1-j1;}
									else
											{l1=l1+1;
											n1=n1-j1;}
									lcd_drawpoint(i1,l1,color);}
					else if(!temp&&(k1<=j1))
							while(i1!=x2)
									{j1=i1-x2;
									k1=y2-l1;
									if(n1<0)
											{i1=i1-1;
											n1=n1+k1;}
									else
											{i1=i1-1;
											l1=l1+1;
											n1=n1+k1-j1;}
									lcd_drawpoint(i1,l1,color);}
					else if(!temp &&(k1>j1))
							while(l1!=y2)
									{j1=i1-x2;
									k1=y2-l1;
									if(n1<0)
											{i1=i1-1;
											l1=l1+1;
											n1=n1+k1-j1;}
									else
											{l1=l1+1;
											n1=n1-j1;}
											lcd_drawpoint(i1,l1,color);}
									 }
}





void get_A4loc()
{
	if(xxx==0)
		{
			uart_putchar(USART_5,'r');
			xxx = 1;
		}
		while(uart_data[0] != 'e')
		{
				get_information_loc();
		}
		if(uart_data[0] == 'e'&& uart_data[3] == 'd')			//因为重新识别A4需要重新启动硬件，故不需要软件置零。
		{
			memset(uart_data,'\0',sizeof(uart_data));
			uart_data_i = 0;
			uart_jz_flag = 0;
		}

		memset(uart_data,'\0',sizeof(uart_data));
		uart_jz_flag=0;
		lj_run();
	  for(int draw_i = 0;draw_i<flag_lastcoo;draw_i++)
			{
				if(draw_i>=flag_lastcoo)	draw_i=0;
				draw_line(3*coo_xarray[city.BestRooting[draw_i]],128-3*(coo_yarray[city.BestRooting[draw_i]]),3*coo_xarray[city.BestRooting[draw_i+1]],128-3*(coo_yarray[city.BestRooting[draw_i+1]]),BLACK);
			}
//		lcd_showint8(0,0,flag_lastcoo);   //flag_lastcoo数量是城市+1
}




uint8 get_uart_i=5;
void get_uart()
{
	static int ts=1;
	 switch(get_uart_i)
					{
						case 0:
								uart_putchar(USART_1,'b');  //停止副纠正摄像头
								uart1_jz_flag=0;
								pose_x = 0;
								pose_y = 0;
								memset(uart_data1,'\0',sizeof(uart_data1));
								get_uart_i=5;
								lcd_showint8(0,0,ts);
								ts++;
								break;
						case 1:
								uart_putchar(USART_5,'e');  //停止主摄像头
								uart_jz_flag=0;
								pose_x = 0;
								pose_y = 0;
								memset(uart_data,'\0',sizeof(uart_data));
								get_uart_i=5;
								lcd_showint8(0,0,ts);
								ts++;
								break;
						case 2:
								uart_putchar(USART_5,'a');   //开始主纠正摄像头
								get_uart_i=5;
								lcd_showint8(0,0,ts);
								ts++;
								break;
						case 3:
								uart_putchar(USART_1,'a');     //开始副纠正摄像头
								get_uart_i=5;
								lcd_showint8(0,0,ts);
								ts++;
								break;
						case 4:
								uart_putchar(USART_5,'b');  //停止主纠正摄像头纠正并开启识别
								get_uart_i=5;
								lcd_showint8(0,0,ts);
								ts++;
								break;
						
						default:
								break;
					}
}	





