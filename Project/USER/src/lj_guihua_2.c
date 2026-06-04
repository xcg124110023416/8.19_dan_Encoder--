// TSPGA.cpp : Defines the entry point for the console application.
//用遗传算法求解TSP问题的程序模板

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "math.h"
#include "time.h"
#include "lj_guihua.h"
#include <stdbool.h>



int Hash[CITY_NUM + 1];
double CityDistance[CITY_NUM][CITY_NUM];
TSP city;
int flag_lastcoo;
extern int coo_xarray[30],coo_yarray[30];



void CalculatDist()
{
	int i,j;
	int temp1,temp2;
	for(i=0;i<CITY_NUM;i++){
		for(j=0;j<=CITY_NUM;j++){					//最后一个城市还应该返回到出发节点
			if(coo_xarray[j]&&coo_xarray[i]&&coo_yarray[j]&&coo_yarray[i])
			{	
				temp1=coo_xarray[j]-coo_xarray[i];
				temp2=coo_yarray[j]-coo_yarray[i];
				CityDistance[i][j]=sqrt(temp1*temp1+temp2*temp2);
			}
			else
				break;
		}
	}
}
void copy(int a[], int b[]) {
	int i = 0;
	for (i = 0; i < CITY_NUM + 1; i++) {
		a[i] = b[i];
	}
}

bool check(int pop, int num, int k) {
	//用来检查新生成的节点是否在当前群体中，0号节点是默认出发节点和终止节点
	int i;
	for (i = 0; i <= num; i++) {
		if (k == city.colony[pop][i])
			return true;//新生成节点存在于已经生成的路径中
	}
	return false;//新生成节点没有存在于已经生成的路径中
}

void InitColony() {
	int i, j, r, k;
	for (i = 0; i < POPSIZE; i++) {
		city.colony[i][0] = 0;
		for(k=1;k<CITY_NUM;k++)
		{
			if(coo_xarray[k]==0 && coo_yarray[k]==0)
			{	
				city.colony[i][k]=0;
				if(flag_lastcoo==0)
				{	
					flag_lastcoo=k;
				}
			}		
		}
		city.colony[i][CITY_NUM] = 0;
		city.BestValue = MAXVALUE;
		city.BestFitness = 0; //适应值越大越好
	}

	for (i = 0; i < POPSIZE; i++) {
		for (j = 1; j < flag_lastcoo; j++) {
			r = rand() % (flag_lastcoo - 1) + 1; //产生1～CITY_NUM-1之间的随机数
			while (check(i, j, r)) {
				r = rand() % (flag_lastcoo - 1) + 1;
			}

			city.colony[i][j] = r;
		}
	}
	}

void CalFitness() {
	int i, j;
	int start, end;
	int Best = 0;
	for (i = 0; i < POPSIZE; i++) { //求适应值
		city.Distance[i] = 0;
		for (j = 1; j <= CITY_NUM; j++) {
			start = city.colony[i][j - 1];
			end = city.colony[i][j];
			city.Distance[i] = city.Distance[i] + CityDistance[start][end];
		}
		city.fitness[i] = pow(2, N / (city.Distance[i]));
		if (city.fitness[i] > city.fitness[Best])
			Best = i;
	}
	copy(city.BestRooting, city.colony[Best]);
	city.BestFitness = city.fitness[Best];
	city.BestValue = city.Distance[Best];


}


void Select() {
	//选择算子
	int TempColony[POPSIZE][CITY_NUM + 1];
	int i, s, t;
	double GaiLv[POPSIZE];
	int SelectP[POPSIZE + 1];

	//	int MAXN=1000000;//有待改进
	double sum = 0;
	for (i = 0; i < POPSIZE; i++) {
		sum += city.fitness[i];
	}
	//	avg=sum/POPSIZE;
	for (i = 0; i < POPSIZE; i++) {
		GaiLv[i] = city.fitness[i] / sum;
	}
	SelectP[0] = 0;
	for (i = 0; i < POPSIZE; i++) {
		SelectP[i + 1] = SelectP[i] + GaiLv[i] * RAND_MAX;
	}

	for (t = 0; t < POPSIZE; t++) {
		s = rand() % RAND_MAX; //有待改进
		for (i = 1; i < POPSIZE; i++) {
			if (SelectP[i] >= s)
				break;
		}


		copy(TempColony[t], city.colony[i - 1]);

	}

	for (i = 0; i < POPSIZE; i++) {
		copy(city.colony[i], TempColony[i]);
	}

}


void Cross(double pc) {
	//交叉概率是pc
	int i, j, t;
	int a;
	int Temp1[CITY_NUM + 1], Temp2[CITY_NUM + 1];
	for (i = 0; i < POPSIZE - 1; i++) {
		double s = ((double)(rand() % RAND_MAX)) / RAND_MAX;
		if (s < pc) {
			a = rand() % (flag_lastcoo - 4) + 1;
			
			memset(Hash, 0, sizeof(Hash));
			Temp1[0] = 0;				
			for(int k=1;k<CITY_NUM;k++)
			{
				if(coo_xarray[k]==0 && coo_yarray[k]==0)
				{
					Temp1[k] = 0;
				}		
			}
			for (j = 1; j < 5; j++) {
				Temp1[j] = city.colony[i + 1][a + j - 1];
				Hash[Temp1[j]] = 1;
			}
			for (t = 1; t < CITY_NUM; t++) {
				if (Hash[city.colony[i][t]] == 0) {
					Temp1[j++] = city.colony[i][t];
					Hash[city.colony[i][t]] = 1;
				}
			}


			
			memset(Hash, 0, sizeof(Hash));
			Temp2[0] = 0;				
			for(int m=1;m<CITY_NUM;m++)
			{
				if(coo_xarray[m]==0 && coo_yarray[m]==0)
				{
					Temp2[m] = 0;
				}		
			}
			for (j = 1; j < 5; j++) {
				Temp2[j] = city.colony[i][a + j - 1];
				Hash[Temp2[j]] = 1;
			}
			for (t = 1; t < CITY_NUM; t++) {
				if (Hash[city.colony[i + 1][t]] == 0) {
					Temp2[j++] = city.colony[i + 1][t];
					Hash[city.colony[i + 1][t]] = 1;
				}
			}

			copy(city.colony[i], Temp1);
			copy(city.colony[i + 1], Temp2);
		}
	}

}
double GetFittness(int a[CITY_NUM + 1]) {
	int i, start, end;
	double Distance = 0;
	for (i = 0; i < CITY_NUM; i++) {
		start = a[i];
		end = a[i + 1];
		Distance += CityDistance[start][end];
	}
	return N / Distance;
}
void Mutation(double pm) {
	//变异概率是pm
	int i;
	int Temp[CITY_NUM + 1];
	for (i = 0; i < POPSIZE; i++) {
		double s = ((double)(rand() % RAND_MAX)) / RAND_MAX;
		if (s < pm) {
			int a, b, t;
			a = (rand() % (flag_lastcoo - 1)) + 1;
			b = (rand() % (flag_lastcoo - 1)) + 1;
			copy(Temp, city.colony[i]);
			t = Temp[a];
			Temp[a] = Temp[b];
			Temp[b] = t;
			if (GetFittness(Temp) < GetFittness(city.colony[i])) {
				a = (rand() % (flag_lastcoo - 1)) + 1;
				b = (rand() % (flag_lastcoo - 1)) + 1;
				copy(Temp, city.colony[i]);
				t = Temp[a];
				Temp[a] = Temp[b];
				Temp[b] = t;
			}
			copy(city.colony[i], Temp);
		}
	}
}

void OutPut() {
	int i;

	//	printf("The population is:\n");
	//	for(i=0;i<POPSIZE;i++)
	//	{
	//		for(j=0;j<=CITY_NUM;j++)
	//		{
	//			printf("%5d",city.colony[i][j]);
	//		}
	//		printf("    %f\n",city.Distance[i]);
	//	}


	printf("The best rooting is:\n");
	for (i = 0; i <= CITY_NUM; i++)
		printf("%5d", city.BestRooting[i]);

	printf("\nIt's cost value is %f\n", (city.BestValue));

	printf("\n\n\n\n");


	for (int t = 0; t < CITY_NUM; t++) {
		printf("x = %d,y = %d\n", coo_xarray[city.BestRooting[t]], coo_yarray[city.BestRooting[t]]);
	}
}


//int main()
//{
//	TSP city;
//	double pcross,pmutation;//交叉概率和变异概率
//	int MaxEpoc = 600;//最大迭代次数
//	int i;
//	//	unsigned seed=(unsigned)time(0);
//	//	srand(seed);
//
//
//	pcross=0.5; pmutation=0.1;
//	CalculatDist();//求城市间两两之间的距离
//
//
//	//	city=(PTSP)malloc(sizeof(TSP));
//	InitColony(city);//生成初始种群
//
//	CalFitness(city);//计算适应值,考虑应该在这里面把最优选出来
//
//	for(i=0;i<MaxEpoc;i++)
//	{
//		//	OutPut(city);
//		Select(city);//选择(复制)
//		//	CalFitness(city);//计算适应值
//		//	OutPut(city);
//		Cross(city,pcross);//交叉
//		Mutation(city,pmutation);//变异
//		CalFitness(city);//计算适应值
//
//	}
//
//	OutPut(city);//输出
//
//	return 0;
//}