#ifndef __LJ_GUIHUA_H
#define __LJ_GUIHUA_H

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "math.h"
#include "time.h"
#include <stdbool.h>

#define CITY_NUM 30    //城市编号是0~CITY_NUM-1
#define POPSIZE 300
#define MAXVALUE 45		 //路径越短越好
#define N 3000//需要根据实际求得的路径值修正


typedef struct CityPosition
{
	int x;
	int y;
}CityPosition;


typedef struct{
	int colony[POPSIZE][CITY_NUM+1];//城市种群,默认出发城市编号为0，则城市编号的最后一个城市还应该为0
	double fitness[POPSIZE];// 路径适应值
	
	double Distance[POPSIZE];//路径实际长度
	int BestRooting[CITY_NUM+1];//最优城市路径序列
	double BestFitness;//最优路径适应值
	double BestValue;//最优路径长度
}TSP;




extern int Hash[CITY_NUM+1];
extern double CityDistance[CITY_NUM][CITY_NUM];
extern TSP city;
extern int flag_lastcoo;




void CalculatDist();
void copy(int a[],int b[]);
bool check(int pop,int num,int k);
void InitColony();
void CalFitness();
void Select();
void Cross(double pc);
double GetFittness(int a[CITY_NUM+1]);
void Mutation(double pm);
void OutPut();

#endif

