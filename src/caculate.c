#include <math.h>
#include <stdio.h>
#include "move.h"
#include "caculate.h"

#define PI 3.14159265358979323846 //圆周率

double squart(double num)
{
  return num*num;
}


/* 用坐标计算arm2和AB线的打开角度 */
double calc_arm2_AB_rad(double point_x,double point_y)
{
  double arm2_AB_rad = 0;
  arm2_AB_rad = acos(( squart(point_x- A_PT_X) + squart(point_y- A_PT_Y) + squart(B_PT_X-A_PT_X) + squart(B_PT_Y-A_PT_Y) - squart(point_x- B_PT_X) - squart(point_y- B_PT_Y) ) / (  2*sqrt((squart(point_x- A_PT_X) + squart(point_y- A_PT_Y))*(squart(B_PT_X-A_PT_X) + squart(B_PT_Y-A_PT_Y))))  ) ;
  printf("arm2_AB_rad %f \n",arm2_AB_rad);
  return arm2_AB_rad*180/PI;
}


//计算二维面目标点和B点距离
double calc_target_B_distance(double point_x,double point_y,double pointB_x,double pointB_y)
{
  return sqrt(squart(pointB_x-point_x) + squart(pointB_y-point_y));
}


