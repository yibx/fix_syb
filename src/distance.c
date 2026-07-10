#include <stdio.h>
#include <math.h>
#include "distance.h"
#include "move.h"
#include "caculate.h"

#define EARTH_RADIUS 6378.137//地球半径
#define PI 3.14159265358979323846 //圆周率

//角度转化为弧度
static double tran_to_rad(double d)
{
  return d * PI / 180.0;
}


double get_distance_2d(double lon1, double lat1, double lon2, double lat2)
{ 
  printf("get_distance %f,%f,%f,%f\n",lon1,lat1,lon2,lat2);
  double radLat1 = tran_to_rad(lat1);
  double radLat2 = tran_to_rad(lat2);
  double a = radLat1 - radLat2;
  double b = tran_to_rad(lon1) - tran_to_rad(lon2);
  
  double s = 2 * asin(sqrt(pow(sin(a/2),2) +
  cos(radLat1)*cos(radLat2)*pow(sin(b/2),2)));
  s = s * EARTH_RADIUS * 1000;
  //s = llroundl(s*10000) / 10000.0; //可能影响精度，注销掉


  return s;
}

/* 用GPS计算arm2和AB线的打开角度 */
double GPS_calc_arm2_AB_angle(double lon,double lat)
{
  double arm2_AB_angle = 0;
  double b = get_distance_2d(lon,lat,A_PT_LON,A_PT_LAT);
  double c = A_B_DISTANCE;
  double a = get_distance_2d(lon,lat,B_PT_LON,B_PT_LAT);
  arm2_AB_angle = acos((b*b+c*c-a*a)/(2*b*c))*180/PI;
  return arm2_AB_angle;
}

/*计算到O点的3维上的距离*/
double get_distance_3d(double lon1, double lat1,double alt1)
{
    double b = get_distance_2d(lon1,lat1,A_PT_LON,A_PT_LAT);
    double s = sqrt(squart(b) + squart(alt1- A_PT_HT+ARM_COMP));
    return s;
}
/*
int main()
{
//  double dist = get_distance(36.0994076453333333,120.3685384356666667, 36.099380745,120.368583069833333);
  double dist = get_distance_2d(120.3685384356666667,36.0994076453333333,120.368583069833333,36.099380745);
  printf("1.dist=%f\n",dist);


  dist = get_distance_2d(24,5, 24, -1);
  printf("4.dist=%f\n", dist );

  dist = get_distance_2d(48,5, 24, -1);
  printf("5.dist=%f\n", dist);

  dist = get_distance_2d(-50.0,120, -10, 120);
  printf("6.dist=%f\n", dist);
  while(1);

  return 0;
}
*/
