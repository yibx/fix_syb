#ifndef DISTANCE_H
#define DISTANCE_H


double get_distance_2d(double lon1, double lat1, double lon2, double lat2);

/* 用GPS计算arm2和AB线的打开角度 */
double GPS_calc_arm2_AB_angle(double lon,double lat);

double get_distance_3d(double lon1, double lat1,double alt1);

#endif
