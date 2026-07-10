#ifndef MOVE_H
#define MOVE_H

#include <stdbool.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <error.h>
#include <sys/errno.h>
#include <pthread.h>
#include <semaphore.h>

/*************************************************************************
* DEFINITION   : 记录标定的A点，B点的坐标和GPS定位                  *
* A点为机械臂主轴顶点，B点为平行岸边过A点线上一点 *
**************************************************************************/

#define A_PT_X  0
#define A_PT_Y  0
#define A_PT_Z  0

#define A_PT_LON 120.24222170490999415
#define A_PT_LAT 36.0438380930850002
#define A_PT_HT  20.8827999999999996

#define B_PT_X  18
#define B_PT_Y  0
#define B_PT_Z  0

#define B_PT_LON 120.2422130048300062
#define B_PT_LAT 36.0436753790799997
#define B_PT_HT  20.8827999999999996

/*实训基地标定用AB距离为3米，楼顶模型为1米，码头预计为10米*/
#define A_B_DISTANCE 18

/*船舷离岸安全距离，实训基地取2.4米，码头预计取4米*/
#define DISTANCE 9         
/*抬外臂时，外臂和内臂快速移动，需要保持的安全高度.实训基地取0米，码头预计取2米*/
#define SAFE_DIFF1 1

/*垂臂过长，造成距离不准确，进行计算补偿*/
#define ARM_COMP 1.1

/*收内臂时，到达安全高度以上，再收外臂. 实训基地的高度差取0.3米，码头预计2米*/
#define SAFE_DIFF2 1.5
/*intel相机的安装z值+0.01米，这里0.01米为实训基地取值，码头估计0.03米~0.04米*/
#define INTEL_Z 0.87

void* arm1_act(void* arg);
bool check_incline1();
bool check_incline2();
bool check_arms();
bool move_arm12();
bool move_arm1();
bool move_arm2();
bool move_arm3();
bool move_arm4();
bool back_arm4();
bool back_arm3();
bool back_arm2();
bool back_arm1();
bool get_accurate_alt();

#endif
