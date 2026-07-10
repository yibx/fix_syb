#ifndef LIDAR_H
#define LIDAR_H

#include <stdio.h>
#include <stdbool.h>
#include <pthread.h>
//��е���ƶ���λ�����ݴ˷�λ�ж��Ƿ���ָ�����������ڱ���
enum Judge_Dir
{
    FRONT_DIR,  //��ǰ�ƶ�  ��������y�Ḻ����ˮƽ�Ƕ� 135��-225�� ˳ʱ��ת
    BACK_DIR,   //����ƶ�  ��������y��������ˮƽ�Ƕ� 315��-45��  ˳ʱ��ת
    LEFT_DIR,   //�����ƶ�  ��������x��������ˮƽ�Ƕ� 45��-135��  ˳ʱ��ת
    RIGHT_DIR,  //�����ƶ�  ��������x�Ḻ����ˮƽ�Ƕ� 225��-315��  ˳ʱ��ת
    //��װ�ڻ�е�۵����
    UP_DIR,    //�����ƶ�  ��������x�Ḻ����ˮƽ�Ƕ� 225-315
    DOWN_DIR, //�����ƶ�  ��������x��������ˮƽ�Ƕ� 45-135
};

struct channel_data
{
    double  azimuth;
    double  distance;
    int     intensity;
    int     channel_no;
};

bool bindBottomLidar(char* ip, int port);

bool bindLeftSideLidar(char* ip, int port);

//didr  //Move Direction
//near_distance 
//lidar_pos  0: bottom  1: left side
int bottom_detectObj(enum Judge_Dir didr, double near_distance, int lidar_pos);
int side_detectObj(enum Judge_Dir didr, double near_distance, int lidar_pos);
struct lidar_detect
{
    int  lidar_pos;
    enum Judge_Dir move_dir;
    double near_distance;
    int detect_result;
};

void* bottomDetect(void* param);

void* sideDetect(void* param);

#endif
