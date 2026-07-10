#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <stdbool.h>
#include "sensor_incline.h"

bool rec_incline(int id,int *p_sign,double *p_angle)
{
  int s, nbytes,sign,tmp_id;
  double result;
  double angle;
  struct sockaddr_can addr;
  struct ifreq ifr;
  struct can_frame frame;
  struct can_filter rfilter[1];
  int i = 0;
  struct timeval tm;
  tm.tv_sec = 1;   //5秒超时
  tm.tv_usec = 0;  //微秒
  printf("ID %X\n",id);
  s = socket(PF_CAN, SOCK_RAW, CAN_RAW); //创建套接字
  strcpy(ifr.ifr_name, "can0" );
  ioctl(s, SIOCGIFINDEX, &ifr); //指定 can0 设备
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  bind(s, (struct sockaddr *)&addr, sizeof(addr)); //将套接字与 can0 绑定
  //定义接收规则，只接收表示符等于 0x11 的报文
  rfilter[0].can_id = id;
  rfilter[0].can_mask = CAN_SFF_MASK;
  //设置过滤规则
  setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));
  if (-1==setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tm, sizeof(tm)))
  {
    printf("set time error\n");
  }

  for (i=0;i<20;i++)
  {
    printf("loop %d\n",i);
    nbytes = read(s, &frame, sizeof(frame)); //接收报文
    //显示报文
    tmp_id = frame.can_id-0x80000000;
    printf("tmp_id %x\n",tmp_id);
    if((nbytes > 0)&&(id==tmp_id))
    {
      printf("ID=0x%X DLC=%d data[0]=0x%X,data[1]=0x%X,data[2]=0x%X\n", frame.can_id,
      frame.can_dlc, frame.data[0],frame.data[1],frame.data[2]);
      sign = frame.data[2];
      result = frame.data[1]*256 + frame.data[0];
      angle = result/100;
      *p_sign = sign;
      if(sign)
      {
        *p_angle = 0 - angle;
      }
      else
      {
        *p_angle = angle;
      }
      //*p_angle = angle;
      printf("ID %X result %f, angle %3.5f\n",id,result,angle); 
      break;
    }
    else
    {
      continue;
    }
  }
  close(s);
  if((nbytes > 0)&&(id==tmp_id))
  {
    return true;
  }
  else
  {
    printf("receive incline fail\n");
    return false;
  }
}
/*
int main()
{
  int sign = 0;
  double angle = 0;
while(1)
{
  rec_incline(0x585,&sign,&angle);
  printf("at end sign %d,angle %3.6f\n",sign,angle);
    rec_incline(0x590,&sign,&angle);
  printf("at end sign %d,angle %3.6f\n",sign,angle);
}
  return 0;
}
*/
