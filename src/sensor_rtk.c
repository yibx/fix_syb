/* 2. 报文过滤接收程序 */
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
#include "sensor_rtk.h"
#include "log.h"

extern FILE *g_p_file;

double get_lon(char *buf)
{
    char tmp[8];
    int i = 0;
    for (i = 0; i < 8; i++)
    {
        tmp[i] = buf[32 + i];
    }
    double *p_lon = (double *)tmp;
    double lon = *p_lon;
    return lon;
}

double get_lat(char *buf)
{
    char tmp[8];
    int i = 0;
    for (i = 0; i < 8; i++)
    {
        tmp[i] = buf[24 + i];
    }
    double *p_lat = (double *)tmp;
    double lat = *p_lat;
    return lat;
}

double get_alt(char *buf)
{
    char tmp[8];
    int i = 0;
    for (i = 0; i < 8; i++)
    {
        tmp[i] = buf[40 + i];
    }
    double *p_alt = (double *)tmp;
    double alt = *p_alt;
    return alt;
}

bool rec_RTK_data(char *p_buf)
{
    int s, nbytes;
    struct sockaddr_can addr;
    struct ifreq ifr;
    struct can_frame frame;
    struct can_filter rfilter[1];
    //struct GPSINSData_dev gps_data;
    //char buf[150];
    int i=0;
    int j=0;
    int k=0;
    int n=0;
    int xor_cheack = 0;
    struct timeval tm;
    tm.tv_sec = 1;   //5秒超时
    //tm.tv_usec = 50000;  //微秒
    tm.tv_usec = 0;
    s = socket(PF_CAN, SOCK_RAW, CAN_RAW); //创建套接字
    strcpy(ifr.ifr_name, "can0" );
    ioctl(s, SIOCGIFINDEX, &ifr); //指定 can0 设备
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    bind(s, (struct sockaddr *)&addr, sizeof(addr)); //将套接字与 can0 绑定
    //定义接收规则，只接收表示符等于 0x11 的报文
    rfilter[0].can_id = 0x023;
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
      if(nbytes > 0)
      {  
        //printf("ID=0x%X DLC=%d data %X,%X,%X,%X,%X,%X,%X,%X\n", frame.can_id,frame.can_dlc, frame.data[0],frame.data[1], frame.data[2], frame.data[3], frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
	      if((frame.data[0]==0xAA)&&(frame.data[1]==0x33))
        { 
          for(k=0;k<8;k++,j++)
          {
            p_buf[j]=frame.data[k];
          }
          //write_log(g_p_file, "%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n", frame.data[0],frame.data[1], frame.data[2], frame.data[3], frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
          for(n=1;n<18;n++)
          {
            nbytes = read(s, &frame, sizeof(frame)); //继续接收报文
            if(nbytes > 0)
            {
              for(k=0;k<8;k++,j++)
              { 
                p_buf[j]=frame.data[k];
              }
              //printf("ID=0x%X DLC=%d data %X,%X,%X,%X,%X,%X,%X,%X\n", frame.can_id,frame.can_dlc, frame.data[0],frame.data[1], frame.data[2], frame.data[3], frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
              //write_log(g_p_file, "%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n", frame.data[0],frame.data[1], frame.data[2], frame.data[3], frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
            }
            else 
            { printf("return false as..\n");
              return false;
            }
          }
          printf("break worked as expected\n");
          break;
        }  
        else 
        {
          continue;
        }
      }
    }
    close(s);
    //printf("start deal\n");
    struct GPSINSData_dev GPSINSData_s;
    memset(&GPSINSData_s, 0, sizeof(GPSINSData_s));
    GPSINSData_s.head[0] = 0xAA; //数据包头校验
    GPSINSData_s.head[1] = 0x33;
    /*数据包头校验*/
    if ((GPSINSData_s.head[0] == p_buf[0]) && (GPSINSData_s.head[1] == p_buf[1]))
    {
        memcpy(&(GPSINSData_s.Version), p_buf + 2, 2);                    //当前协议版本
        memcpy(&(GPSINSData_s.Length), p_buf + 4, 2);                     //当前数据包长度，除去校验位的所有数据
        memcpy(&(GPSINSData_s.freq), p_buf + 6, 2);                       //当前数据包传输频率
        memcpy(&(GPSINSData_s.Checksum), p_buf + GPSINSData_s.Length, 2); //当前数据包校验位
        memcpy(&(GPSINSData_s.Fix_type), p_buf + 104, 2);                 //傅鑫添加，取固定解
        //printf("data length %d\n",GPSINSData_s.Length);
        for (i = 0; i < GPSINSData_s.Length; i++)
        { /*进行异或校验*/
            xor_cheack = xor_cheack ^ p_buf[i];
        }
        printf("xor_cheack = %x\n", xor_cheack);
        if ((xor_cheack == GPSINSData_s.Checksum) && (GPSINSData_s.Fix_type == 0x04))
        { 
            //数据包异或校验通过, 并且是差分固定解0x04
            printf("RTK current version: %d, data length: %d, transmission frequency: %d\n",GPSINSData_s.Version, GPSINSData_s.Length, GPSINSData_s.freq);
            return true;
        }
        else
        {
            printf("RTK current data is error\n");
            return false;
        }
    }
    else
    {
        printf("data head is error\n");
        return false;
    }
    return true;
}
/*
int main()
{ 
  char buf[150];
  rec_RTK_data(buf);
  //then do with the data
  //获取经度
  double Lon = get_lon(buf);
  printf("%3.16f Lon\n", Lon);
 //获取纬度
  double Lat = get_lat(buf);
  printf("%2.16f Lat\n", Lat);
  //获取海拔高度
  double Alt = get_alt(buf);
  printf("%3.16f Alt\n", Alt);

  return 0;
}
*/
