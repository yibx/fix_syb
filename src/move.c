#include "move.h"
#include <stdio.h>
#include "common.h"
#include <wiringPi.h>
#include <math.h>
#include "sensor_incline.h"
#include "sensor_rtk.h"
#include "distance.h"
#include "log.h"
#include "can_control.h"
#include "message.h"

#define NUM 1 //产品区容量
#define SET_NEXT_STATE(new_state) g_arm_state = new_state; 

sem_t schedule_producer,schedule_customer;//信号量
//extern double g_arm1_arm3_angle;
//extern double g_target_B_distance_2d;
extern double g_arm2_AB_angle;
extern double g_alt_gap;
extern double g_distance_3d;
int decision = 0;

extern enum Arm_State g_arm_state;
extern FILE *g_p_file;
//extern bool g_pause;
extern double g_accurate_alt; //双目测距获得目标精确高度

extern bool g_50_no;
extern bool g_bottom_50_flag ;
extern bool g_side_up_50_flag;
extern bool g_side_down_50_flag;
extern bool g_bottom_front_50_flag;

//#define DISTANCE 2.4         //船舷离岸距离

bool check_arms()
{
  int sign1;
  double angle1;
  int sign2;
  double angle2;
  if (rec_incline(0x585,&sign1,&angle1)==false)
  {
    return false;
  }
  if (rec_incline(0x590,&sign2,&angle2)==false)
  {
    return false;
  }
  if((angle1<45)&&(angle2<45))
  {
    return true;
  }
  else
  {
    return false;
  }
}

bool check_incline1()
{
  int sign1;
  double angle1;
  if (rec_incline(0x585,&sign1,&angle1)==false)
  {
    return false;
  }
  return true;
}

bool check_incline2()
{
  int sign2;
  double angle2;
  if (rec_incline(0x590,&sign2,&angle2)==false)
  {
    return false;
  }
  return true;
}

bool move_arm12()
{
  int sign1;
  double angle1;
  int sign2;
  double angle2;
  char buf[150];
  double lon,lat,alt,dis_3d;
  struct Arm_Event arm_event;
  bool result = false;
  int step_time = 6000;

  while (1)
  {
    if(rec_incline(0x585,&sign1,&angle1)==false) 
    {
      SET_NEXT_STATE(arm_incline1_issue);
      struct Server_Message server_message;
      server_message.message_type = notify_incline1_issue;
      send_message(server_message); //send feedback to server      
      return true;
    }  
    if(rec_incline(0x590,&sign2,&angle2)==false)
    {
      SET_NEXT_STATE(arm_incline2_issue);
      struct Server_Message server_message;
      server_message.message_type = notify_incline2_issue;
      send_message(server_message); //send feedback to server  
      return true;
    }      
    printf("臂1和臂2快速移动\n");
    /*
    if (sign1)
    {
      angle1 = 0 - angle1;
    }
    if (sign2)
    {
      angle2 = 0 - angle2;
    }
    */
    if(angle1 > 25)  //臂1超出20度,降臂2
    {      
      //如果高度达到警戒或者跨度超出离岸距离，退出循环
      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      lon = get_lon(buf);
      lat = get_lat(buf);
      alt = get_alt(buf);
      dis_3d = get_distance_3d(lon,lat,alt);
      //如果超出安全距离，安全高度，则结束快速移动过程   
      //if((get_distance_2d(lon,lat,A_PT_LON,A_PT_LAT)>DISTANCE))
      if(get_distance_3d(lon,lat,alt)>=(g_distance_3d))  //如果超出目标臂展距离，退出快速移动
      {
        break;
      }
      if(g_bottom_50_flag==true)
      {
        write_log(g_p_file, "%s\n", "move_arm12函数 g_bottom_50_flag==true");
        /*
        struct Server_Message server_message;
        server_message.message_type = notify_radar_detect;
        send_message(server_message);
        return true;
        */
      }
      else
      {
        write_log(g_p_file, "%s\n", "move_arm12函数 g_bottom_50_flag==false");
      }
      if(alt<=(A_PT_HT+g_alt_gap+SAFE_DIFF1))
      {
        //抬臂1
        write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f,alt %f\n", "move arm12 1",dis_3d,g_distance_3d,alt);
        can_write(1);
        delay(4000);//傅鑫改，高度不够，抬臂1
        can_write_clear();
        delay(1000);        
      }
      else if (get_distance_3d(lon,lat,alt)<(g_distance_3d-3))  //离目标距离3米以上，步幅时长可以比较大；高度超出3米以上，运动时同时降臂2高度。
      {
        
        if(alt>(A_PT_HT+g_alt_gap+SAFE_DIFF1+2)) //如果安全高度超过3米，运动时同时降臂2高度。
        {
          //抬臂1降臂2
          step_time = 7000;
          write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f,alt %f\n", "move arm12 2",dis_3d,g_distance_3d,alt);
          can_write(3);
          delay(1500);
          can_write_1_3();
          delay(step_time);
          can_write_clear();
          delay(1000);
        }
        else  //如果高度比较低，不做更多的降臂2动作
        {
          step_time = 3000;
          write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f,alt %f\n", "move arm12 3",dis_3d,g_distance_3d,alt);
          can_write_1_3();
          delay(step_time);
          can_write_clear();
          delay(1000);
        }

      }
      else  //如果离目标距离不到2米，步幅时长减少
      {
        step_time = 3000;
        if(alt>(A_PT_HT+g_alt_gap+SAFE_DIFF1+2)) //如果安全高度超过3米，运动时同时降臂2高度。
        {
          //抬臂1降臂2
          write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f,alt %f\n", "move arm12 4",dis_3d,g_distance_3d,alt);
          can_write(3);
          delay(500);
          can_write_1_3();
          delay(step_time);
          can_write_clear();
          delay(1000);
        }
        else  //如果高度比较低，不做更多的降臂2动作
        {
          write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f,alt %f\n", "move arm12 5",dis_3d,g_distance_3d,alt);
          can_write_1_3();
          delay(step_time);
          can_write_clear();
          delay(1000);
        }        
      }

    } 
    else //臂1不超出25度,抬臂1
    {
      //如果高度达到警戒或者跨度超出离岸距离，退出循环
      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      lon = get_lon(buf);
      lat = get_lat(buf);
      alt = get_alt(buf);
   
      //if((get_distance_2d(lon,lat,A_PT_LON,A_PT_LAT)>DISTANCE)||(alt<=(A_PT_HT+g_alt_gap+SAFE_DIFF1)))
      if((get_distance_3d(lon,lat,alt)>=(g_distance_3d)))
      {
        break;
      }
      //抬臂1
      can_write(1);
      delay(4000);
      can_write_clear();
      delay(1000);
    }
  }
  arm_event.event_type = arm12_cmp_event;
  send_event(arm_event);
  return true;
}

bool move_arm1()
{
  printf("move_arm1函数\n");
  //int tmp;
  bool result = false;
  char buf[150];
  double Lon,Lat,Alt,dis_3d;
  struct Arm_Event arm_event;

  result = false;
  for (int i=0;i<150;i++)
  {
    if(rec_RTK_data(buf)==true)
    {
      result = true;
      break;
    }
  }
  if(result == false)
  {
    SET_NEXT_STATE(arm_RTK_issue);
    struct Server_Message server_message;
    server_message.message_type = notify_RTK_issue;
    send_message(server_message); //send feedback to server
    return true;
  }

  Lon = get_lon(buf);
  //printf("Lon %.16f Lon\n", Lon);
  Lat = get_lat(buf);
  //printf("Lat %.16f Lat\n", Lat);
  Alt = get_alt(buf);
  dis_3d = get_distance_3d(Lon,Lat,Alt);

  //如果到A点距离小于g_distance_3d,抬起arm1
  write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f\n", "move arm1 ",dis_3d,g_distance_3d);
  if(dis_3d<g_distance_3d)
  {
    while (1)
    {
      /*
      if(g_bottom_50_flag==true)
      {
        write_log(g_p_file, "%s\n", "move_arm1函数 g_bottom_50_flag==true");
      }
      else
      {
        write_log(g_p_file, "%s\n", "move_arm1函数 g_bottom_50_flag==false");
      }
      if(g_side_up_50_flag==true)
      {
        write_log(g_p_file, "%s\n", "move_arm1函数 g_side_up_50_flag==true");
      }
      else
      {
        write_log(g_p_file, "%s\n", "move_arm1函数 g_side_up_50_flag==false");
      }      
      */
      if(Alt<=(A_PT_HT+g_alt_gap+SAFE_DIFF1))
      {
        printf("臂1升高,并保持安全高度\n");
        can_write(1);              
        delay(200);
        can_write_clear();
        delay(1000);
        //delay(500); 
      }
      else
      {
        printf("臂1升高\n");
        can_write(1);              
        delay(200);
        //can_write_1_3();
        //delay(400);     
        can_write(3);
        delay(600);
        can_write_clear();
        delay(500); 
      }
      
      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      Alt = get_alt(buf);
      dis_3d = get_distance_3d(Lon,Lat,Alt);
      write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f\n", "move arm1 ",dis_3d,g_distance_3d);
      if (dis_3d>=(g_distance_3d-0.1))  //g_distance_3d+0.3改-0.1,傅鑫2023.12.12
      {
        //if ( (dis_3d-g_distance_3d)>0.03)
        //{
        //  printf("臂1下降补偿\n");
        //  can_write(2);
        //  delay(200);
        //  can_write_clear();
        //}
        break;
      }
    }
  }
  else if (dis_3d>g_distance_3d)  //收回arm1
  {
    while (1)
    {
      //收回arm1
      printf("臂1下降\n");
      if(dis_3d>(g_distance_3d+0.4))
      {
        can_write(2);
        delay(500);
        can_write_clear();
      }
      else
      {
        can_write(2);
        delay(200);
        can_write_clear();
      }

      //delay(500); 
      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      Alt = get_alt(buf);
      dis_3d = get_distance_3d(Lon,Lat,Alt);      
      write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f\n", "move arm1 ",dis_3d,g_distance_3d); 
      if (dis_3d<=g_distance_3d)
      {
        if (dis_3d<=(g_distance_3d-0.3))
        {
          //抬起arm1
          printf("臂1升高补偿\n");
          can_write(1);
          delay(300);
          can_write_clear();
          delay(500); 
        }   
        break;
      }        
    }
  }

  //delay(500);
  arm_event.event_type = arm1_cmp_event;
  send_event(arm_event);
  return true;
}

bool move_arm2()
{
  double alt_gap;
  char buf[150];
  bool result = false;
  struct Arm_Event arm_event;
  result = false;

  printf("move_arm2函数\n");

  for (int i=0;i<150;i++)
  {
    if(rec_RTK_data(buf)==true)
    {
      result = true;
      break;
    }
  }
  if(result == false)
  {
    arm_event.event_type = arm_fail_for_RTK_event;
    send_event(arm_event);
    return true;
  }
  
  //获取高度
  double Alt = get_alt(buf);
  double Lon;
  double Lat;
  double dis_3d;
  write_log(g_p_file, "%s,高度 %f\n", "move arm2",Alt); 
  alt_gap = (Alt - A_PT_HT) - g_alt_gap;
  if (alt_gap>0)
  {
    while(1)
    {
      if(g_bottom_50_flag==true)
      {
        write_log(g_p_file, "%s\n", "move_arm2函数 g_bottom_50_flag==true");
      }
      else
      {
        write_log(g_p_file, "%s\n", "move_arm2函数 g_bottom_50_flag==false");
      }

      //while(g_bottom_50_flag==true||g_side_up_50_flag==true)
      //{
      //  printf("g_bottom_50_flag %d,g_side_up_50_flag %d\n",g_bottom_50_flag,g_side_up_50_flag);
      //  delay(3000);
      //}
      //臂2下降
      printf("臂2下降\n");
      while(g_bottom_front_50_flag==true)
      {
        write_log(g_p_file, "%s\n", "move_arm2函数 g_bottom_50_flag==true 发现障碍");
        delay(5000);
      }
      if(alt_gap>1)
      {
        can_write(3);
        delay(4000);
        can_write_clear();
        //delay(500);
      }
      else
      {
        can_write(3);
        delay(300);
        can_write_clear();
      }
      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      Alt = get_alt(buf);
      dis_3d = get_distance_3d(Lon,Lat,Alt);
      //write_log(g_p_file, "%s,dis_3d %f,g_distance_3d %f\n", "move arm1 ",dis_3d,g_distance_3d);
      write_log(g_p_file, "%s,高度 %f,dis_3d %f,g_distance_3d %f\n", "move arm2",Alt,dis_3d,g_distance_3d); 
      alt_gap = (Alt - A_PT_HT) - g_alt_gap;
      if(alt_gap<=0)
      {
        //上升一次
        break;
      }
    }
  }
  else if (alt_gap<0)
  {
    while(1)
    {
      //while(g_bottom_50_flag==true||g_side_up_50_flag==true)
      //{
      //  delay(3000);
      //}
      printf("臂2升高\n");
      can_write(4);
      delay(500);
      can_write_clear();
      delay(500);

      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      Alt = get_alt(buf);
      write_log(g_p_file, "%s,高度 %f\n", "move arm2",Alt); 
      alt_gap = (Alt - A_PT_HT) - g_alt_gap;
      if(alt_gap>=0)
      {
        //下降一次
        break;
      }
    }
  }
  else
  {
    printf("无需调整臂2\n");
  }

  arm_event.event_type = arm2_cmp_event;
  //sleep(2);
  send_event(arm_event);
  return true;
}

bool move_arm3()
{
  printf("move_arm3函数\n");
  double angle;
  char buf[150];
  struct Arm_Event arm_event;
  bool result = false;
  
  result = false;
  for (int i=0;i<150;i++)
  {
    if(rec_RTK_data(buf)==true)
    {
      result = true;
      break;
    }
  }
  if(result == false)
  {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
  }

  //获取经度
  double Lon = get_lon(buf);
  //获取纬度
  double Lat = get_lat(buf);

  angle = GPS_calc_arm2_AB_angle(Lon,Lat);
  if (angle<g_arm2_AB_angle)
  {
    while(1)
    {
      //arm3左转    
      if(g_bottom_50_flag==true)
      {
        write_log(g_p_file, "%s\n", "move_arm3函数 g_bottom_50_flag==true");
      }
      else
      {
        write_log(g_p_file, "%s\n", "move_arm3函数 g_bottom_50_flag==false");
      }

      printf("angle %f, < g_arm2_AB_angle %f\n",angle,g_arm2_AB_angle);
      printf("左转1\n");
      can_write(5);
      delay(300);
      can_write_clear();
      delay(500);

      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      angle = GPS_calc_arm2_AB_angle(Lon,Lat);         
      if(angle>=g_arm2_AB_angle)
      {        
        if ( (angle-g_arm2_AB_angle)>1)
        {
          //右转一次
          printf("右转1\n");
          can_write(6);
          delay(200);
          can_write_clear();
          delay(400);   
        }         
        break;
      }
    }
  }
  else if(angle>g_arm2_AB_angle)
  {
    while(1)
    {
      //arm3右转    
      printf("angle %f, > g_arm2_AB_angle %f\n",angle,g_arm2_AB_angle);
      printf("右转2\n");
      can_write(6);
      delay(300);
      can_write_clear();
      delay(500);

      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        SET_NEXT_STATE(arm_RTK_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      angle = GPS_calc_arm2_AB_angle(Lon,Lat);         
      if(angle<=g_arm2_AB_angle)
      {        
        if ((g_arm2_AB_angle-angle)>1)
        {
          //左转一次
          printf("左转2\n");
          can_write(5);
          delay(200);    
          can_write_clear();
          delay(400);       
        }     
        break;
      }
    }
  }  
  
  //struct Arm_Event arm_event;
  arm_event.event_type = arm3_cmp_event;
  //sleep(2);
  send_event(arm_event);
  return true;
}

bool move_arm4()
{
  printf("move_arm4函数,抓紧抓手\n");
  write_log(g_p_file, "%s\n", "抓紧抓手");
  
  can_write(8);
  delay(1000);
  can_write_clear();
  
  /*
  struct Arm_Event arm_event;
  arm_event.event_type = arm4_cmp_event;
  //sleep(2);
  send_event(arm_event);
  */
  return true;
}

bool back_arm4()
{
  printf("back_arm4函数\n");
  /*松抓手
  can_write(7);
  delay(1000);
  can_write_clear();
  */
  struct Arm_Event arm_event;
  arm_event.event_type = arm4_backed_event;  
  send_event(arm_event);
  return true;
}

bool back_arm3()
{
  printf("back_arm3函数\n");
  char buf[150];
  double angle = 0;
  struct Arm_Event arm_event;
  bool result = false;

  result = false;
  for (int i=0;i<150;i++)
  {
    if(rec_RTK_data(buf)==true)
    {
      result = true;
      break;
    }
  }
  if(result == false)
  {
    arm_event.event_type = arm_fail_for_RTK_event;
    send_event(arm_event);
    return true;
  }

  double Lon = get_lon(buf);
  double Lat = get_lat(buf);
  angle = GPS_calc_arm2_AB_angle(Lon,Lat);
  if (angle<90)
  {
    while(1)
    {
      //arm3左转    
      printf("臂3左转\n");
      can_write(5);
      delay(400);
      can_write_clear();
      delay(500);

      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        arm_event.event_type = arm_fail_for_RTK_event;
        send_event(arm_event);
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      angle = GPS_calc_arm2_AB_angle(Lon,Lat);         
      if(angle>90)
      {
        //右转一次
        printf("臂3右转补偿\n");
        can_write(6);
        delay(200);
        can_write_clear();
        break;
      }
    }
  }
  else if(angle>90)
  {
    while(1)
    {
      //arm3右转    
      printf("臂3右转\n");
      can_write(6);
      delay(400);
      can_write_clear();
      delay(500);

      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        arm_event.event_type = arm_fail_for_RTK_event;
        send_event(arm_event);
        return true;
      }

      Lon = get_lon(buf);
      Lat = get_lat(buf);
      angle = GPS_calc_arm2_AB_angle(Lon,Lat);         
      if(angle<=90)
      {
        //左转一次
        printf("臂3左转补偿\n");
        can_write(5);
        delay(200);
        can_write_clear();
        break;
      }
    }
  }
  
  arm_event.event_type = arm3_backed_event;  
  send_event(arm_event);
  return true;
}

bool back_arm2()
{
  printf("back_arm2函数\n");
  int sign1,sign2;
  double angle1,angle2;
  bool result = false;
  char buf[150];
  double alt,safe_alt;
  struct Arm_Event arm_event;

  if(rec_incline(0x590,&sign2,&angle2)==false)
  {
    arm_event.event_type = arm_fail_for_incline2_event;
    send_event(arm_event);
    return true;
  }

  if(rec_incline(0x585,&sign1,&angle1)==false)
  {
    arm_event.event_type = arm_fail_for_incline1_event;
    send_event(arm_event);
    return true;
  }
/*
  while(angle1<15)    //如果水位太低，先升内臂，让RTK找到信号。这里判断外臂是否垂直，小于15度
  {
    write_log(g_p_file, "%s angle1 %f,angle2 %f\n", "如果水位太低，先升内臂",angle1,angle2);
    can_write(4);
    delay(7000);
    can_write_clear();
    delay(1000);
    if(rec_incline(0x585,&sign1,&angle1)==false)
    {
      arm_event.event_type = arm_fail_for_incline1_event;
      send_event(arm_event);
      return true;
    }    
  }
*/  
  //获取当前高度，计算保存安全高度数据safe_alt
  result = false; 
  for (int i=0;i<150;i++)
  {
    if(rec_RTK_data(buf)==true)
    {
      result = true;
      break;
    }
  }
  if(result == false)
  {
    arm_event.event_type = arm_fail_for_RTK_event;
    send_event(arm_event);
    return true;
  }
  alt = get_alt(buf);
  safe_alt = alt;

  while(angle2< (-3)) //改成30或45度？
  {
    //arm2升高    
    printf("升高arm2\n");
    if(angle2<(-15))
    {
      can_write(4);
      delay(7000);
      can_write_clear();
      delay(1000);
    }
    else
    {
      can_write(4);
      delay(1200);
      can_write_clear();
      delay(1000);
    }

    
    if(rec_incline(0x585,&sign1,&angle1)==false)
    {
      arm_event.event_type = arm_fail_for_incline1_event;
      send_event(arm_event);
      return true;
    }

    if(rec_incline(0x590,&sign2,&angle2)==false)
    {
      arm_event.event_type = arm_fail_for_incline2_event;
      send_event(arm_event);
      return true;
    }
    write_log(g_p_file, "%s angle1 %f,angle2 %f,alt %f safe_alt %f\n", "back_arm2函数0",angle1,angle2,alt,safe_alt);
    result = false;
    for (int i=0;i<150;i++)
    {
      if(rec_RTK_data(buf)==true)
      {
        result = true;
        break;
      }
    }
    if(result == false)
    {
      arm_event.event_type = arm_fail_for_RTK_event;
      send_event(arm_event);
      return true;
    }
    alt = get_alt(buf);
    //safe_alt = alt;

    while(1)
    {
      //如果高度过低，不做同时收收臂1的操作
      if((angle1<22)||(alt<(safe_alt+SAFE_DIFF2)))
      { 
        write_log(g_p_file, "%s angle1 %f,angle2 %f,alt %f safe_alt %f\n", "back_arm2函数1",angle1,angle2,alt,safe_alt);
        break;
      }
      printf("升高arm2的同时,降下arm1\n");
      if(angle1 > 30)
      {
        can_write(2);
        delay(2200);
        can_write_clear();
        delay(300);
      }
      else
      {
        can_write(2);
        delay(1600);
        can_write_clear();
        delay(300);
      }

      
      if(rec_incline(0x585,&sign1,&angle1)==false)
      {
        arm_event.event_type = arm_fail_for_incline1_event;
        send_event(arm_event);
        return true;
      }



      result = false;
      for (int i=0;i<150;i++)
      {
        if(rec_RTK_data(buf)==true)
        {
          result = true;
          break;
        }
      }
      if(result == false)
      {
        arm_event.event_type = arm_fail_for_RTK_event;
        send_event(arm_event);
        return true;
      }
      alt = get_alt(buf);
    }
    if(rec_incline(0x590,&sign2,&angle2)==false)
    {
      arm_event.event_type = arm_fail_for_incline2_event;
      send_event(arm_event);
      return true;
    }
    write_log(g_p_file, "%s angle1 %f,angle2 %f,alt %f safe_alt %f\n", "back_arm2函数3",angle1,angle2,alt,safe_alt);
  }  
  write_log(g_p_file, "%s angle1 %f,angle2 %f,alt %f safe_alt %f\n", "back_arm2函数4",angle1,angle2,alt,safe_alt);
  arm_event.event_type = arm2_backed_event;  
  send_event(arm_event);
  return true;
}

bool back_arm1()
{
  printf("back_arm1函数\n");
  int sign1;
  double angle1;
  struct Arm_Event arm_event;

  if(rec_incline(0x585,&sign1,&angle1)==false)
  {
    arm_event.event_type = arm_fail_for_incline1_event;
    send_event(arm_event);
    return true;
  }
  write_log(g_p_file, "%s angle1 %f\n", "back_arm1函数",angle1);
  while(angle1>18)  //改成45度？
  {
    //降下arm1    
    printf("降下arm1\n");
    can_write(2);
    delay(300);
    can_write_clear();
    delay(500);
    //留下接口，以后码头可能使用：arm1靠输油臂足够近，停止回收
    if(rec_incline(0x585,&sign1,&angle1)==false)
    {
      arm_event.event_type = arm_fail_for_incline1_event;
      send_event(arm_event);
      return true;
    }
  }  

  arm_event.event_type = arm1_backed_event;  
  send_event(arm_event);
  return true;
}


bool get_accurate_alt()
{
  bool result = false;
  char buf[150];

  result = false;
  for (int i=0;i<150;i++)
  {
    if(rec_RTK_data(buf)==true)
    {
      result = true;
      break;
    }
  }
  if(result == false)
  {
    return false;
  }
  g_accurate_alt = get_alt(buf);
  return true;
}
