/*
 * src/common.c
 *
 * 事件队列模块。
 *
 * 作用：使用信号量保护的全局 Arm_Event，实现客户端/主线程之间的事件传递。
 */
#include "common.h"

sem_t event_producer,event_customer;
//enum Arm_State arm_state;


//struct Message message; //向主线程发送的消息队列,主线程为消费者
struct Arm_Event g_arm_event;  //全局变量，信号量保护的消息,

bool get_event(struct Arm_Event *p_arm_event)
{
  printf("get_event:sem_wait\n");
  sem_wait(&event_customer);  //event_customer--
  p_arm_event->event_type = g_arm_event.event_type;
  p_arm_event->x_coor = g_arm_event.x_coor;
  p_arm_event->y_coor = g_arm_event.y_coor;
  p_arm_event->z_coor = g_arm_event.z_coor;
  p_arm_event->x_pos = g_arm_event.x_pos;
  p_arm_event->y_pos = g_arm_event.y_pos;
  p_arm_event->width = g_arm_event.width;
  p_arm_event->height = g_arm_event.height;  
  printf("get event %d\n",p_arm_event->event_type);
  sem_post(&event_producer);  //event_producer++
  return true;
}

bool send_event(struct Arm_Event arm_event)
{
  /*
   * send_event
   *
   * 发送机械臂事件：先获取生产者信号量，写入全局事件，
   * 再释放消费者信号量以通知主线程。
   */
  sem_wait(&event_producer);  //event_producer--
  printf("send event %d\n",arm_event.event_type);
  g_arm_event.event_type = arm_event.event_type;
  g_arm_event.x_coor = arm_event.x_coor;
  g_arm_event.y_coor = arm_event.y_coor;
  g_arm_event.z_coor = arm_event.z_coor;
  g_arm_event.x_pos = arm_event.x_pos;
  g_arm_event.y_pos = arm_event.y_pos;
  g_arm_event.width = arm_event.width;
  g_arm_event.height = arm_event.height;
  sem_post(&event_customer);  //event_customer++
  return true;
}

