/*
 * src/message.c
 *
 * 服务器消息队列模块。
 *
 * 作用：使用信号量保护的全局 Server_Message，实现生产者/消费者模型。
 * - send_message: Arm 状态机生产消息，server 线程消费
 * - get_message: server 线程读取消息后返回给网络层
 */
#include "message.h"

extern sem_t message_producer,message_customer;

//向server线程发送的消息队列,server线程为消费者
struct Server_Message g_server_message;  //全局变量，信号量保护的消息,

bool get_message(struct Server_Message *p_server_message)
{
  printf("get_message:sem_trywait\n");
  if (sem_trywait(&message_customer) != 0)
  {
    return false;
  }
  p_server_message->message_type = g_server_message.message_type;
  printf("read msg %d\n",p_server_message->message_type );
  sem_post(&message_producer);  //message_producer++
  return true;
}

bool send_message(struct Server_Message server_message)
{
  /*
   * send_message
   *
   * 发送服务器消息：先获取生产者信号量，写入全局消息，
   * 再释放消费者信号量以通知 server 线程。
   */
  sem_wait(&message_producer);  //message_producer--
  printf("send message %d\n",server_message.message_type);
  g_server_message.message_type = server_message.message_type;

  sem_post(&message_customer);  //message_customer++
  return true;
}

