#ifndef SERVER_H
#define SERVER_H

/*
 * include/server.h
 *
 * 定义与网络客户端通信相关的数据结构和函数接口。 
 * 该头文件描述客户端消息、服务器响应类型及主服务器函数。
 */
#include "common.h"

enum Client_Message_Type
{
  move_request,
  request_state,
  recover_request,
  pause_request,
  adjust_request,
  position_response,
  coor_response,
  position_lost,
  coor_lost,
  reset_request,
  gps_request
};

enum Arm_Message_Type
{
  move_cmp,
  recover_cmp,
};

enum Target_Position
{
  target_front,
  target_aim,
  target_back,
};

struct Client_Message
{
  enum Client_Message_Type type;
  double x_coor;
  double y_coor;
  double z_coor; 
//  enum Target_Position pos;
  int x_pos;
  int y_pos;
  int width;
  int height;
  char gps_ip[20];
  int gps_port;
};


void* server();

int handle_client_message(struct Client_Message message,int *p_resp);
//void handle_arm_message();

#endif
