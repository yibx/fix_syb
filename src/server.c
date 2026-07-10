/*
 * src/server.c
 *
 * TCP 服务器模块。
 *
 * 作用：
 * - 接收客户端请求并解析为内部 Client_Message
 * - 根据当前服务器状态返回响应值给客户端
 * - 将视觉/RTK/控制信号转换为 Arm_Event 发送给主线程
 * - 处理 arm_state 模块发回的 Server_Message，并驱动服务器状态机
 */
#include<stdio.h>
#include<sys/socket.h>
#include<error.h>
#include<stdlib.h>
#include<string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include<sys/types.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "server.h"
#include "message.h"
#include "log.h"
#include <math.h>

#define PORT 8888

volatile bool g_pause_flag = false; 

enum Server_State
{
  server_initial_state,
  server_request_sendout_state,
  server_connected_state,
  server_recover_sendout_state,
  server_issue_state, //暂时不用
  server_unexpect_state,
  server_pose_issue_state,
  server_incline1_issue_state,
  server_incline2_issue_state,
  server_rtk_issue_state,
  server_start_arm12,
  server_start_arm1,
  server_start_arm2,
  server_start_arm3,
  server_adjusting,
  server_wait_adjust,
  server_first_direction,
  server_first_distance,
  server_second_direction,
  server_getting_alt,
  server_adjust_alt,
  server_third_direction,
  server_get_close1,
  server_get_close2,
  server_try_lock,
  server_adjust_failue,
  server_leave, //通过视觉做分离
  server_recover, //视觉上脱离后，通过RTK做复位
  server_recover_complete, //复位后的状态
  server_radar_detect,  //雷达发现异常
  server_get_close3,
  server_get_close4
};

enum Response_To_Client
{
  rsp_not_working,
  rsp_client_received,
  rsp_arm_processing,
  rsp_arm_connected,
  rsp_client_back_received,
  rsp_pose_issue_encountered,
  rsp_not_reasonable_req,
  rsp_incline1_issue,
  rsp_incline2_issue,
  rsp_rtk_issue,
  rsp_start_arm12,
  rsp_start_arm1,
  rsp_start_arm2,
  rsp_start_arm3,
  rsp_wait_adjusting,
  rsp_adjusting,
  rsp_first_direction,
  rsp_first_distance,
  rsp_second_direction,
  rsp_getting_alt,
  rst_adjusting_alt,
  rsp_third_direction,
  rsp_get_close1,
  rsp_adjust_failue,
  rsp_leave,
  rsp_recover,
  rsp_recover_complete,
  rsp_try_lock,
  rsp_get_close2,
  rsp_radar_detect,
  rsp_get_close3,
  rsp_get_close4
};

enum Server_State g_server_state;

#define GO_NEXT_STATE(new_state) g_server_state = new_state; 

sem_t message_producer,message_customer;

extern struct Server_Message g_server_message;  //全局变量，信号量保护的消息,
extern FILE *g_p_file;

/*
 * handle_client_message
 *
 * 将客户端命令转换为内部状态机事件，负责：
 * - 解析当前服务器状态
 * - 生成 Arm_Event 并通过 send_event 发送给主线程
 * - 返回客户端响应结果
 */
int handle_client_message(struct Client_Message message,int *resp)
{
  printf("handle_client_message at g_server_state %d,message.type %d\n",g_server_state,message.type);
  switch (g_server_state)
  {
    case server_initial_state:  
    {
      if(message.type==move_request)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = request_received_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_request_sendout_state);
        *resp = rsp_client_received;
        send_event(arm_event);        
      }
      else if(message.type==request_state)
      {
        *resp = rsp_not_working;
      }
      else 
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_pose_issue_state:  
    {
      if(message.type==request_state)
      {
        *resp = rsp_pose_issue_encountered;
      }
      else if (message.type==reset_request)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = reset_event;
        GO_NEXT_STATE(server_initial_state);
        *resp = rsp_client_received;
        send_event(arm_event);  
      }
      else 
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_incline1_issue_state:  
    {
      if(message.type==request_state)
      {
        *resp = rsp_incline1_issue;
      }
      else if(message.type==reset_request)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = reset_event;
        GO_NEXT_STATE(server_initial_state);
        *resp = rsp_client_received;
        send_event(arm_event);   
      }
      else 
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_incline2_issue_state:  
    {
      if(message.type==request_state)
      {
        *resp = rsp_incline2_issue;
      }
      else if(message.type==reset_request)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = reset_event;
        GO_NEXT_STATE(server_initial_state);
        *resp = rsp_client_received;
        send_event(arm_event);   
      }
      else 
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_request_sendout_state:
    {
      if(message.type==request_state)
      {
        *resp = rsp_arm_processing;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_start_arm12:
    {
      if(message.type==request_state)
      {
        *resp = rsp_start_arm12;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_start_arm1:
    {
      if(message.type==request_state)
      {
        *resp = rsp_start_arm1;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_start_arm2:
    {
      if(message.type==request_state)
      {
        *resp = rsp_start_arm2;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_start_arm3:
    {
      if(message.type==request_state)
      {
        *resp = rsp_start_arm3;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_adjusting:
    {
      if(message.type==request_state)
      {
        *resp = rsp_adjusting;
      }
      else
      {
        //*resp = rsp_not_reasonable_req;
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   
    
    case server_wait_adjust:
    {
      if(message.type==request_state)
      {
        *resp = rsp_wait_adjusting;
      }
      else if(message.type==position_response)
      {
        struct Arm_Event arm_event; 
        arm_event.event_type = position_event;
        arm_event.x_pos = message.x_pos;
        arm_event.y_pos = message.y_pos;
        arm_event.height = message.height;
        arm_event.width = message.width;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else if(message.type==position_lost)
      {
        struct Arm_Event arm_event; 
        arm_event.event_type = position_lost_event;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;    

    case server_first_direction:
    {
      if(message.type==request_state)
      {
        *resp = rsp_first_direction;
      }
      else if(message.type==position_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = position_event;
        arm_event.x_pos = message.x_pos;
        arm_event.y_pos = message.y_pos;
        arm_event.height = message.height;
        arm_event.width = message.width;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else if(message.type==position_lost)
      {
        struct Arm_Event arm_event; 
        arm_event.event_type = position_lost_event;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_first_distance:
    {
      if(message.type==request_state)
      {
        *resp = rsp_first_distance;
      }
      else if(message.type==position_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = position_event;
        arm_event.x_pos = message.x_pos;
        arm_event.y_pos = message.y_pos;
        arm_event.height = message.height;
        arm_event.width = message.width;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else if(message.type==position_lost)
      {
        struct Arm_Event arm_event; 
        arm_event.event_type = position_lost_event;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_second_direction:
    {
      if(message.type==request_state)
      {
        *resp = rsp_second_direction;
      }
      else if(message.type==position_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = position_event;
        arm_event.x_pos = message.x_pos;
        arm_event.y_pos = message.y_pos;
        arm_event.height = message.height;
        arm_event.width = message.width;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else if(message.type==position_lost)
      {
        struct Arm_Event arm_event; 
        arm_event.event_type = position_lost_event;        
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_getting_alt:
    {
      if(message.type==request_state)
      {
        *resp = rsp_getting_alt;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_adjust_alt:
    {
      if(message.type==request_state)
      {
        *resp = rst_adjusting_alt;
      }
      
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);           
      }
      
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_third_direction:
    {
      if(message.type==request_state)
      {
        *resp = rsp_third_direction;
      }
      else if(message.type==position_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = position_event;
        arm_event.x_pos = message.x_pos;
        arm_event.y_pos = message.y_pos;
        arm_event.height = message.height;
        arm_event.width = message.width;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_get_close1:
    {
      if(message.type==request_state)
      {
        *resp = rsp_get_close1;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_get_close2:
    {
      if(message.type==request_state)
      {
        *resp = rsp_get_close2;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_get_close3:
    {
      if(message.type==request_state)
      {
        *resp = rsp_get_close3;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_get_close4:
    {
      if(message.type==request_state)
      {
        *resp = rsp_get_close4;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;   

    case server_connected_state:
    {
      if(message.type==recover_request)
      {
        struct Arm_Event arm_event;
        GO_NEXT_STATE(server_recover_sendout_state);
        arm_event.event_type = recover_received_event;
        printf("get recover_request\n");
        *resp = rsp_client_back_received;
        send_event(arm_event);
      }
      else if(message.type==request_state)
      {
        *resp = rsp_arm_connected;
        //*resp = rsp_not_reasonable_req;
      }
      else 
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_leave:
    {
      if(message.type==request_state)
      {
        *resp = rsp_leave;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);               
      } 
    }
    break;

    case server_recover:
    {
      if(message.type==request_state)
      {
        *resp = rsp_recover;
      }
      //else if(message.type==reset_request)
      //{
        /*
        struct Arm_Event arm_event;
        arm_event.event_type = reset_event;
        GO_NEXT_STATE(server_initial_state);
        *resp = rsp_client_received;
        send_event(arm_event);   
        */
      //}
    }
    break;

    case server_issue_state:  //暂时不用这个状态
    {
      if(message.type==request_state)
      {
        *resp = rsp_pose_issue_encountered;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_adjust_failue:
    {
      if(message.type==request_state)
      {
        *resp = rsp_adjust_failue;
      }
      else
      {
        *resp = rsp_not_reasonable_req;
      }
    }
    break;

    case server_recover_complete:
    {
      if(message.type==request_state)
      {
        *resp = rsp_recover_complete;
      }
      else if(message.type==reset_request)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = reset_event;
        GO_NEXT_STATE(server_initial_state);
        *resp = rsp_client_received;
        send_event(arm_event);   
      }
    }
    break;

    case server_try_lock:
    {
      if(message.type==request_state)
      {
        *resp = rsp_try_lock;
      }
      else if(message.type==coor_response)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = coor_event;
        arm_event.x_coor = message.x_coor;
        arm_event.y_coor = message.y_coor;
        arm_event.z_coor = message.z_coor;
        GO_NEXT_STATE(server_adjusting);
        *resp = rsp_client_received;
        send_event(arm_event);  
      }
    }
    break;

    case server_radar_detect:
    {
      if(message.type==request_state)
      {
        *resp = rsp_radar_detect;
      }
      //else if(message.type==reset_request)
      //{
      //  struct Arm_Event arm_event;
      //  arm_event.event_type = reset_event;
      //  GO_NEXT_STATE(server_initial_state);
      //  *resp = rsp_client_received;
      //  send_event(arm_event);   
      //}
    }
    break;

    case server_rtk_issue_state:
    {
      if(message.type==request_state)
      {
        *resp = rsp_rtk_issue;
      }
      else if(message.type==reset_request)
      {
        struct Arm_Event arm_event;
        arm_event.event_type = reset_event;
        GO_NEXT_STATE(server_initial_state);
        *resp = rsp_client_received;
        send_event(arm_event);   
      }
    }
    break;

    default:
    {
      *resp = rsp_not_reasonable_req;
    }
  }
  return 0;
}

/*
 * handle_arm_message
 *
 * 处理 arm_state 模块发送回服务器的通知。
 * 该函数从消息队列读取 Server_Message，并根据当前 server_state
 * 切换到下一个服务器状态，以便客户端查询时返回正确结果。
 */
void handle_arm_message()
{
  struct Server_Message server_message;
  printf("handle_arm_message\n");
  if(get_message(&server_message))
  {
    printf("entered handle_arm_message\n");
    switch (g_server_state)
    {
      case server_request_sendout_state:
      {
        if(server_message.message_type==notify_connect_cmp)
        {
          GO_NEXT_STATE(server_connected_state);
          printf("GO_NEXT_STATE server_connected_state\n");
        }        
        else if(server_message.message_type==notify_RTK_issue)  
        {
          GO_NEXT_STATE(server_rtk_issue_state);
          printf("GO_NEXT_STATE server_rtk_issue_state\n");          
        }        
        else if(server_message.message_type==notify_pose_issue)  
        {
          GO_NEXT_STATE(server_pose_issue_state);
          printf("GO_NEXT_STATE server_pose_issue_state\n");          
        }        
        else if (server_message.message_type==notify_incline1_issue)
        {
          GO_NEXT_STATE(server_incline1_issue_state);
        }
        else if (server_message.message_type==notify_incline2_issue)
        {
          GO_NEXT_STATE(server_incline2_issue_state);
        }
        else if (server_message.message_type==notify_start_move_arm12)
        {
          GO_NEXT_STATE(server_start_arm12);
        }        
        else 
        {
          GO_NEXT_STATE(server_unexpect_state);
          printf("GO_NEXT_STATE server_unexpect_state\n");            
        }
      }
      break;

      case server_start_arm12:
      {
        if(server_message.message_type==notify_start_move_arm1)
        {
          GO_NEXT_STATE(server_start_arm1);
          printf("GO_NEXT_STATE server_start_arm1\n");
        }          
        else if(server_message.message_type==notify_radar_detect)
        {
          GO_NEXT_STATE(server_radar_detect);
          printf("GO_NEXT_STATE server_radar_detect\n");          
        }
        else if(server_message.message_type==notify_RTK_issue)
        {
          GO_NEXT_STATE(server_rtk_issue_state);
          printf("GO_NEXT_STATE server_rtk_issue_state\n");          
        }        
        else if(server_message.message_type==notify_incline1_issue)
        {
          GO_NEXT_STATE(server_incline1_issue_state);
          printf("GO_NEXT_STATE server_incline1_issue_state\n");          
        }     
        else if(server_message.message_type==notify_incline2_issue)
        {
          GO_NEXT_STATE(server_incline1_issue_state);
          printf("GO_NEXT_STATE server_incline1_issue_state\n");          
        }                     
      }
      break;           

      case server_start_arm1:
      {
        if(server_message.message_type==notify_start_move_arm2)
        {
          GO_NEXT_STATE(server_start_arm2);
          printf("GO_NEXT_STATE server_start_arm2\n");
        }          
        else if(server_message.message_type==notify_RTK_issue)
        {
          GO_NEXT_STATE(server_rtk_issue_state);
          printf("GO_NEXT_STATE server_rtk_issue_state\n");     
        }
      }
      break;    

      case server_start_arm2:
      {
        if(server_message.message_type==notify_start_move_arm3)
        {
          GO_NEXT_STATE(server_start_arm3);
          printf("GO_NEXT_STATE server_start_arm3\n");
        }   
        else if(server_message.message_type==notify_RTK_issue)
        {
          GO_NEXT_STATE(server_rtk_issue_state);
          printf("GO_NEXT_STATE server_rtk_issue_state\n");     
        }                 
      }
      break;    

      case server_start_arm3:
      {
        if(server_message.message_type==notify_adjusting)
        {
          GO_NEXT_STATE(server_wait_adjust);
          printf("GO_NEXT_STATE server_wait_adjust\n");
        }             
        else if(server_message.message_type==notify_first_direction)
        {
          GO_NEXT_STATE(server_first_direction);
          printf("GO_NEXT_STATE server_first_direction\n");
        }        
        else if(server_message.message_type==notify_RTK_issue)
        {
          GO_NEXT_STATE(server_rtk_issue_state);
          printf("GO_NEXT_STATE server_rtk_issue_state\n");     
        }        
      }
      break;    

      case server_adjusting:
      {
        if(server_message.message_type==notify_wait_adjust)
        {
          GO_NEXT_STATE(server_wait_adjust);
          printf("GO_NEXT_STATE server_wait_adjust\n");
        }          
        else if(server_message.message_type==notify_first_direction)
        {
          GO_NEXT_STATE(server_first_direction);
          printf("GO_NEXT_STATE server_first_direction\n");
        }    
        else if(server_message.message_type==notify_first_distance)
        {
          GO_NEXT_STATE(server_first_distance);
          printf("GO_NEXT_STATE notify_first_distance\n");
        }             
        else if(server_message.message_type==notify_second_direction)
        {
          GO_NEXT_STATE(server_second_direction);
          printf("GO_NEXT_STATE server_second_direction\n");
        }     
        else if(server_message.message_type==notify_getting_alt)
        {
          GO_NEXT_STATE(server_getting_alt);
          printf("GO_NEXT_STATE server_getting_alt\n");
        }              
        else if(server_message.message_type==notify_adjust_alt)
        {
          GO_NEXT_STATE(server_adjust_alt);
          printf("GO_NEXT_STATE server_adjust_alt\n");
        }     
        else if(server_message.message_type==notify_third_direction)
        {
          GO_NEXT_STATE(server_third_direction);
          printf("GO_NEXT_STATE server_third_direction\n");
        }         
        else if(server_message.message_type==notify_get_close1)
        {
          GO_NEXT_STATE(server_get_close1);
          printf("GO_NEXT_STATE server_get_close1\n");
        }        
        else if(server_message.message_type==notify_get_close2)
        {
          GO_NEXT_STATE(server_get_close2);
          printf("GO_NEXT_STATE server_get_close2\n");
        }   
        else if(server_message.message_type==notify_get_close3)
        {
          GO_NEXT_STATE(server_get_close3);
          printf("GO_NEXT_STATE server_get_close3\n");
        }           
        else if(server_message.message_type==notify_get_close4)
        {
          GO_NEXT_STATE(server_get_close4);
          printf("GO_NEXT_STATE server_get_close4\n");
        }      
        else if(server_message.message_type==notify_connect_cmp)
        {
          GO_NEXT_STATE(server_connected_state);
          printf("GO_NEXT_STATE server_connected_state\n");          
        }
        else if(server_message.message_type==notify_failue)
        {
          GO_NEXT_STATE(server_adjust_failue);
          printf("GO_NEXT_STATE server_adjust_failue\n");
        }
        else if(server_message.message_type==notify_leave)
        {
          GO_NEXT_STATE(server_leave);
          printf("GO_NEXT_STATE server_leave\n");
        }
        else if(server_message.message_type==notify_leave_complete)
        {
          GO_NEXT_STATE(server_recover);
          printf("GO_NEXT_STATE server_recover\n");
        }
        else if(server_message.message_type==notify_try_lock)
        {
          GO_NEXT_STATE(server_try_lock);
          printf("GO_NEXT_STATE server_try_lock\n");
        }       
      }
      break;    

      case server_recover_sendout_state:
      {
        if(server_message.message_type==notify_back_cmp)
        {
          GO_NEXT_STATE(server_initial_state);
          printf("GO_NEXT_STATE server_initial_state\n");
        }          
        else if(server_message.message_type==notify_leave)
        {
          GO_NEXT_STATE(server_leave);
          printf("GO_NEXT_STATE server_leave\n");
        }

      }
      break;     
      
      case server_recover:
      {
        if(server_message.message_type==notify_back_cmp)
        {
          GO_NEXT_STATE(server_recover_complete);
          printf("GO_NEXT_STATE server_recover_complete\n");
        }                  
      }
      break;
      
      default:
      {
        printf("handle_arm_message unexpected default\n");
      }
    }
  }
  else
    printf("no arm message\n");
}


/*
 * server
 *
 * 主 TCP 服务器线程函数：
 * - 创建监听 socket
 * - 接受客户端连接
 * - 持续读取客户端数据并解析成 Client_Message
 * - 调用 handle_client_message 处理逻辑
 * - 将响应发送回客户端
 * - 定期调用 handle_arm_message 处理来自机械臂状态机的回调状态更新
 */
void* server()
{
  int sock,new_sock;
  struct sockaddr_in my_addr,client_addr;
  int len;
  char buf[100];
  int resp = 0;
  
  struct timeval tm;
  int asynflag = 1;
  sem_init(&message_producer,0,1);
  sem_init(&message_customer,0,0);

  if( ( sock=socket(AF_INET,SOCK_STREAM,0 ) )<0)
  {
    perror("socket create error!\n");
    exit(1);
  }
  memset(&my_addr,0,sizeof(my_addr));
  my_addr.sin_family=AF_INET;
  my_addr.sin_port=htons(PORT);
  my_addr.sin_addr.s_addr=INADDR_ANY;
  if ( bind( sock,(struct sockaddr*)&my_addr,sizeof(my_addr) )==-1 )
  {
    perror("bind error!\n");
    exit(1);
  }
  if(listen(sock,5)<0)
  {
    perror ("listen error!\n");
    exit(1);
  }
//  g_server_state = server_wait_adjust;
  g_server_state = server_initial_state;
  len=sizeof(struct sockaddr);
//ioctl(sock,FIONBIO,&asynflag);//accept异步
  printf("wait for accept:\n");
  if( ( new_sock=accept(sock,(struct sockaddr*)&client_addr,&len ) )<0 )
  {
    printf ("accept error!\n");
    exit(1);
  }
  else
  {
    printf("server: get connection from %s,port %d socket %d \n",inet_ntoa(client_addr.sin_addr),ntohs(client_addr.sin_port),new_sock);
  }
/*
  if (-1==setsockopt(new_sock, SOL_SOCKET, SO_RCVTIMEO, &tm, sizeof(tm)))
  {
    printf("set time error\n");
  }
*/
  while (1)
  {
    printf("***********1 time more\n");
    tm.tv_sec = 5;   //5秒超时
    tm.tv_usec = 0;  //微秒
    
    if (-1==setsockopt(new_sock, SOL_SOCKET, SO_RCVTIMEO, &tm, sizeof(tm)))
    {
      printf("set time error\n");
    }
    
    printf("wait socket receive......\n");
    len=recv(new_sock,buf,99,0);
    if(len<0)
    {
      printf("no data received!\n");
      sleep(5);
      handle_arm_message();
      continue;
//    exit(1);
    }
    else if(len == 0)
    {
      printf("the client quit!\n");

          //accept可以超时
          
          tm.tv_sec = 5;   //5秒超时
          tm.tv_usec = 0;  //微秒
          
          //if (-1==setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tm, sizeof(tm)))
          //{
           // printf("set time error\n");
          //}
          
         
      if( ( new_sock=accept(sock,(struct sockaddr*)&client_addr,&len ) )<0 )
      {
        printf ("accept error!\n");
      //  exit(1);
      }
      handle_arm_message();
      continue;
    }
    else
    {
      buf[len]='\0';
      printf("rec len is %d\n",len);
      if(strncmp(buf,"type",4))
      {
        printf("strncmp quit\n");
        continue;
      }
      else
      {
        printf("strncmp success\n");
      }
      char *ptr;
      printf("receive message: %s\n",buf);
      struct Client_Message client_message;
      client_message.type = atoi(buf+4);
      if(client_message.type == move_request)
      {
        client_message.x_coor = strtod(buf+12,&ptr);
        client_message.y_coor = strtod(ptr+7,&ptr);
        client_message.z_coor = strtod(ptr+7,&ptr);
      }
      else if(client_message.type == coor_response)
      {
        client_message.x_coor = strtod(buf+12,&ptr);
        client_message.y_coor = strtod(ptr+7,&ptr);
        client_message.z_coor = strtod(ptr+7,&ptr);
//        client_message.pos = atoi(ptr+4);
//        printf("pos %d\n",client_message.pos);
      }
      else if(client_message.type == position_response)
      {
        strtol(buf+4,&ptr,10);
        client_message.x_pos = strtol(ptr+6,&ptr,10);
        client_message.y_pos = strtol(ptr+6,&ptr,10);
        client_message.width = strtol(ptr+6,&ptr,10);
        client_message.height = strtol(ptr+7,&ptr,10);
        printf("client_message.x_pos %d,y_pos %d,%d,%d\n",client_message.x_pos,client_message.y_pos,client_message.width,client_message.height);
      }      
      else if(client_message.type == gps_request)
      {
        client_message.gps_port = strtol(buf+11,&ptr,10);
        strcpy(client_message.gps_ip, ptr+3);
        printf("要连接的地址是 %s 长度%d port %d\n",client_message.gps_ip,strlen(client_message.gps_ip),client_message.gps_port);
      }

      if(client_message.type==pause_request)
      {
        g_pause_flag = true; 
        resp = rsp_client_received;
      }
      else if((client_message.type == coor_response)&&(fabs(client_message.x_coor)<0.001)&&(fabs(client_message.y_coor)<0.001)&&(fabs(client_message.z_coor)<0.001))  //处理坐标为0的消息，2023.10.20傅鑫添加
      {
        resp = rsp_client_received;
        write_log(g_p_file, "%s\n", "x_coor == 0, y_coor == 0, z_coor == 0 detected");
      }
      else
      {
        handle_client_message(client_message,&resp);  //后面加客户端消息处理
      }
      
      sprintf(buf,"resp%d",resp);
      //sleep(30);
      if (-1==setsockopt(new_sock, SOL_SOCKET, SO_SNDTIMEO, &tm, sizeof(tm)))
      {
        printf("set time error\n");
      }      
      if ( send(new_sock,buf,strlen(buf),0 ) <0 )
      {
        printf("send data to client failed\n");
      }
      else
      {
        printf("send data to client success %s\n",buf);
      }      
    }
    handle_arm_message(); //同上
    sprintf(buf,"%d",100);
  }
  close(sock);
  close(new_sock);
}
