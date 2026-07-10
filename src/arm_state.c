/*
 * src/arm_state.c
 *
 * 机械臂状态机实现文件。
 * 该模块维护当前机械臂执行状态、全局控制变量以及事件驱动的状态转换逻辑。
 */
#include "arm_state.h"
#include "log.h"
#include "can_control.h"
#include <math.h>

/* 当前机械臂状态 */
enum Arm_State g_arm_state = arm_unknown_state;

/* 事件丢失/位置失效统计 */
int g_count_position_lost = 0;

/* 机械臂2目标角度、目标高度差、三维距离等全局参数 */
double g_arm2_AB_angle = 0.0;
double g_alt_gap = 0.0;
volatile double g_distance_3d = 0.0;
double g_accurate_alt = 0.0;
double g_target_alt = 0.0;

/* 多轮微调状态标志位 */
int g_flag = 0;
int g_alt_flag = 0;
bool g_need_lock_flag = false;
int g_close4_flag = 0;
int g_lock_flag1 = 0;
int g_lock_flag2 = 0;
int g_left_right_num = 0;

#define SET_NEXT_STATE(new_state) g_arm_state = new_state

int handle_arm_event(struct Arm_Event *arm_event)
{
  /*
   * 机械臂状态机说明：
   * - arm_unknown_state: 初始状态，收到请求后检查倾斜、姿态和机械臂是否可动作，
   *   若条件满足则进入 arm_initial_state 并启动 arm12 预备动作。
   * - arm_initial_state: arm12 完成后，开始 arm1 的运动并等待 arm12_cmp_event。
   * - arm_above_ship_state: arm1 到位后开始 arm2 的运动；如果发生失败，则进入 RTK 问题状态。
   * - arm1_ready_state: arm2 到位后开始 arm3 的运动；如果发生失败，则进入 RTK 问题状态。
   * - arm2_ready_state: arm3 到位后进入位置调整阶段。
   * - arm_wait_adjust: 处理视觉定位结果，并根据 x/y 坐标进入第一轮方向修正。
   * - arm_first_direction / arm_first_distance / arm_second_direction:
   *   逐步调整方向和远近，使目标进入相机检测区域并接近目标。
   * - arm_getting_alt / arm_adjust_alt / arm_third_direction:
   *   获取高度差、调整高度并进行第三次方向校正。
   * - arm_get_close1 / arm_get_close1_lr / arm_get_close2 / arm_get_close3 / arm_get_close4:
   *   连续靠近目标并保持位置，为锁定阶段准备。
   * - arm_try_lock: 根据高度和距离判断是否满足锁定条件，触发 arm4 对接。
   * - arm4_ready_state / arm_start_back_state / arm_on_leave:
   *   对接完成后开始回收，使用视觉判断是否脱离并通知服务器。
   * - arm4_back_state / arm3_back_state / arm2_back_state / arm_recovered:
   *   依次回退机械臂直至恢复初始状态。
   * - arm_incline1_issue / arm_incline2_issue / arm_RTK_issue / arm_pose_issue:
   *   异常问题状态，只能通过 reset_event 返回 arm_unknown_state。
   */
  printf("state %d, message type %d\n", g_arm_state, arm_event->event_type);
  switch (g_arm_state)
  {
    /*
     * arm_unknown_state: 程序起始与空闲状态，等待外部请求开始任务。
     * 如果接收到 request_received_event，则计算目标角度/距离并检查系统环境。
     */
    case arm_unknown_state:
    {
      if (arm_event->event_type == request_received_event)
      { 
        g_arm2_AB_angle = calc_arm2_AB_rad(arm_event->x_coor,arm_event->y_coor);
        g_alt_gap = arm_event->z_coor;
        g_distance_3d = sqrt(squart(arm_event->x_coor)+squart(arm_event->y_coor)+squart(arm_event->z_coor+ARM_COMP));
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "coor",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
 
        if (check_incline1() == false)
        {
          SET_NEXT_STATE(arm_incline1_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_incline1_issue;
          send_message(server_message); //send feedback to server
        }
        else if (check_incline2() == false)
        {
          SET_NEXT_STATE(arm_incline2_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_incline2_issue;
          send_message(server_message); //send feedback to server
        }
        else if(check_arms()==false)
        {
          SET_NEXT_STATE(arm_pose_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_pose_issue;
          send_message(server_message); //send feedback to server
        }
        else
        {
          SET_NEXT_STATE(arm_initial_state);
          struct Server_Message server_message;
          server_message.message_type = notify_start_move_arm12;
          send_message(server_message); //send feedback to server
          move_arm12();
        }
      }
    }
    break;


    /*
     * arm_initial_state: arm12 预备动作完成后进入此状态，
     * 继续启动 arm1 并等待完成信号。
     */
    case arm_initial_state:
    {
      if (arm_event->event_type == arm12_cmp_event)
      {
        SET_NEXT_STATE(arm_above_ship_state);
        struct Server_Message server_message;
        server_message.message_type = notify_start_move_arm1;
        send_message(server_message); //send feedback to server
        move_arm1();
      }
      //else if (arm_event->event_type == arm_fail_event)
      //{
      //  SET_NEXT_STATE(arm_encounter_issue);
      //  struct Server_Message server_message;
      //  server_message.message_type = notify_RTK_issue;
      //  send_message(server_message); //send feedback to server
      //}
      else if(arm_event->event_type == reset_event)
      {
        SET_NEXT_STATE(arm_unknown_state);
      }      
    }
    break;

    case arm_above_ship_state:
    {
      if (arm_event->event_type == arm1_cmp_event)
      {
        SET_NEXT_STATE(arm1_ready_state);
        struct Server_Message server_message;
        server_message.message_type = notify_start_move_arm2;
        send_message(server_message); //send feedback to server
        move_arm2();
      }
      else if (arm_event->event_type == arm_fail_event)
      {
        SET_NEXT_STATE(arm_encounter_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server
      }
    }
    break;

    case arm1_ready_state:
    {
      if (arm_event->event_type == arm2_cmp_event)
      {
        SET_NEXT_STATE(arm2_ready_state);
        struct Server_Message server_message;
        server_message.message_type = notify_start_move_arm3;
        send_message(server_message); //send feedback to server
        move_arm3();
      }
      else if (arm_event->event_type == arm_fail_event)
      {
        SET_NEXT_STATE(arm_encounter_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server        
      }
    }
    break;
   
    case arm2_ready_state:
    {
      if (arm_event->event_type == arm3_cmp_event)
      {
        SET_NEXT_STATE(arm_wait_adjust);
        struct Server_Message server_message;
        server_message.message_type = notify_adjusting;
        send_message(server_message); //send feedback to server
      }
      else if (arm_event->event_type == arm_fail_event)
      {
        SET_NEXT_STATE(arm_encounter_issue);
        struct Server_Message server_message;
        server_message.message_type = notify_RTK_issue;
        send_message(server_message); //send feedback to server        
      }
    }
    break;
  
    /*
     * arm_wait_adjust: 目标已进入视觉视野，开始位置调整。
     * 根据目标在图像中的 x 坐标决定是否先调整方向或继续等待。
     */
    case arm_wait_adjust:
    {
      if(arm_event->event_type == position_event)
      {
        //如果目标在前方
        if((arm_event->x_pos+arm_event->width/2)<640)
        {
          printf("arm_wait_adjust,position %d,%d\n",arm_event->x_pos,arm_event->y_pos); 
          SET_NEXT_STATE(arm_first_direction);
          struct Server_Message server_message;
          server_message.message_type = notify_first_direction;
          send_message(server_message); //send feedback to server          
        }
        else
        {
          printf("收外臂,将目标放到相机X坐标前方\n");
          can_write(2);
          delay(300);
          can_write_clear();
          struct Server_Message server_message;
          server_message.message_type = notify_wait_adjust;
          send_message(server_message); //send feedback to server                  
        }
      }
      else if(arm_event->event_type == position_lost_event)
      {
        if(g_count_position_lost<1)
        {
          printf("未测到方位,机械臂1回退\n");
          g_count_position_lost ++;
          struct Server_Message server_message;
          server_message.message_type = notify_wait_adjust;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          printf("尝试几次,依然无法找到目标\n");
          SET_NEXT_STATE(arm_encounter_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_failue;
          send_message(server_message); //send feedback to server        
        }
      }
    }
    break;

    case arm_first_direction:
    {
      if(arm_event->event_type == position_event)
      {
        //如果方向不正，调整一下方向，继续保持当前arm_first_direction状态
        //如果方向已摆正，去调整远近
        printf("arm_first_direction\n");
        if((arm_event->y_pos+arm_event->height/2-360)>10) //需要调整方向
        {
          if((arm_event->y_pos+arm_event->height/2)>360)
          {
            //机械臂左转
            printf("机械臂3左转\n");
            can_write(5);
            delay(300);
            can_write_clear();
            if(g_flag == 2) //如果之前做的右转
            {
              g_flag = 0; //重置标志
              printf("arm_first_direction重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_first_distance);
              struct Server_Message server_message;
              server_message.message_type = notify_first_distance;
              send_message(server_message); //send feedback to server   
            }
            else
            {
              g_flag = 1; //设置左转标志
              struct Server_Message server_message;
              server_message.message_type = notify_first_direction;
              send_message(server_message); //send feedback to server    
            }           
          }
          else
          {
            //机械臂右转
            printf("机械臂3右转\n");
            can_write(6);
            delay(300);
            can_write_clear();
            if(g_flag == 1) //如果之前做的左转
            {
              g_flag = 0; //重置标志
              printf("arm_first_direction重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_first_distance);
              struct Server_Message server_message;
              server_message.message_type = notify_first_distance;
              send_message(server_message); //send feedback to server   
            }
            else
            {
              g_flag = 2; //设置右转标志
              struct Server_Message server_message;
              server_message.message_type = notify_first_direction;
              send_message(server_message); //send feedback to server    
            }
          }
        }
        else
        {
          g_flag = 0; //重置标志
          SET_NEXT_STATE(arm_first_distance);
          struct Server_Message server_message;
          server_message.message_type = notify_first_distance;
          send_message(server_message); //send feedback to server                       
        }   
      }
      else if(arm_event->event_type == position_lost_event)
      {
        if(g_count_position_lost<1)
        {
          printf("未测到方位,机械臂1回退\n");
          g_count_position_lost ++;
          struct Server_Message server_message;
          server_message.message_type = notify_first_direction;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          printf("尝试几次,依然无法找到目标\n");
          g_flag = 0; //重置标志
          SET_NEXT_STATE(arm_encounter_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_failue;
          send_message(server_message); //send feedback to server        
        }
      }
    }
    break;

    case arm_first_distance:
    {
      if(arm_event->event_type == position_event)
      {
        //如果远近合适
        printf("arm_first_distance\n");
        if(abs(arm_event->x_pos+arm_event->width/2-640)>10) //需要调整远近
        {
          if((arm_event->x_pos+arm_event->width/2)>640)
          {
            //降机械臂1
            printf("降机械臂1\n");
            can_write(2);
            delay(300);
            can_write_clear();
            //sleep(1);
            if(g_flag == 2) //如果之前做的是升机械臂1
            {
              g_flag = 0; //重置标志
              printf("重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_second_direction);
              struct Server_Message server_message;
              server_message.message_type = notify_second_direction;
              send_message(server_message); //send feedback to server                 
            }
            else
            {
              g_flag = 1; //设置降机械臂1标志
              struct Server_Message server_message;
              server_message.message_type = notify_first_distance;
              send_message(server_message); //send feedback to server   
            }
          }
          else
          {          
            printf("升机械臂1\n");
            can_write(1);
            delay(300);
            can_write_clear();
            //sleep(1);
            if(g_flag == 1) //如果之前做的是降机械臂1
            {
              g_flag = 0; //重置标志
              printf("重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_second_direction);
              struct Server_Message server_message;
              server_message.message_type = notify_second_direction;
              send_message(server_message); //send feedback to server                 
            }            
            else
            {
              g_flag = 2; //设置升机械臂1标志
              struct Server_Message server_message;
              server_message.message_type = notify_first_distance;
              send_message(server_message); //send feedback to server    
            }
          } 
        }
        else  //不需要调远近
        {
          g_flag = 0; //重置标志
          SET_NEXT_STATE(arm_second_direction);
          struct Server_Message server_message;
          server_message.message_type = notify_second_direction;
          send_message(server_message); //send feedback to server                       
        }           
      }
      else if(arm_event->event_type == position_lost_event)
      {
        if(g_count_position_lost<1)
        {
          printf("未测到方位,机械臂1回退\n");
          g_count_position_lost ++;
          struct Server_Message server_message;
          server_message.message_type = notify_first_distance;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          printf("尝试几次,依然无法找到目标\n");
          g_flag = 0; //重置标志
          SET_NEXT_STATE(arm_encounter_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_failue;
          send_message(server_message); //send feedback to server        
        }
      }
    }
    break;    

    case arm_second_direction:
    {
      if(arm_event->event_type == position_event)
      {
        printf("arm_second_direction\n");
        if(abs(arm_event->y_pos+arm_event->height/2-360)>10) //需要调整方向
        {
          if((arm_event->y_pos+arm_event->height/2)>360)
          {
            //机械臂左转
            printf("第二次机械臂3左转\n");
            can_write(5);
            delay(300);
            can_write_clear();
            if(g_flag == 2) //如果之前做的右转
            {
              g_flag = 0; //重置标志
              printf("arm_second_direction重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_getting_alt);
              struct Server_Message server_message;
              server_message.message_type = notify_getting_alt;
              send_message(server_message); //send feedback to server   
            }
            else
            {
              g_flag = 1; //设置左转标志
              struct Server_Message server_message;
              server_message.message_type = notify_second_direction;
              send_message(server_message); //send feedback to server    
            }       
          }
          else
          {
            //机械臂右转
            printf("第二次机械臂3右转\n");
            can_write(6);
            delay(300);
            can_write_clear();
            if(g_flag == 1) //如果之前做的左转
            {
              g_flag = 0; //重置标志
              printf("arm_second_direction重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_getting_alt);
              struct Server_Message server_message;
              server_message.message_type = notify_getting_alt;
              send_message(server_message); //send feedback to server   
            }
            else
            {
              g_flag = 2; //设置右转标志
              struct Server_Message server_message;
              server_message.message_type = notify_second_direction;
              send_message(server_message); //send feedback to server    
            }
          }
          struct Server_Message server_message;
          server_message.message_type = notify_second_direction;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          g_flag = 0; //重置标志
          //如果方向摆正，进去等待取高度差
          SET_NEXT_STATE(arm_getting_alt);
          //SET_NEXT_STATE(arm_adjust_alt);
          struct Server_Message server_message;
          server_message.message_type = notify_getting_alt;
          //server_message.message_type = notify_adjust_alt;
          send_message(server_message); //send feedback to server                      
        }      
      }
      else if(arm_event->event_type == position_lost_event)
      {
        if(g_count_position_lost<1)
        {
          printf("未测到方位,机械臂1回退\n");
          g_count_position_lost ++;
          struct Server_Message server_message;
          server_message.message_type = notify_second_direction;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          printf("尝试几次,依然无法找到目标\n");
          g_flag = 0; //重置标志
          SET_NEXT_STATE(arm_encounter_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_failue;
          send_message(server_message); //send feedback to server        
        }
      }      
    }
    break;    

    case arm_getting_alt:
    {
      if(arm_event->event_type == coor_event)
      {
        //如果取到高度差，进入调节高度的状态。调节完高度，进入第三轮调节方向
        //if(true == get_accurate_alt())
        //{
        //  printf("获得高度 %f\n",arm_event->z_coor);
        //  g_target_alt = g_accurate_alt - (arm_event->z_coor - 0.57);
        //}
        g_target_alt = arm_event->z_coor;

        SET_NEXT_STATE(arm_adjust_alt);
        struct Server_Message server_message;
        server_message.message_type = notify_adjust_alt;
        send_message(server_message); //send feedback to server        
      }
      else if(arm_event->event_type == coor_lost_event)
      {
        if(g_count_position_lost<1)
        {
          printf("未测到坐标,机械臂1回退\n");
          g_count_position_lost ++;
          struct Server_Message server_message;
          server_message.message_type = notify_getting_alt;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          printf("尝试几次,依然无法找到目标\n");
          SET_NEXT_STATE(arm_encounter_issue);
          struct Server_Message server_message;
          server_message.message_type = notify_failue;
          send_message(server_message); //send feedback to server        
        }        
      }
    }
    break;   

    case arm_adjust_alt:
    {
      if(arm_event->event_type == coor_event)
      {
        //差距小于2厘米时：进行第三次方向对正
        //差距大于2厘米时：如果当前高度高于目标高度，并且识别目标范围内包含图片中心，降内臂;如果识别目标在图片中心左侧，降内臂；如果识别目标在图片中心右侧，降外臂；
        //差距大于2厘米时：如果当前高度低于目标高度，并且识别目标范围内包含图片中心，升内臂;如果识别目标在图片中心左侧，升外臂；如果识别目标在图片中心右侧，升内臂；
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "arm_adjust_alt",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
        //get_accurate_alt();
        if ((arm_event->z_coor>=(INTEL_Z+0.02))&&( g_alt_flag == 1))
        { 
          write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "arm_adjust_alt abs",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
          //高度到位，进行第三次方向对正。
          SET_NEXT_STATE(arm_third_direction);
        //  arm_event->event_type = arm12_cmp_event;
        //  send_event(arm_event);
          g_alt_flag = 0;
          struct Server_Message server_message;
          server_message.message_type = notify_third_direction;
          send_message(server_message); //send feedback to server     
        }
        else if(arm_event->z_coor >= (INTEL_Z+0.02))  //当前高度高于目标高度
        {
          if(arm_event->x_coor>(-0.20)) //相机中心15厘米以内，降内臂
          {
            printf("为降低高度：降内臂\n");
            //can_write(2);
            //delay(300);
            if(arm_event->z_coor>(INTEL_Z+0.15))
            {
              can_write(3); 
              delay(500);//傅鑫2023/10/10，改为降内臂            
              can_write_clear();
            }
            else
            {
              can_write(3); 
              delay(300);//傅鑫2023/10/10，改为降内臂            
              can_write_clear();
            }

            //sleep(1);
          }
          else
          {
            printf("偏离相机中心20厘米,抬外臂靠近\n");
            can_write(1);
            delay(200); //傅鑫2023/10/10，改为抬外臂
            can_write_clear();
          }
          struct Server_Message server_message;
          server_message.message_type = notify_adjust_alt;
          send_message(server_message); //send feedback to server            
        }
        else  //当前高度低于目标高度
        {
          g_alt_flag = 1; //调整高度标志

          if(arm_event->x_coor<0)
          {
            printf("为抬升高度：升内臂\n");
            can_write(4);
            delay(150);
            can_write_clear();
            //sleep(1);
          }
          else
          {
            printf("距离过近，收外臂\n");
            can_write(2);
            delay(200);
            can_write_clear();
            //sleep(1);
          }
          struct Server_Message server_message;
          server_message.message_type = notify_adjust_alt;
          send_message(server_message); //send feedback to server     
        }
      }
    }
    break;   

    case arm_third_direction:
    {

      if(arm_event->event_type == position_event)
      {
        printf("arm_third_direction\n");
        if(abs(arm_event->y_pos+arm_event->height/2-360)>10) //需要调整方向
        {
          if((arm_event->y_pos+arm_event->height/2)>360)
          {
            //机械臂左转
            printf("第三次机械臂3左转\n");
            can_write(5);
            delay(100);
            can_write_clear();
            if(g_flag == 2) //如果之前做的右转
            {
              g_flag = 0; //重置标志
              printf("arm_third_direction重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_get_close1);
              struct Server_Message server_message;
              server_message.message_type = notify_get_close1;
              send_message(server_message); //send feedback to server   
            }
            else
            {
              g_flag = 1; //设置左转标志
              struct Server_Message server_message;
              server_message.message_type = notify_third_direction;
              send_message(server_message); //send feedback to server    
            }       
          }
          else
          {
            //机械臂右转
            printf("第三次机械臂3右转\n");
            can_write(6);
            delay(100);
            can_write_clear();
            if(g_flag == 1) //如果之前做的左转
            {
              g_flag = 0; //重置标志
              printf("arm_third_direction重置标志生效,避免死循环\n");
              SET_NEXT_STATE(arm_get_close1);
              struct Server_Message server_message;
              server_message.message_type = notify_get_close1;
              send_message(server_message); //send feedback to server   
            }
            else
            {
              g_flag = 2; //设置右转标志
              struct Server_Message server_message;
              server_message.message_type = notify_third_direction;
              send_message(server_message); //send feedback to server    
            }
          } 
        }
        else
        {
          //如果方向摆正，进入arm_get_close1
          g_flag = 0; //重置标志
          SET_NEXT_STATE(arm_get_close1);
          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server                      
        }      
      }
    }
    break;   

    case arm_get_close1:
    {
      if(arm_event->event_type == coor_event)
      {
        //write_log(g_p_file, "%s [%s: %d] %s\n", __FILE__, __func__, __LINE__, "main() start");
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "get close 1:coor_event",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
        if(arm_event->x_coor<0.22) //在x_coor=20厘米前，不停凑近。考虑改为0.28~0.3，提高左右对齐的精度（傅鑫20231102）
        {
          //if(arm_event->y_coor>0.005) //如果右偏超过2厘米，左转微调一次
          if(arm_event->y_coor>0.005) //左转补偿
          {
            //机械臂左转
            printf("左转微调一次\n");      
            if(arm_event->y_coor>0.015)
            {
              can_write(5);
              delay(60);
              can_write_clear();  
            }     
            else if(arm_event->y_coor>0.01)
            {
              can_write(5);
              delay(55);
              can_write_clear();  
            } 
            else
            {
              can_write(5);
              delay(50);
              can_write_clear();  
            }
         
            //delay(500);
          }
          //else if(arm_event->y_coor< -0.005) //右转微调一次
          else if(arm_event->y_coor< -0.005) //右转修正
          {
            //机械臂右转
            printf("右转微调一次\n");
            if(arm_event->y_coor< -0.015)
            {
              can_write(6);
              delay(60);
              can_write_clear();
            }
            else if(arm_event->y_coor< -0.01)
            {
              can_write(6);
              delay(55);
              can_write_clear();
            }
            else
            {
              can_write(6);
              delay(50);
              can_write_clear();
            }

            //delay(500);
          }
          if(arm_event->z_coor<INTEL_Z) //垂直高度过近，抬外臂接近。
          {
            printf("抬外臂接近arm_get_close1\n");          
            if(arm_event->x_coor<0)  //如果距离够远，步幅大一些
            {
              can_write(1);
              delay(160);
              can_write_clear();  
            }
            else
            {
              can_write(1);
              delay(80);
              can_write_clear();          
            }

          }       
          else
          {
            printf("降内臂接近arm_get_close1\n");          
            can_write(3);
            delay(80);
            can_write_clear();            
            //delay(500);
          }   
          if(arm_event->x_coor>0.18) //为左右调整精确，这里多等待一段时间，让输油臂更稳定
          {
            delay(3000);
          }
          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server    
        }
        else  
        {
          /*
          if(arm_event->y_coor< -0.02)  //傅鑫11月9日添加，右转避开右侧卡爪
          {
              can_write(6);
              delay(60);
              can_write_clear();
          }
          */
          SET_NEXT_STATE(arm_get_close1_lr);          
          printf("尝试进一步左右调整\n");
          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server  
        }
      }
    }
    break;   

    case arm_get_close1_lr:
    {
      if(arm_event->event_type == coor_event)
      {        
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "arm_get_close1_lr:coor_event",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
        if(arm_event->x_coor>0.28)  //左右调整可能由于遮挡不准，收外臂
        {
          can_write(2);
          delay(80);
          can_write_clear();       
          delay(3000);    

          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server  
        }
        //else if(((g_left_right_num > 5) && (arm_event->y_coor >0)) || ((arm_event->y_coor>=-0.005)&&(arm_event->y_coor<=0.005)) )
        else if(((g_left_right_num > 5) && (arm_event->y_coor >0.01)) || ((arm_event->y_coor>=0.005)&&(arm_event->y_coor<=0.015)) )
        {
          SET_NEXT_STATE(arm_get_close2);          
          printf("左右调整结束\n");
          g_left_right_num = 0;
          struct Server_Message server_message;
          server_message.message_type = notify_get_close2;
          send_message(server_message); //send feedback to server    
        }
        //else if(arm_event->y_coor>0.005) //左转补偿
        else if(arm_event->y_coor>0.015) //左转补偿
        {
          //机械臂左转
          printf("left_right状态 左转微调一次\n");      
          can_write(5);
          delay(50);  //考虑改为60，增大左转力度，避免左转无力，无法避开卡爪。傅鑫11.13
          can_write_clear();     
          delay(3000);
          g_left_right_num++;

          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server  
        }     
        //else if(arm_event->y_coor< -0.005) //右转修正
        else if(arm_event->y_coor< 0.005) //右转修正
        {
          //机械臂右转
          printf("left_right状态 右转微调一次\n");
          can_write(6);
          delay(50);
          can_write_clear();     
          delay(3000);
          g_left_right_num++;

          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server          
        } 
        else
        {
          write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "arm_get_close1_lr:不应运行到这里",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
          struct Server_Message server_message;
          server_message.message_type = notify_get_close1;
          send_message(server_message); //send feedback to server   
        }
      }
    }
    break;

    case arm_get_close2:
    {
      if(arm_event->event_type == coor_event)
      {
        //write_log(g_p_file, "%s [%s: %d] %s\n", __FILE__, __func__, __LINE__, "main() start");
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "get close 2:coor_event",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
        if(arm_event->x_coor<0.30) //在x_coor=20厘米前，不停凑近。
        {
          //if((arm_event->z_coor<INTEL_Z) || (g_need_lock_flag == true)) //垂直高度过近，抬外臂接近。
          if(arm_event->z_coor<INTEL_Z)
          {
            printf("抬外臂接近arm_get_close2\n");            
            can_write(1);
            delay(100);
            can_write_clear();          
            //delay(500);
          }       
          else
          {
            printf("降内臂接近arm_get_close2\n");          
            can_write(3);
            delay(80);
            can_write_clear();            
            //delay(500);
          }   
          //SET_NEXT_STATE(arm_get_close3);  
          struct Server_Message server_message;
          server_message.message_type = notify_get_close2;
          send_message(server_message); //send feedback to server    
        }
        else
        {
          SET_NEXT_STATE(arm_get_close3);  
          struct Server_Message server_message;
          server_message.message_type = notify_get_close3;
          send_message(server_message); //send feedback to server             
        }
        /*
        else if (arm_event->z_coor < (INTEL_Z-0.008)) //如果没有lock所需的高度差
        {
          g_need_lock_flag = true;
          printf("抬高内臂和外臂,获得lock所需高度差\n");   
          can_write(4);
          delay(80);
          can_write_clear();     
          can_write(1);
          delay(80);
          can_write_clear();   
          struct Server_Message server_message;
          server_message.message_type = notify_get_close2;
          send_message(server_message); //send feedback to server    
        }
        else  //
        {
          g_need_lock_flag = false;
          SET_NEXT_STATE(arm_try_lock);          
          printf("尝试锁定\n");
          struct Server_Message server_message;
          server_message.message_type = notify_try_lock;
          send_message(server_message); //send feedback to server  
        }
        */
      }
    }
    break;   

    case arm_get_close3:
    {
      if(arm_event->event_type == coor_event)
      {
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "get close 3:coor_event",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
        if (arm_event->z_coor < (INTEL_Z+0.04)) //如果没有lock所需的高度差
        {
          printf("抬高内臂,获得lock所需高度差\n");   
          can_write(4);
          delay(80);
          can_write_clear();
          struct Server_Message server_message;
          server_message.message_type = notify_get_close3;
          send_message(server_message); //send feedback to server  
        }
        else  //
        {
          //g_need_lock_flag = false;
          SET_NEXT_STATE(arm_get_close4);          
          printf("进入arm_get_close4\n");
          struct Server_Message server_message;
          server_message.message_type = notify_get_close4;
          send_message(server_message); //send feedback to server  
        }   
      }
    }
    break;

    case arm_get_close4:
    {
      if(arm_event->event_type == coor_event)
      {      
         write_log(g_p_file, "%s,x:%f,y:%f,z:%f\n", "get close 4:coor_event",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
        //if ((arm_event->x_coor > 0.445) || (arm_event->x_coor > 0.42 && arm_event->z_coor > (INTEL_Z+0.065)))
        if ((arm_event->x_coor > 0.41)||(g_close4_flag>5) )
        {
          //g_need_lock_flag = false;
          can_write(1);
          delay(80);
          can_write_clear();
          delay(500);
          can_write(1);
          delay(80);
          can_write_clear();
          g_close4_flag = 0;//标志清零
          SET_NEXT_STATE(arm_try_lock);          
          printf("尝试锁定\n");
          struct Server_Message server_message;
          server_message.message_type = notify_try_lock;
          send_message(server_message); //send feedback to server  
        }   
        else //需要不停抬外臂，这个条件需要避免死锁
        {
          printf("lock前不停抬外臂\n");   
          if(arm_event->z_coor>(INTEL_Z+0.10))   //解决半载时，高度过高问题
          {
            printf("降内臂降高度arm_get_close4\n");          
            can_write(3);
            delay(60);
            can_write_clear();      
          }
          else
          {
            can_write(1);
            delay(80);
            can_write_clear();
          }

          if(arm_event->x_coor > 0.35)
          {
            g_close4_flag++;
          }
          struct Server_Message server_message;
          server_message.message_type = notify_get_close4;
          send_message(server_message); //send feedback to server  
        }
      }
    }
    break;

    case arm_try_lock:
    {
      if(arm_event->event_type == coor_event)
      {
        //write_log(g_p_file, "%s [%s: %d] %s\n", __FILE__, __func__, __LINE__, "main() start");
        write_log(g_p_file, "%s,x:%f,y:%f,z:%f,g_lock_flag1:%d,g_lock_flag2:%d\n", "try lock:coor_event",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor,g_lock_flag1,g_lock_flag2);
        if((arm_event->z_coor<(INTEL_Z-0.01)&&g_lock_flag2>2)||g_lock_flag1>7||g_lock_flag2>4) //符合锁定条件，尝试去lock。
        {
          move_arm4();
          SET_NEXT_STATE(arm4_ready_state);          
          printf("对接完成\n");
          g_lock_flag1 = 0;
          g_lock_flag2 = 0;
          struct Server_Message server_message;
          server_message.message_type = notify_connect_cmp;
          send_message(server_message); //send feedback to server  
        }
        else  //
        {
          printf("降内臂接近\n");          
          can_write(3);
          delay(80);
          can_write_clear();       
          if(arm_event->z_coor<(INTEL_Z+0.08))  
          {
            g_lock_flag1++;
          }   
          if(arm_event->z_coor<(INTEL_Z+0.03))
          {
            g_lock_flag2++;
          }
          struct Server_Message server_message;
          server_message.message_type = notify_try_lock;
          send_message(server_message); //send feedback to server    
        }
      }
    }
    break;   

    case arm4_ready_state:
    {
      if (arm_event->event_type == recover_received_event)
      { 
        g_arm2_AB_angle = calc_arm2_AB_rad(arm_event->x_coor,arm_event->y_coor);
        SET_NEXT_STATE(arm_start_back_state);
        printf("收回抓手\n");   
        back_arm4();         
      }
    }
    break;
  
    case arm_start_back_state:
    {
      if (arm_event->event_type == arm4_backed_event)
      {
        SET_NEXT_STATE(arm_on_leave);
        struct Server_Message server_message;
        server_message.message_type = notify_leave;
        send_message(server_message); //send feedback to server   
      }
    }
    break;

    case arm_on_leave:
    {
      if (arm_event->event_type == coor_event)
      {
        if(arm_event->x_coor >(-0.3)) //未脱离
        {
          printf("通过视觉收外臂进行脱离\n");
          write_log(g_p_file, "%s,arm_event->x_coor %f,arm_event->y_coor %f,arm_event->z_coor %f\n", "记录脱离数据",arm_event->x_coor,arm_event->y_coor,arm_event->z_coor);
          if(arm_event->z_coor<(INTEL_Z-0.12))
          {
            write_log(g_p_file, "%s,arm_event->z_coor %f\n", "防止砸到甲板,抬高内臂",arm_event->z_coor);
            can_write(4);
            delay(80);
            can_write_clear();
          }
          else
          {
            can_write(2);
            delay(100);
            can_write_clear();
            if(arm_event->x_coor >(0.38))
            {
              write_log(g_p_file, "%s,arm_event->z_coor %f\n", "抬高内臂以脱离卡爪",arm_event->z_coor);
              can_write(4);
              delay(100);
              can_write_clear();              
            }
          }
 
          delay(1000);
          struct Server_Message server_message;
          server_message.message_type = notify_leave;
          send_message(server_message); //send feedback to server 
        }
        else //已脱离
        {
          printf("外臂已经脱离\n");
          SET_NEXT_STATE(arm4_back_state);          
          struct Server_Message server_message;
          server_message.message_type = notify_leave_complete;
          send_message(server_message); //send feedback to server   
          back_arm3();
        }
      }
    }
    break;


    case arm4_back_state:
    {
      if (arm_event->event_type == arm3_backed_event)
      {
        SET_NEXT_STATE(arm3_back_state);
        back_arm2();
      }
    }
    break;

    case arm3_back_state:
    {
      if (arm_event->event_type == arm2_backed_event)
      {
        SET_NEXT_STATE(arm2_back_state);
        back_arm1();
      }
      else
      {
        //REPORT (ERROR);
      }
    }
    break;
   
    case arm2_back_state:
    {
      if (arm_event->event_type == arm1_backed_event)
      {
        SET_NEXT_STATE(arm_recovered);
        struct Server_Message server_message;
        server_message.message_type = notify_back_cmp;
        send_message(server_message); //send feedback to server
      }
      else
      {
        //REPORT (ERROR);
      }
    }
    break;
  
    case arm_recovered:
    {
      if (arm_event->event_type == reset_event)
      {
        SET_NEXT_STATE(arm_unknown_state);
      }
    }
    break;

    case arm_incline1_issue:
    {
      if (arm_event->event_type == reset_event)
      {
        SET_NEXT_STATE(arm_unknown_state);
      }
    }
    break;    

    case arm_incline2_issue:
    {
      if (arm_event->event_type == reset_event)
      {
        SET_NEXT_STATE(arm_unknown_state);
      }
    }
    break;   
    
    case arm_RTK_issue:
    {
      if (arm_event->event_type == reset_event)
      {
        SET_NEXT_STATE(arm_unknown_state);
      }
    }
    break;   

    case arm_pose_issue:
    {
      if (arm_event->event_type == reset_event)
      {
        SET_NEXT_STATE(arm_unknown_state);
      }
    }
    break;       
  }
  return 0;
}


