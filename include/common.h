#ifndef COMMON_H
#define COMMON_H

#include <semaphore.h>
#include <stdbool.h>
#include <stdio.h>

extern FILE *g_p_file;
extern FILE *g_p_radar_file;
extern sem_t event_producer, event_customer;

enum Arm_State 
{
  arm_unknown_state,
  arm_initial_state,
  arm_above_ship_state,
  arm1_ready_state,
  arm2_ready_state,
  arm3_ready_state,
  arm4_ready_state,
  arm_start_back_state,
  arm4_back_state,
  arm3_back_state,
  arm2_back_state,
  arm1_back_state,
  arm_encounter_issue,
  arm_wait_adjust,
  arm_first_direction,
  arm_first_distance,
  arm_second_direction,
  arm_getting_alt,
  arm_adjust_alt,
  arm_third_direction,
  arm_get_close1,
  arm_get_close2,
  arm_get_close3,
  arm_get_close4,
  arm_try_lock,
  arm_on_leave,
  arm_recovered,
  arm_RTK_issue,
  arm_incline1_issue,
  arm_incline2_issue,
  arm_pose_issue,
  arm_get_close1_lr
};

enum Arm_Event_Type
{
  request_received_event,
  arm12_cmp_event,
  arm1_cmp_event,
  arm2_cmp_event,
  arm3_cmp_event,
  arm4_cmp_event,
  recover_received_event,
  arm4_backed_event,
  arm3_backed_event,
  arm2_backed_event,
  arm1_backed_event,
  arm_fail_event,
  position_event,
  coor_event,
  position_lost_event,
  coor_lost_event,
  arm_alt, //暂时未使用这个事件
  arm_fail_for_RTK_event, //暂时未在main的主循环里处理这个事件
  arm_fail_for_incline1_event, //暂时未在main的主循环里处理这个事件
  arm_fail_for_incline2_event, //暂时未在main的主循环里处理这个事件
  reset_event
};

struct Arm_Event
{
  enum Arm_Event_Type event_type;
  double x_coor;
  double y_coor;
  double z_coor;
  int x_pos;
  int y_pos;
  int width;
  int height;
};

bool get_event(struct Arm_Event *p_arm_event);

bool send_event(struct Arm_Event arm_event);


#endif
