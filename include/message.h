#ifndef MESSAGE_H
#define MESSAGE_H

#include <semaphore.h>
#include <stdbool.h>
#include <stdio.h>

enum Server_Message_Type
{
  notify_connect_cmp,
  notify_connect_failure,
  notify_back_cmp,
  notify_RTK_issue,
  notify_incline1_issue,
  notify_incline2_issue,
  notify_pose_issue,
  notify_start_move_arm12,
  notify_start_move_arm1,
  notify_start_move_arm2,
  notify_start_move_arm3,
  notify_adjusting,
  notify_wait_adjust,
  notify_first_direction,
  notify_first_distance,
  notify_second_direction,
  notify_getting_alt,
  notify_adjust_alt,
  notify_third_direction,
  notify_get_close1,
  notify_get_close2,
  notify_failue,
  notify_leave, //通知需要视觉对脱离支持
  notify_leave_complete,
  notify_try_lock,
  notify_radar_detect,
  notify_get_close3,
  notify_get_close4
};

struct Server_Message
{
  enum Server_Message_Type message_type;
  int fail_reason;
};

bool get_message(struct Server_Message *p_server_message);

bool send_message(struct Server_Message server_message);


#endif
