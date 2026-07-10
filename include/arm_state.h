#ifndef ARM_STATE_H
#define ARM_STATE_H

#include "common.h"
#include "move.h"
#include "message.h"

extern enum Arm_State g_arm_state;
extern int g_count_position_lost;
extern double g_arm2_AB_angle;
extern double g_alt_gap;
extern volatile double g_distance_3d;
extern double g_accurate_alt;
extern double g_target_alt;
extern int g_flag;
extern int g_alt_flag;
extern bool g_need_lock_flag;
extern bool g_pause_flag;
extern int g_close4_flag;
extern int g_lock_flag1;
extern int g_lock_flag2;
extern int g_left_right_num;

int handle_arm_event(struct Arm_Event *arm_event);

#endif // ARM_STATE_H
