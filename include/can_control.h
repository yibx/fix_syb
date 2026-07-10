#ifndef CAN_CONTROL_H
#define CAN_CONTROL_H

#include <stdbool.h>

bool can_write(int slot_num);

bool can_write_1_3();

bool can_write_clear();
#endif
