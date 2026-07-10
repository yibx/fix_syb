#ifndef LOG_H
#define LOG_H

#include <stdio.h>
#include <stdarg.h>
#include <time.h>

void get_log_name (char *p_log_name);
void get_radar_log_name (char *p_log_name);
int write_log (FILE* pFile, const char *format, ...);








#endif


