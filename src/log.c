#include <stdio.h>
#include <stdarg.h>
#include <time.h>

void get_log_name (char *p_log_name)
{
    //FILE *fp = NULL;

    time_t timep;
    struct tm *p_tm;
    //char log_name[256] = {0};

    time(&timep);//获取从1970至今过了多少秒，存入time_t类型的timep
    p_tm = localtime(&timep);//用localtime将秒数转化为struct tm结构体
    sprintf(p_log_name, "%d%d%02d%02d%02d.log",1900+p_tm->tm_year,1+p_tm->tm_mon,p_tm->tm_mday,p_tm->tm_hour,p_tm->tm_min);//把格式化的时间写入字符数组中
}

void get_radar_log_name (char *p_log_name)
{
    //FILE *fp = NULL;

    time_t timep;
    struct tm *p_tm;
    //char log_name[256] = {0};

    time(&timep);//获取从1970至今过了多少秒，存入time_t类型的timep
    p_tm = localtime(&timep);//用localtime将秒数转化为struct tm结构体
    sprintf(p_log_name, "%d%d%02d%02d%02d-radar.log",1900+p_tm->tm_year,1+p_tm->tm_mon,p_tm->tm_mday,p_tm->tm_hour,p_tm->tm_min);//把格式化的时间写入字符数组中
}

int write_log (FILE* pFile, const char *format, ...) {
	va_list arg;
	int done;

	va_start (arg, format);
	//done = vfprintf (stdout, format, arg);

	time_t time_log = time(NULL);
	struct tm* tm_log = localtime(&time_log);
	fprintf(pFile, "%04d-%02d-%02d %02d:%02d:%02d ", tm_log->tm_year + 1900, tm_log->tm_mon + 1, tm_log->tm_mday, tm_log->tm_hour, tm_log->tm_min, tm_log->tm_sec);

	done = vfprintf (pFile, format, arg);
	va_end (arg);

	fflush(pFile);
	return done;
}
