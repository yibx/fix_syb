#include <unistd.h> 
#include <signal.h> 
#include <fcntl.h>
#include <sys/syslog.h>
#include <sys/param.h> 
#include <sys/types.h> 
#include <sys/stat.h> 
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <string.h>
#include <wiringPi.h>
 
int init_daemon(void)
{ 
	int pid; 
	int i;
	
	// 1）屏蔽一些控制终端操作的信号
	signal(SIGTTOU,SIG_IGN); 
	signal(SIGTTIN,SIG_IGN); 
	signal(SIGTSTP,SIG_IGN); 
	signal(SIGHUP ,SIG_IGN);
 
	// 2）在后台运行
    if( pid=fork() )
	{ // 父进程
        exit(0); //结束父进程，子进程继续
	}
	else if(pid< 0){ // 出错
		perror("fork");
		exit(EXIT_FAILURE);
	}
	
	// 3）脱离控制终端、登录会话和进程组
	setsid();  
	
	// 4）禁止进程重新打开控制终端
	if( pid=fork() )
	{ // 父进程
		exit(0);      // 结束第一子进程，第二子进程继续（第二子进程不再是会话组长） 
	}
	else if(pid< 0){ // 出错
		perror("fork");
		exit(EXIT_FAILURE);
	}  
	
	// 5）关闭打开的文件描述符
	// NOFILE 为 <sys/param.h> 的宏定义
	// NOFILE 为文件描述符最大个数，不同系统有不同限制
	for(i=0; i< NOFILE; ++i)
	{
		close(i);
	}
	
	// 6）改变当前工作目录
	chdir("/tmp"); 
	
	// 7）重设文件创建掩模
	umask(0);  
	
	// 8）处理 SIGCHLD 信号
	signal(SIGCHLD,SIG_IGN);
	
	return 0; 
} 

int match(char *src,char *dst,int len)
{
	int i = 0;
	int j = 0;
	int size_dst = 0;

	//获得目标字符串的长度
	size_dst = strlen(dst);

	//如果目标字符串的长度大于len，返回失败
	if (size_dst > len)
	{
		return 0;
	}
	//开始比较

	for (i = 0;i < len;i++)
	{
		for (j = 0;j < size_dst;j++)
		{
			if (src[i + j] != dst[j])
			{
				break;
			}
		}

		if (j == size_dst)
		{
			return 1;
		}
	}
	return 0;
}


 
int main(int argc, char *argv[]) 
{
	init_daemon();
	int fd = 0;
	char buf[100];
	int LED1 = 21;
	int LED2 = 22;
	int LED3 = 23;
	int LED4 = 24;
	int LED5 = 25;
	int LED6 = 26;
	//wiringPiSetup();
	//pinMode(LED, OUTPUT);

	while(1)
	{ 
		system("ps -ef | grep sm>/home/pi/fuxin/myfile");
		fd = open("/home/pi/fuxin/myfile",O_CREAT|O_RDONLY,0777);
		//清空缓存
		memset(buf,0,100);
        //读取全部
        read(fd,buf,100);
		if(match(buf,"sh -c /home/pi/fuxin/sm2",90))
		{
			//如果有sm2，不需要做什么操作
			//system("/home/pi/fuxin/sm2");
		}
		else
		{
			int LED = 0;
			wiringPiSetup();
			pinMode(LED1, OUTPUT);
			digitalWrite(LED1, LOW);
			pinMode(LED2, OUTPUT);
			digitalWrite(LED2, LOW);
			pinMode(LED3, OUTPUT);
			digitalWrite(LED3, LOW);
			pinMode(LED4, OUTPUT);
			digitalWrite(LED4, LOW);
			pinMode(LED5, OUTPUT);
			digitalWrite(LED5, LOW);
			pinMode(LED6, OUTPUT);
			digitalWrite(LED6, LOW);
			delay(5000);
			system("wall unexpect thread issue");
			system("ps -ef | grep sm | awk '{print $2}' |xargs kill -9");			
			system("/home/pi/fuxin/sm2");
		}
	}
 
	return 0;
}
