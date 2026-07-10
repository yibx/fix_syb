/*tcpclient.c*/
/*tcpclient.c*/
#include<stdio.h>
#include<sys/socket.h>
#include<stdlib.h>
#include<string.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <sys/ioctl.h>
#define PORT 8888

int main(int argc,char **argv)
{
  int sock;
  struct sockaddr_in my_addr;
  int len;
  char buf[100];
  char recbuf[100];
  char *ptr;
  struct timeval tm;
  tm.tv_sec = 5;   //5秒超时
  tm.tv_usec = 0;  //微秒
  int type = 0;
  int pos = 0;
  double x_coor = 0.1;
  double y_coor = 1;
  double z_coor = 0;
  if(argc <2)
  {
    printf("Usage: %s <ip>\n",argv[0]);
    exit(1);
  }
  if((sock=socket(AF_INET,SOCK_STREAM,0))<0)
  {
    perror("socket create error!\n");
    exit(1);
  }
  my_addr.sin_family=AF_INET;
  my_addr.sin_port=htons(8888);
  if(inet_aton(argv[1],(struct in_addr *)&my_addr.sin_addr.s_addr) == 0)
  {
    perror ("change error!\n");
    exit(1);
  }
  if(connect(sock,(struct sockaddr*)&my_addr,sizeof(struct sockaddr))<0)
  {
    printf("connect error!\n");
    exit(1);
  }
  printf("connected!\n");
  printf("Input data to send:\n ");

  if (-1==setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tm, sizeof(tm)))
  {
    printf("set time error\n");
  }

  while(1)
  {
    printf("please input\n");
    fgets(buf,99,stdin);
    type = atoi(buf);
    //sprintf(buf,"type%d x_coor%3.16f y_coor%3.16f z_coor%3.16f",type,x_coor,y_coor,z_coor);
    sprintf(buf,"type%d x_coor%3.16f y_coor%3.16f z_coor%3.16f pos%d",type,x_coor,y_coor,z_coor,pos);
    printf("send buf len %d\n",strlen(buf));
    len=send(sock,buf,strlen(buf),0);
    printf("send len %d\n",len);
    if(len<0)
    {
      printf("send error!\n");
      exit(1);
    }
 //   sleep(1);
    printf("start receive\n");
    len=recv(sock,recbuf,99,0);
    printf("receive complete\n");
    
    if(len<0)
    {
      printf("recv error!len<0\n");
//      exit(1);
    }
    else if(len==0)
    {
      printf("recv error!len==0\n");
//      exit(1);
    }
    else
    {
      recbuf[len]='\0';
      printf("the received data len %d, data from server is %s\n",strlen(recbuf),recbuf);
    }
  }
  close(sock);
  
}
