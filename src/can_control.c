#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <stdbool.h>
#include <math.h>

bool can_write(int slot_num)
{
	int s,nbytes;
	struct sockaddr_can addr;
	struct ifreq ifr;
	struct can_frame frame;
	s=socket(PF_CAN,SOCK_RAW,CAN_RAW);
	strcpy(ifr.ifr_name,"can0");
	ioctl(s,SIOCGIFINDEX,&ifr);
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	bind(s,(struct sockaddr*)&addr,sizeof(addr));
	setsockopt(s,SOL_CAN_RAW,CAN_RAW_FILTER,NULL,0);
	frame.can_id = 0x101;
	frame.can_dlc =8;
	frame.data[0]= pow(2,(slot_num -1));
	frame.data[1]= 0x00;
	frame.data[2]= 0x00;
	frame.data[3]= 0x00;
	frame.data[4]= 0x00;
	frame.data[5]= 0x00;
	frame.data[6]= 0x00;
	frame.data[7]= 0x00;
	nbytes = write(s, &frame, sizeof(frame));
	if(nbytes != sizeof(frame))
	{
		printf("Send Error frame\n!");
		return false;
	}
	close(s);
	return true;
}

bool can_write_1_3()
{
	int s,nbytes;
	struct sockaddr_can addr;
	struct ifreq ifr;
	struct can_frame frame;
	s=socket(PF_CAN,SOCK_RAW,CAN_RAW);
	strcpy(ifr.ifr_name,"can0");
	ioctl(s,SIOCGIFINDEX,&ifr);
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	bind(s,(struct sockaddr*)&addr,sizeof(addr));
	setsockopt(s,SOL_CAN_RAW,CAN_RAW_FILTER,NULL,0);
	frame.can_id = 0x101;
	frame.can_dlc =8;
	frame.data[0]= pow(2,(1 -1))+pow(2,(3 -1));
	frame.data[1]= 0x00;
	frame.data[2]= 0x00;
	frame.data[3]= 0x00;
	frame.data[4]= 0x00;
	frame.data[5]= 0x00;
	frame.data[6]= 0x00;
	frame.data[7]= 0x00;
	nbytes = write(s, &frame, sizeof(frame));
	if(nbytes != sizeof(frame))
	{
		printf("Send Error frame\n!");
		return false;
	}
	close(s);
	return true;
}

bool can_write_clear()
{
	int s,nbytes;
	struct sockaddr_can addr;
	struct ifreq ifr;
	struct can_frame frame;
	s=socket(PF_CAN,SOCK_RAW,CAN_RAW);
	strcpy(ifr.ifr_name,"can0");
	ioctl(s,SIOCGIFINDEX,&ifr);
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	bind(s,(struct sockaddr*)&addr,sizeof(addr));
	setsockopt(s,SOL_CAN_RAW,CAN_RAW_FILTER,NULL,0);
	frame.can_id = 0x101;
	frame.can_dlc =8;
	frame.data[0]= 0x00;
	frame.data[1]= 0x00;
	frame.data[2]= 0x00;
	frame.data[3]= 0x00;
	frame.data[4]= 0x00;
	frame.data[5]= 0x00;
	frame.data[6]= 0x00;
	frame.data[7]= 0x00;
	nbytes = write(s, &frame, sizeof(frame));
	if(nbytes != sizeof(frame))
	{
		printf("Send Error frame\n!");
		return false;
	}
	close(s);
	return true;
}

/*
int main()
{
  can_write(6);
  delay(5000);
  can_write_clear();
}
*/
