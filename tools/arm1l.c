#include <stdio.h>
#include <wiringPi.h>
#include "can_control.h"
int main(void)
{
	int LED = 22;
	wiringPiSetup();
	pinMode(LED, OUTPUT);
	printf("LED is blinking...\r\n");
//	while(1)
	{
		printf("LED:%d is on \r\n", LED);
		digitalWrite(LED, HIGH);
		can_write(2);
		delay(100);printf("stop\n");
		can_write_clear();
		printf("LED:%d is off \r\n", LED);
		digitalWrite(LED, LOW);delay(1000);
	}

	return 0;
}
