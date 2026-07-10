#include <stdio.h>
#include <wiringPi.h>
#include "can_control.h"
#include <stdbool.h>

int main(void)
{
	int LED = 21;
	wiringPiSetup();
	pinMode(LED, OUTPUT);
	printf("LED is blinking...\r\n");
//	while(1)
	{
		printf("LED:%d is on \r\n", LED);
		digitalWrite(LED, HIGH);
        can_write(1);
		delay(100);
		can_write_clear();
		printf("stop\n");
		printf("LED:%d is off \r\n", LED);
		digitalWrite(LED, LOW);delay(1000);
	}
/*
        int LED1 = 1;
	pinMode(LED1,INPUT);

        if(digitalRead(LED)==LOW)
        {
          printf("read LOW\n");
        }
*/
	return 0;
}
