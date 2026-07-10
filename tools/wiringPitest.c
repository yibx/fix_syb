#include <stdio.h>
#include <wiringPi.h>
 
int main(void)
{
	int LED = 0;
	wiringPiSetup();
	pinMode(LED, OUTPUT);
	printf("LED is blinking...\r\n");
//	while(1)
	{
		printf("LED:%d is on \r\n", LED);
		digitalWrite(LED, HIGH);delay(5000);printf("stop\n");
		printf("LED:%d is off \r\n", LED);
		digitalWrite(LED, LOW);delay(5000);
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
