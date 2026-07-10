#include <stdio.h>
#include <pthread.h>
#include <stdlib.h>
void* myfun(void* myfrist_thread)
{
	int a ;
	for(a=0;a<200;a++)
	{
		printf("%d\n",a);
	}
	return NULL ;	
}

int main()
{
	pthread_t th1 ;//线程1
	pthread_t th2 ;
	pthread_create(&th1,NULL,myfun,NULL);
	pthread_create(&th2,NULL,myfun,NULL);
	pthread_join(th1,NULL);
	pthread_join(th2,NULL);
}
