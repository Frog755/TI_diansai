#include "sensor.h"
    
int sensor[8];
//float err = 0;
//float last_err = 0;

void sensor_init(){
	gpio_init(sensor1, GPI, 0, GPI_PULL_UP);
  gpio_init(sensor2, GPI, 0, GPI_PULL_UP);
  gpio_init(sensor3, GPI, 0, GPI_PULL_UP);
  gpio_init(sensor4, GPI, 0, GPI_PULL_UP);
  gpio_init(sensor5,  GPI, 0, GPI_PULL_UP);
  gpio_init(sensor6,  GPI, 0, GPI_PULL_UP);
  gpio_init(sensor7,  GPI, 0, GPI_PULL_UP);
  gpio_init(sensor8,  GPI, 0, GPI_PULL_UP);
}
    
void get_sensor(void)
{
    sensor[0]=gpio_get_level(sensor1);
    sensor[1]=gpio_get_level(sensor2);
    sensor[2]=gpio_get_level(sensor3);
    sensor[3]=gpio_get_level(sensor4);
    sensor[4]=gpio_get_level(sensor5);
    sensor[5]=gpio_get_level(sensor6);
    sensor[6]=gpio_get_level(sensor7);
    sensor[7]=gpio_get_level(sensor8);
	
}
void get_halfsensor(void){
		int is_ok = 1;
	
		if(sensor[0]==0&&sensor[1]==0&&sensor[2]==0&&sensor[3]==0&&sensor[4]==0&&sensor[5]==0&&sensor[6]==0&&sensor[7]==0)
		{
			is_ok = 0;
		}
		
		if(is_ok==0)
		{
			err = Abs(err) / err * 8;
			last_err = err;
		}
		else
		{
			last_err = err;
		}
}



void Get_Error()
{
    float weights[8] = {8,4,2, 1, -1, -2,-4,-8};
    int a=0;
    int ok=0;
    int sum=0;
		
			for(int i=0;i<8;i++)
			{
					if(sensor[i]==1)
					{
							sum+=weights[i];
							a++;
							ok=1;
					}
			}
			if(ok) err=sum/a;
		
		get_halfsensor();
}

