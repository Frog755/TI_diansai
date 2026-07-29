#include "encoder.h"


int16 encoder_r = 0, encoder_l = 0;

int16 speed_r = 0, speed_l = 0;

volatile uint32 tick_100ms = 0U;


void encoder_init(void){
	
  exti_init(KEY1, EXTI_TRIGGER_RISING,key1_exti_handler,NULL);               // 初始化 KEY1 为外部中断输入 上升沿触发
	gpio_init(KEY2, GPI, GPIO_HIGH, GPI_FLOATING_IN);


    exti_init(KEY3, EXTI_TRIGGER_RISING,key3_exti_handler,NULL);               // 初始化 KEY1 为外部中断输入 上升沿触发
	gpio_init(KEY4, GPI, GPIO_HIGH, GPI_FLOATING_IN);



	pit_ms_init(PIT_TIM_A1,100,pit_time,NULL);



    interrupt_set_priority(KEY_EXTI, 0);                          
}

void key1_exti_handler (uint32 state, void *ptr)
{



        if(gpio_get_level(KEY2))
        {
            encoder_r--;
        }
        else
        {
            encoder_r++;
        }

}

void key3_exti_handler (uint32 state, void *ptr)
{



        if(gpio_get_level(KEY4))
					
        {
            encoder_l++;
        }
        else
        {
            encoder_l--;
        }

}


void pit_time (uint32 state, void *ptr)
{

	speed_r = encoder_r;
     encoder_r= 0;

	speed_l = encoder_l;
     encoder_l= 0;

	tick_100ms++;
}




