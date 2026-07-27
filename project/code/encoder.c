#include "encoder.h"

int16 encoder_l = 0;
int16 encoder_r = 0;

void pit_callback(uint32 event, void *ptr)
{
    encoder_l = encoder_get_count(ENCODER1_TIMER);     
    encoder_r = -encoder_get_count(ENCODER2_TIMER);   
    encoder_clear_count(ENCODER1_TIMER);               
    encoder_clear_count(ENCODER2_TIMER);              
	
}

void encoder_init(void)
{
    encoder_dir_init(ENCODER1_TIMER, ENCODER1_LSB, ENCODER1_DIR);
    encoder_dir_init(ENCODER2_TIMER, ENCODER2_LSB, ENCODER2_DIR);
    pit_ms_init(PIT_TIMER, 10, pit_callback, NULL);
}

