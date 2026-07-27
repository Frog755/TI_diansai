#ifndef __sensor_h
#define __sensor_h

#include "zf_common_headfile.h"

#define sensor1 (A24)
#define sensor2 (A28)
#define sensor3 (A29)
#define sensor4 (B24)
#define sensor5 (B25)
#define sensor6 (B8)
#define sensor7 (B12)
#define sensor8 (B9)

extern int sensor[8];
extern float err;
extern float last_err;

void sensor_init();
void get_sensor(void);
void Get_Error(void);
void get_halfsensor(void);

#endif