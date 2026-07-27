#ifndef __sensor_h
#define __sensor_h

#include "zf_common_headfile.h"

#define sensor1 (B25)
#define sensor2 (A29)
#define sensor3 (A28)
#define sensor4 (A25)
#define sensor5 (B24)
#define sensor6 (A24)
#define sensor7 (B3)
#define sensor8 (B2)

extern int sensor[8];
extern float err;
extern float last_err;

void sensor_init();
void get_sensor(void);
void Get_Error(void);
void get_halfsensor(void);

#endif