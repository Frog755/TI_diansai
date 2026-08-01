#ifndef TEST_ZF_COMMON_HEADFILE_H_
#define TEST_ZF_COMMON_HEADFILE_H_

#include <stdint.h>

typedef uint8_t uint8;
typedef int8_t int8;
typedef uint16_t uint16;
typedef int16_t int16;
typedef uint32_t uint32;
typedef int32_t int32;

typedef enum
{
    KEY_1,
    KEY_2,
    KEY_3,
    KEY_4,
    KEY_NUMBER,
} key_index_enum;

typedef enum
{
    KEY_RELEASE,
    KEY_SHORT_PRESS,
    KEY_LONG_PRESS,
} key_state_enum;

key_state_enum key_get_state(key_index_enum key_n);
void key_scanner(void);
void key_clear_state(key_index_enum key_n);
void key_clear_all_state(void);
void ips200_clear(void);
void ips200_show_string(uint16 x, uint16 y, const char dat[]);
void ips200_show_int(uint16 x, uint16 y, int32 dat, uint8 num);
void ips200_show_uint(uint16 x, uint16 y, uint32 dat, uint8 num);
void ips200_show_float(uint16 x, uint16 y, double dat, uint8 num, uint8 pointnum);
uint16 lap_timer_get_elapsed(void);
uint8 lap_timer_is_running(void);
void lap_timer_stop(void);

#endif
