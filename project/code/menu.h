#ifndef MENU_H_
#define MENU_H_

#include "zf_common_headfile.h"

#define TOPIC_MIN          (1U)
#define TOPIC_MAX          (6U)

typedef enum
{
    TOPIC_STOP_NONE = 0U,
    TOPIC_STOP_PATH_A_TIME,
    TOPIC_STOP_PATH_B_DISTANCE,
} TopicStopMode;

extern uint8 topic;
extern uint8 menu_path_index;
extern uint16 path_a_stop_ticks;
extern uint32 path_b_stop_distance;

void menu_init(void);
void menu_key_scan(void);
key_state_enum menu_key_get_state(key_index_enum key_n);
void menu_key_clear_state(key_index_enum key_n);
void menu_key_clear_all_state(void);
void Menu_Run(void);
uint8 menu_is_active(void);
uint8 menu_display_is_allowed(void);
void menu_exit(void);
void topic_apply_parameters(uint8 selected_topic);
uint8 topic_start_is_allowed(void);
TopicStopMode topic_get_stop_mode(void);
void road_select(void);

#endif
