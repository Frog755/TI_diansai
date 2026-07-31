#ifndef MENU_H_
#define MENU_H_

#include "zf_common_headfile.h"

#define MENU_PATH_COUNT    (2U)

extern uint8 menu_path_index;

void menu_init(void);
void Menu_Run(void);
void road_select(void);

#endif
