#pragma once

#include <stdbool.h>
#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

void board_hw_init(void);
void board_hw_set_mute(bool mute);
bool board_hw_is_muted(void);

void board_hw_beep_plug(void);
void board_hw_beep_ok(void);
void board_hw_beep_err(void);

void board_hw_read_battery(battery_status_t *out);

void board_hw_set_charge_enable(bool enable);
bool board_hw_get_charge_enable(void);
void board_hw_set_qc_enable(bool enable);
bool board_hw_get_qc_enable(void);
void board_hw_set_battery_capacity_mah(int mah);
int  board_hw_get_battery_capacity_mah(void);

#ifdef __cplusplus
}
#endif
