#pragma once

#include <stdbool.h>
#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

void wifi_web_init(void);
void wifi_web_toggle_async(void);
void wifi_web_get_status(wifi_web_status_t *out);

#ifdef __cplusplus
}
#endif
