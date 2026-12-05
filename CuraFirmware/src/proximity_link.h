#ifndef PROXIMITY_LINK_H
#define PROXIMITY_LINK_H

#include <stdint.h>

#include "esp_err.h"

esp_err_t proximity_link_init(void);
esp_err_t proximity_link_send(
    uint16_t left_distance_mm,
    uint16_t right_distance_mm);

#endif
