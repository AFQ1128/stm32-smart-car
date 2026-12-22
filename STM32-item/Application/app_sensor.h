#ifndef APP_SENSOR_H
#define APP_SENSOR_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
extern double distances_radar[11];
void update_radar(uint8_t);
void print_radar_results(void);
#endif
