#ifndef FILTER_H
#define FILTER_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
double filter_ewma(double);
double filter_moving_average(double);
double filter_moving_median(double);
#endif
