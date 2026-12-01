#pragma once
#include "esp_err.h"

/* Starts the serial command console on UART0 (the board's "UART" USB port). */
esp_err_t console_start(void);
