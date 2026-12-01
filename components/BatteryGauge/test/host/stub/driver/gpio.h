// Host stand-in for ESP-IDF's driver/gpio.h: MIBconfig.hpp needs only the pin type and
// "no pin", so the checks can read the real battery_curve.
#pragma once
typedef enum { GPIO_NUM_NC = -1 } gpio_num_t;
