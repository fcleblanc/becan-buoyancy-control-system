// Author: Francis Le Blanc
// local_sensors.h

#pragma once
#include <Arduino.h>

struct RtcDateTime
{
    int year, month, day, hour, minute, second;
};

// Initialize sensor modules local to the control node
void sensor_init();

// Poll local control node sensor modules and update system state
void sensor_update();

// Initialize real time clock
bool rtc_init();

// Update date/time for current logging timestamp
bool rtc_get_datetime(RtcDateTime &out);