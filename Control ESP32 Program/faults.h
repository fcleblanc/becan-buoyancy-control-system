// Author: Francis Le Blanc
// faults.h

#pragma once
#include <Arduino.h>

// Initialize internal fault/latch state
void faults_init();

// Evaluate live_data and latch/update faults
void faults_update();

// Clear latched faults (NOT IMPLEMENTED)
void faults_clear();