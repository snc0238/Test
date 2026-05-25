#ifndef TEST1F_LOG_CONFIG_H
#define TEST1F_LOG_CONFIG_H

#include <Arduino.h>

// Global log switch. Set to 0 to disable log output.
#ifndef TEST1F_LOG_ENABLE
#define TEST1F_LOG_ENABLE 1
#endif

#if TEST1F_LOG_ENABLE
#define LOG_PRINT(...) Serial.print(__VA_ARGS__)
#define LOG_PRINTLN(...) Serial.println(__VA_ARGS__)
#define LOG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
#define LOG_PRINT(...) do {} while (0)
#define LOG_PRINTLN(...) do {} while (0)
#define LOG_PRINTF(...) do {} while (0)
#endif

#endif
