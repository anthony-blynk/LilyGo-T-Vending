
#include <Arduino.h>

#define SerialMon Serial
#define MONITOR_BAUDRATE 115200

// LilyGo T-Vending (ESP32-S3) onboard pins
// Source: https://github.com/Xinyuan-LilyGO/T-Vending examples/RS485_Master
#define BOARD_POWER_ON   4   // peripheral power enable — must be HIGH for RS485 transceiver
#define BOARD_485_RX     38
#define BOARD_485_TX     39
#define BOARD_485_EN     42  // RS485 driver enable — LOW = active (transceiver auto-directions)
