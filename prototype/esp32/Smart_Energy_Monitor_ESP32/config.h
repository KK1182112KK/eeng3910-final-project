/*
 * config.h - pins, timings and passwords for the ESP32-S3 bridge.
 */
#pragma once

// UART1 to the STM32 (STM32 USART3, PC10/PC11), 115200 8N1
#define STM32_RX_PIN          18
#define STM32_TX_PIN          17
#define STM32_BAUD_RATE       115200

#define HEARTBEAT_INTERVAL    1000UL   // ms between PINGs to the STM32
#define STM32_TIMEOUT_MS      3000UL   // no ACK,PING for this long: "disconnected"
#define DEBUG_PRINT_INTERVAL  2000UL   // ms between parsed-telemetry prints

// Wi-Fi access point and dashboard login.
// The real passwords were removed from the repository: set them before flashing.
#define WIFI_SSID             "SmartEnergyMonitor"
#define WIFI_PASSWORD         "CHANGE_ME_WIFI"
#define DASHBOARD_USER        "admin"
#define DASHBOARD_PASSWORD    "CHANGE_ME_DASH"
