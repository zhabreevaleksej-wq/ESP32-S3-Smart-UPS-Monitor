// Copy to secrets.h locally. Never commit real credentials.
#pragma once
#define WIFI_SSID "YOUR_WIFI_NETWORK"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define OTA_PASSWORD "YOUR_STRONG_OTA_PASSWORD"
#define TELEGRAM_BOT_TOKEN "YOUR_TELEGRAM_BOT_TOKEN"
#define TELEGRAM_CHAT_ID "YOUR_TELEGRAM_CHAT_ID"
#define BATTERY_C3_URL "http://192.168.0.106/api/cells"
// Replace with the Wi-Fi MAC from the C3 /api/cells response.
#define BATTERY_C3_MAC "00:00:00:00:00:00"
