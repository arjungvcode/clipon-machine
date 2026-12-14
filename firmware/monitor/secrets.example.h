// Copy to secrets.h (ignored by git). Never commit the real file.
#pragma once

#define WIFI_SSID "factory-wifi"
#define WIFI_PASSWORD "change-me"

#define DEVICE_ID "press-01"  // letters, digits, - and _ only
#define API_KEY "same-long-random-string-as-server"

// LAN server:  http://192.168.1.50:8000/api/telemetry
// Internet:    https://your.domain/api/telemetry  (paste the root CA below)
#define SERVER_URL "http://192.168.1.50:8000/api/telemetry"
static const char SERVER_CA_CERT[] = "";
