#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

/* Open setup network. The QR on the panel is this name with no password.
   Changing it means regenerating the bitmap in display.c. */
#define PORTAL_SSID "ZigbeeHub"
#define WIFI_OK_BIT BIT0

/* Join a saved network, or block in the setup hotspot until one is chosen. */
void wifi_start(void);

EventGroupHandle_t wifi_event_group(void);

/* Drop saved Wi-Fi and server address. Takes effect on the next boot. */
void wifi_forget(void);

/* Erase Wi-Fi, the Zigbee network, and other saved settings, then restart. */
void hub_factory_reset(void);

/* Server base URL saved during setup. Empty if none was stored. */
const char *wifi_server_url(void);
