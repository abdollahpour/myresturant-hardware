#pragma once

#include <stdbool.h>

/* Waveshare ESP32-C6 1.47" panel. One sensor card at a time. */
void display_start(void);

/* BOOT pin. Both panels wire the non-reset button to GPIO9. */
int hub_boot_gpio(void);

void display_set_wifi(bool up);
/* Top line reads SEARCH while Zigbee pairing is open. */
void display_set_search(bool on);
/* 16 hex digits, MSB first. The card shows the last 8 digits, °C, and humidity.
   A later reading for the same sensor updates that card.
   The visible card advances on a screen tap and every 10 seconds. */
void display_note_reading(const char *ieee, float celsius);
void display_note_humidity(const char *ieee, float percent);
/* Show the sensor card before the first reading. Values stay blank. */
void display_expect_sensor(const char *ieee);

/* Full-screen QR for the setup hotspot. A later display_set_wifi leaves it. */
void display_show_portal(void);
/* One short status line under the QR, such as "JOINING". Empty restores the hint. */
void display_portal_note(const char *text);
