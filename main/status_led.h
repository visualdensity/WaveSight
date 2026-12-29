#pragma once

#include <stdint.h>

#define STATUS_LED_MAX_LEVEL 1023

typedef enum {
    STATUS_LED_OFF,
    STATUS_LED_SETUP,        /* steady blinks: no Wi-Fi configured / setup hotspot */
    STATUS_LED_DISCONNECTED, /* one short flash every 2 s */
    STATUS_LED_CALIBRATING,  /* fast steady blinks */
    STATUS_LED_MOVEMENT,     /* groups of four blinks */
    STATUS_LED_SOMEONE,      /* groups of two blinks */
    STATUS_LED_EMPTY,        /* slow breathing */
} status_led_state_t;

/* Returns the state to show; called every few milliseconds. */
typedef status_led_state_t (*status_led_state_fn_t)(void);

/* Brightness (0..STATUS_LED_MAX_LEVEL) for a state, t_ms after it began. */
uint32_t status_led_level(status_led_state_t state, uint32_t t_ms);

/* Takes over CONFIG_STATUS_LED_GPIO and starts showing states. */
void status_led_start(status_led_state_fn_t get_state);
