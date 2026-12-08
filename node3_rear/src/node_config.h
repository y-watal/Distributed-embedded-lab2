/* Node identity and hardware: the only shared-name file that differs per node. */
#ifndef NODE_CONFIG_H
#define NODE_CONFIG_H

#include "catalog.h"

#define NODE_SELF     NODE_N3
#define NODE_NAME     "N3"
#define RELAY_ENABLED 0 /* only N2 relays */

/*
 * Current sensors: {polarity, name}; ADC channels are in the overlay. The left
 * one reads negative for forward, in the Lab 2 wiring and on the PCB.
 */
#define CURRENT_CHANNELS {{-1, "L"}, {1, "R"}}

/* 1 kHz: the PCB filters the motor sensors at 320 Hz. */
#define CURRENT_SAMPLE_US 1000

/* BLINK_R: this zone's blinker lamps (test points / LEDs) */
#define BLINK_LAMP_LEFT  TP_RL
#define BLINK_LAMP_RIGHT TP_RR

#endif /* NODE_CONFIG_H */
