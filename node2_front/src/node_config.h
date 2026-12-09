/* Node identity and hardware: the only shared-name file that differs per node. */
#ifndef NODE_CONFIG_H
#define NODE_CONFIG_H

#include "catalog.h"

#define NODE_SELF     NODE_N2
#define NODE_NAME     "N2"
#define RELAY_ENABLED 1 /* N2 bridges buses when the graph or live link view requires it */

/* Current sensors: {polarity, name}; ADC channels are in the overlay. */
#define CURRENT_CHANNELS {{1, "servo"}}

/* 10 kHz, as the PCB schematic asks: the servo filter passes up to 1.6 kHz. */
#define CURRENT_SAMPLE_US 100

/*
 * Servo overcurrent (steer.c, overload.h): the 20 ms mean at or above SERVO_LIMIT_MA
 * for SERVO_TRIP_MS turns the servo off and raises FAULT_MOTOR_OVERLOAD; after
 * SERVO_RETRY_MS it may try again. The trip time lets the start of every steering
 * move through.
 */
#define SERVO_LIMIT_MA 1000
#define SERVO_TRIP_MS  100
#define SERVO_RETRY_MS 2000

/* BLINK_F: this zone's blinker lamps (test points / LEDs) */
#define BLINK_LAMP_LEFT  TP_FL
#define BLINK_LAMP_RIGHT TP_FR

#endif /* NODE_CONFIG_H */
