/* Node identity and hardware: the only shared-name file that differs per node. */
#ifndef NODE_CONFIG_H
#define NODE_CONFIG_H

#include "catalog.h"

#include <zephyr/devicetree.h>

#define NODE_SELF     NODE_N3
#define NODE_NAME     "N3"
#define RELAY_ENABLED 1 /* every node relays when the graph needs a hop through it */

/*
 * Current sensors: {polarity, name}; ADC channels are in the overlay. Signed so
 * that driving forward reads positive: with the Lab 2 H-bridge inputs the left one
 * reads negative, and reversing the motors (motors-reversed) flips both.
 */
#define MOTOR_SIGN       (DT_NODE_HAS_PROP(DT_PATH(zephyr_user), motors_reversed) ? -1 : 1)
#define CURRENT_CHANNELS {{-MOTOR_SIGN, "L"}, {MOTOR_SIGN, "R"}}

/* 1 kHz: the PCB filters the motor sensors at 320 Hz. */
#define CURRENT_SAMPLE_US 1000

/*
 * Motor overcurrent (drive.c, overload.h), per motor: the 20 ms mean at or above
 * MOTOR_LIMIT_MA for MOTOR_TRIP_MS while driving raises FAULT_MOTOR_OVERLOAD (detail
 * 1 = left, 2 = right), which brakes both; after MOTOR_RETRY_MS they may drive again.
 * 1 A is about what the PCB's 12 V copper to the motors carries continuously.
 */
#define MOTOR_LIMIT_MA 1000
#define MOTOR_TRIP_MS  100
#define MOTOR_RETRY_MS 2000

/* BLINK_R: this zone's blinker lamps (test points / LEDs) */
#define BLINK_LAMP_LEFT  TP_RL
#define BLINK_LAMP_RIGHT TP_RR

#endif /* NODE_CONFIG_H */
