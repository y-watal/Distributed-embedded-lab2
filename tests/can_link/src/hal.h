/* The hardware main.c needs, so the test logic can also run against a simulated chip. */
#ifndef HAL_H
#define HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

int hal_init(void);
/* One chip-select cycle; buf is sent and then overwritten with what came back. */
int hal_xfer(int chip, uint8_t *buf, size_t len);
void hal_slow_spi(bool slow);
bool hal_int_low(int chip);
uint32_t hal_int_edges(int chip); /* interrupts the STM32 has seen since boot */
void hal_led(int chip, bool on);  /* DEG_A / DEG_B */
void hal_quiet_led(bool on);      /* ERR */
bool hal_button(void);            /* self-test button held */

#endif /* HAL_H */
