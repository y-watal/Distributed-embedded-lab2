#include "hal.h"

#include <errno.h>
#include <string.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

#define ZU DT_PATH(zephyr_user)
#define SPI_OP (SPI_WORD_SET(8) | SPI_TRANSFER_MSB)

static const struct spi_dt_spec bus[2] = {
	SPI_DT_SPEC_GET(DT_NODELABEL(can_a), SPI_OP),
	SPI_DT_SPEC_GET(DT_NODELABEL(can_b), SPI_OP),
};
static struct spi_config slow_cfg[2];
static bool slow;

static const struct gpio_dt_spec irq[2] = {
	GPIO_DT_SPEC_GET(DT_NODELABEL(can_a), int_gpios),
	GPIO_DT_SPEC_GET(DT_NODELABEL(can_b), int_gpios),
};
static struct gpio_callback irq_cb[2];
static atomic_t edges[2];

static const struct gpio_dt_spec led[2] = {
	GPIO_DT_SPEC_GET(ZU, deg_a_gpios),
	GPIO_DT_SPEC_GET(ZU, deg_b_gpios),
};

static const struct gpio_dt_spec err_led = GPIO_DT_SPEC_GET(ZU, err_gpios);
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);

static void on_irq(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(pins);
	atomic_inc(&edges[cb == &irq_cb[1]]);
}

int hal_init(void)
{
	const struct device *gpiob = DEVICE_DT_GET(DT_NODELABEL(gpiob));
	int ret = 0;

#ifdef NODE_FRONT
	ret |= gpio_pin_configure(gpiob, 0, GPIO_OUTPUT_LOW); /* no servo pulses */
#else
	/* Motors off: ENA (PB9) and ENB (PB8). */
	ret |= gpio_pin_configure(gpiob, 9, GPIO_OUTPUT_LOW);
	ret |= gpio_pin_configure(gpiob, 8, GPIO_OUTPUT_LOW);
#endif
	ret |= gpio_pin_configure_dt(&err_led, GPIO_OUTPUT_INACTIVE);
	ret |= gpio_pin_configure_dt(&button, GPIO_INPUT);

	for (int i = 0; i < 2; i++) {
		if (!spi_is_ready_dt(&bus[i])) {
			return -ENODEV;
		}
		slow_cfg[i] = bus[i].config;
		slow_cfg[i].frequency = 700000;
		ret |= gpio_pin_configure_dt(&led[i], GPIO_OUTPUT_ACTIVE);
		ret |= gpio_pin_configure_dt(&irq[i], GPIO_INPUT);
		gpio_init_callback(&irq_cb[i], on_irq, BIT(irq[i].pin));
		ret |= gpio_add_callback_dt(&irq[i], &irq_cb[i]);
		ret |= gpio_pin_interrupt_configure_dt(&irq[i], GPIO_INT_EDGE_TO_ACTIVE);
	}
	return ret ? -EIO : 0;
}

int hal_xfer(int chip, uint8_t *buf, size_t len)
{
	uint8_t rx[16];
	const struct spi_buf txb = {.buf = buf, .len = len}, rxb = {.buf = rx, .len = len};
	const struct spi_buf_set txs = {.buffers = &txb, .count = 1};
	const struct spi_buf_set rxs = {.buffers = &rxb, .count = 1};

	if (len > sizeof(rx)) {
		return -EINVAL;
	}
	int ret = spi_transceive(bus[chip].bus, slow ? &slow_cfg[chip] : &bus[chip].config, &txs,
				 &rxs);

	memcpy(buf, rx, len);
	return ret;
}

void hal_slow_spi(bool on)
{
	slow = on;
}

bool hal_int_low(int chip)
{
	return gpio_pin_get_dt(&irq[chip]) == 1; /* active low */
}

uint32_t hal_int_edges(int chip)
{
	return (uint32_t)atomic_get(&edges[chip]);
}

void hal_led(int chip, bool on)
{
	gpio_pin_set_dt(&led[chip], on);
}

void hal_quiet_led(bool on)
{
	gpio_pin_set_dt(&err_led, on);
}

bool hal_button(void)
{
	return gpio_pin_get_dt(&button) == 1;
}
