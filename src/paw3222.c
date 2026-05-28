/*
 * Copyright 2024 Google LLC
 * Modifications Copyright 2025 sekigon-gonnoc
 *
 * Original source code:
 * https://github.com/zephyrproject-rtos/zephyr/blob/19c6240b6865bcb28e1d786d4dcadfb3a02067a0/drivers/input/input_paw32xx.c
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <stdlib.h>

#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_SOC_SERIES_NRF52X)
#include <hal/nrf_gpio.h>
#include <hal/nrf_spim.h>
#endif

#include "../include/paw3222.h"

LOG_MODULE_REGISTER(paw32xx, CONFIG_ZMK_LOG_LEVEL);

#define DT_DRV_COMPAT pixart_paw3222

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define PAW32XX_PRODUCT_ID1 0x00
#define PAW32XX_PRODUCT_ID2 0x01
#define PAW32XX_MOTION 0x02
#define PAW32XX_DELTA_X 0x03
#define PAW32XX_DELTA_Y 0x04
#define PAW32XX_OPERATION_MODE 0x05
#define PAW32XX_CONFIGURATION 0x06
#define PAW32XX_WRITE_PROTECT 0x09
#define PAW32XX_SLEEP1 0x0a
#define PAW32XX_SLEEP2 0x0b
#define PAW32XX_SLEEP3 0x0c
#define PAW32XX_CPI_X 0x0d
#define PAW32XX_CPI_Y 0x0e
#define PAW32XX_DELTA_XY_HI 0x12
#define PAW32XX_IQC 0x13
#define PAW32XX_SHUTTER 0x14
#define PAW32XX_FRAME_AVG 0x17
#define PAW32XX_MOUSE_OPTION 0x19

#define PRODUCT_ID_PAW32XX 0x30
#define PRODUCT_ID2_PAW3222 0x02
#define SPI_WRITE BIT(7)

#define MOTION_STATUS_MOTION BIT(7)
#define MOTION_STATUS_DY_OVF BIT(4)
#define MOTION_STATUS_DX_OVF BIT(3)
#define MOTION_STATUS_RESERVED_MASK (BIT(6) | BIT(5) | BIT(2) | BIT(1) | BIT(0))
#define OPERATION_MODE_SLP_ENH BIT(4)
#define OPERATION_MODE_SLP2_ENH BIT(3)
#define OPERATION_MODE_SLP_MASK (OPERATION_MODE_SLP_ENH | OPERATION_MODE_SLP2_ENH)
#define CONFIGURATION_PD_ENH BIT(3)
#define CONFIGURATION_RESET BIT(7)
#define WRITE_PROTECT_ENABLE 0x00
#define WRITE_PROTECT_DISABLE 0x5a
#define MOUSE_OPTION_12BIT_MODE BIT(2)
#define MOUSE_OPTION_MOVX_INV_BIT 3
#define MOUSE_OPTION_MOVY_INV_BIT 4

#define PAW32XX_DATA_SIZE_BITS 8

#define DIAG_INITIAL_EVENTS 32
#define DIAG_PERIODIC_EVENTS 128
#define DIAG_STATUS_DELAY_MS 5000
#define DIAG_STATUS_INTERVAL_MS 5000
#define DIAG_STATUS_MAX_REPORTS 12

#define RES_STEP 38
#define RES_MIN (16 * RES_STEP)
#define RES_MAX (127 * RES_STEP)

struct paw32xx_config {
    struct spi_dt_spec spi;
    struct gpio_dt_spec irq_gpio;
    struct gpio_dt_spec power_gpio;
    int16_t res_cpi;
    bool force_awake;
};

struct paw32xx_data {
    const struct device *dev;
    struct k_work motion_work;
    struct k_work_delayable diag_work;
    struct k_work_delayable poll_work;
    struct k_work_delayable reinit_work;
    struct gpio_callback motion_cb;
    struct k_timer motion_timer; // Add timer for delayed motion checking
    uint32_t motion_irq_count;
    uint32_t motion_work_count;
    uint32_t motion_sample_count;
    uint32_t no_motion_count;
    uint32_t diag_report_count;
    uint32_t poll_count;
    uint32_t reinit_count;
    uint32_t raw_log_count;
#if defined(CONFIG_SOC_SERIES_NRF52X)
    NRF_SPIM_Type *spim;
    uint32_t spim_mosi_psel;
    uint32_t spim_miso_psel;
    uint32_t spim_sclk_psel;
    bool spim_mosi_psel_saved;
    bool spim_miso_psel_saved;
    bool spim_sclk_psel_saved;
#endif
};

static bool paw32xx_diag_should_log(uint32_t count) {
    return count <= DIAG_INITIAL_EVENTS || (count % DIAG_PERIODIC_EVENTS) == 0;
}

#define PAW32XX_NRF_PSEL_CONNECT_BIT BIT(31)
#define PAW32XX_NRF_PSEL_PIN_MASK GENMASK(4, 0)
#define PAW32XX_NRF_PSEL_PORT_BIT BIT(5)

static NRF_SPIM_Type *paw32xx_nrf52_spim_from_bus(const struct device *dev) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    const struct paw32xx_config *cfg = dev->config;

#if DT_NODE_HAS_STATUS(DT_NODELABEL(spi0), okay) && defined(NRF_SPIM0)
    if (cfg->spi.bus == DEVICE_DT_GET(DT_NODELABEL(spi0))) {
        return NRF_SPIM0;
    }
#endif
#if DT_NODE_HAS_STATUS(DT_NODELABEL(spi1), okay) && defined(NRF_SPIM1)
    if (cfg->spi.bus == DEVICE_DT_GET(DT_NODELABEL(spi1))) {
        return NRF_SPIM1;
    }
#endif
    return NULL;
#else
    ARG_UNUSED(dev);
    return NULL;
#endif
}

static void paw32xx_nrf52_spim_deactivate(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim != NULL) {
        nrf_spim_disable(data->spim);
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_nrf52_spim_activate(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim != NULL) {
        nrf_spim_enable(data->spim);
    }
#else
    ARG_UNUSED(data);
#endif
}

static uint32_t paw32xx_nrf52_psel_to_pin(uint32_t psel) {
    uint32_t pin = psel & PAW32XX_NRF_PSEL_PIN_MASK;

    if ((psel & PAW32XX_NRF_PSEL_PORT_BIT) != 0U) {
        pin += 32U;
    }

    return pin;
}

static void paw32xx_sdio_init(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    data->spim_mosi_psel = data->spim->PSEL.MOSI;
    data->spim_miso_psel = data->spim->PSEL.MISO;
    data->spim_sclk_psel = data->spim->PSEL.SCK;

    data->spim_mosi_psel_saved = ((data->spim_mosi_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    data->spim_miso_psel_saved = ((data->spim_miso_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    data->spim_sclk_psel_saved = ((data->spim_sclk_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel));
    }
    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel));
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLUP);
    }
    if (data->spim_sclk_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_sclk_psel));
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_sdio_disconnect(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    if (!data->spim_mosi_psel_saved) {
        data->spim_mosi_psel = data->spim->PSEL.MOSI;
        data->spim_mosi_psel_saved = ((data->spim_mosi_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    }
    if (!data->spim_miso_psel_saved) {
        data->spim_miso_psel = data->spim->PSEL.MISO;
        data->spim_miso_psel_saved = ((data->spim_miso_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    }
    if (!data->spim_sclk_psel_saved) {
        data->spim_sclk_psel = data->spim->PSEL.SCK;
        data->spim_sclk_psel_saved = ((data->spim_sclk_psel & PAW32XX_NRF_PSEL_CONNECT_BIT) == 0U);
    }

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel));
        data->spim->PSEL.MOSI = data->spim_mosi_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLUP);
        data->spim->PSEL.MISO = data->spim_miso_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_sclk_psel_saved) {
        nrf_gpio_cfg_default(paw32xx_nrf52_psel_to_pin(data->spim_sclk_psel));
        data->spim->PSEL.SCK = data->spim_sclk_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_bus_pins_pulldown(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel), NRF_GPIO_PIN_PULLDOWN);
        data->spim->PSEL.MOSI = data->spim_mosi_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLDOWN);
        data->spim->PSEL.MISO = data->spim_miso_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_sclk_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_sclk_psel), NRF_GPIO_PIN_PULLDOWN);
        data->spim->PSEL.SCK = data->spim_sclk_psel | PAW32XX_NRF_PSEL_CONNECT_BIT;
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_sdio_connect(struct paw32xx_data *data) {
#if defined(CONFIG_SOC_SERIES_NRF52X)
    if (data->spim == NULL) {
        return;
    }

    if (data->spim_mosi_psel_saved) {
        nrf_gpio_cfg_output(paw32xx_nrf52_psel_to_pin(data->spim_mosi_psel));
        data->spim->PSEL.MOSI = data->spim_mosi_psel & ~PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_miso_psel_saved) {
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_NOPULL);
        data->spim->PSEL.MISO = data->spim_miso_psel & ~PAW32XX_NRF_PSEL_CONNECT_BIT;
    }

    if (data->spim_sclk_psel_saved) {
        nrf_gpio_cfg_output(paw32xx_nrf52_psel_to_pin(data->spim_sclk_psel));
        data->spim->PSEL.SCK = data->spim_sclk_psel & ~PAW32XX_NRF_PSEL_CONNECT_BIT;
    }
#else
    ARG_UNUSED(data);
#endif
}

static void paw32xx_spi_transaction_begin(const struct device *dev) {
    struct paw32xx_data *data = dev->data;

    paw32xx_sdio_connect(data);
    paw32xx_nrf52_spim_activate(data);
}

static void paw32xx_spi_transaction_end(const struct device *dev) {
    struct paw32xx_data *data = dev->data;

    paw32xx_sdio_disconnect(data);
    paw32xx_nrf52_spim_deactivate(data);
}

static int paw32xx_force_cs(const struct device *dev, bool force_low) {
    const struct paw32xx_config *cfg = dev->config;
    const struct gpio_dt_spec *cs = NULL;
    int ret;

    if (cfg->spi.config.cs.gpio.port != NULL) {
        cs = &cfg->spi.config.cs.gpio;
    }

    if (cs == NULL || cs->port == NULL || !device_is_ready(cs->port)) {
        LOG_ERR("CS GPIO not defined or not ready");
        return -ENODEV;
    }

    ret = gpio_pin_set_dt(cs, force_low ? 1 : 0);
    if (ret < 0) {
        LOG_ERR("Failed to drive CS pin: %d", ret);
        return ret;
    }

    return 0;
}

static int paw32xx_gpio_raw_get(const struct gpio_dt_spec *gpio) {
    if (gpio == NULL || gpio->port == NULL || !gpio_is_ready_dt(gpio)) {
        return -ENODEV;
    }

    return gpio_pin_get_raw(gpio->port, gpio->pin);
}

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
static int paw32xx_power_on_without_cycle(const struct device *dev) {
    const struct paw32xx_config *cfg = dev->config;
    const struct gpio_dt_spec *cs = &cfg->spi.config.cs.gpio;
    int ret;

    LOG_INF("PAW3222 initial power on without cycle: wait=%d ms",
            CONFIG_PAW3222_DIAG_INIT_POWER_ON_WAIT_MS);

    if (!gpio_is_ready_dt(&cfg->power_gpio)) {
        LOG_ERR("%s is not ready", cfg->power_gpio.port->name);
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&cfg->power_gpio, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        LOG_ERR("Power pin active configuration failed: %d", ret);
        return ret;
    }

    ret = gpio_pin_configure_dt(cs, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        LOG_ERR("CS inactive configuration failed: %d", ret);
        return ret;
    }

    ret = paw32xx_force_cs(dev, false);
    if (ret < 0) {
        return ret;
    }

    if (CONFIG_PAW3222_DIAG_INIT_POWER_ON_WAIT_MS > 0) {
        k_sleep(K_MSEC(CONFIG_PAW3222_DIAG_INIT_POWER_ON_WAIT_MS));
    }

    LOG_INF("PAW3222 initial power on without cycle complete: power_logic=%d power_raw=%d "
            "cs_logic=%d cs_raw=%d",
            gpio_pin_get_dt(&cfg->power_gpio), paw32xx_gpio_raw_get(&cfg->power_gpio),
            gpio_pin_get_dt(cs), paw32xx_gpio_raw_get(cs));

    return 0;
}

static int paw32xx_power_cycle(const struct device *dev) {
    const struct paw32xx_config *cfg = dev->config;
    struct paw32xx_data *data = dev->data;
    const struct gpio_dt_spec *cs = &cfg->spi.config.cs.gpio;
    int ret;

    LOG_INF("PAW3222 hard power cycle start: off_delay=%d ms on_delay=%d ms",
            CONFIG_PAW3222_DIAG_POWER_OFF_DELAY_MS, CONFIG_PAW3222_DIAG_POWER_ON_DELAY_MS);

    if (!gpio_is_ready_dt(&cfg->power_gpio)) {
        LOG_ERR("%s is not ready", cfg->power_gpio.port->name);
        return -ENODEV;
    }

    paw32xx_nrf52_spim_deactivate(data);
    paw32xx_sdio_disconnect(data);
    paw32xx_bus_pins_pulldown(data);

    ret = gpio_pin_configure_dt(cs, GPIO_INPUT | GPIO_PULL_DOWN);
    if (ret < 0) {
        LOG_ERR("CS pulldown configuration failed: %d", ret);
        return ret;
    }

    if (gpio_is_ready_dt(&cfg->irq_gpio)) {
        ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT | GPIO_PULL_DOWN);
        if (ret < 0) {
            LOG_ERR("IRQ pulldown configuration failed: %d", ret);
            return ret;
        }
    }

    ret = gpio_pin_configure_dt(&cfg->power_gpio, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        LOG_ERR("Power pin configuration failed: %d", ret);
        return ret;
    }

    k_sleep(K_MSEC(CONFIG_PAW3222_DIAG_POWER_OFF_DELAY_MS));

    ret = gpio_pin_set_dt(&cfg->power_gpio, 1);
    if (ret < 0) {
        LOG_ERR("Power pin set failed: %d", ret);
        return ret;
    }

    k_sleep(K_MSEC(CONFIG_PAW3222_DIAG_POWER_ON_DELAY_MS));

    ret = gpio_pin_configure_dt(cs, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        LOG_ERR("CS inactive configuration failed: %d", ret);
        return ret;
    }

    if (gpio_is_ready_dt(&cfg->irq_gpio)) {
        ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
        if (ret < 0) {
            LOG_ERR("IRQ input configuration failed: %d", ret);
            return ret;
        }
    }

    ret = paw32xx_force_cs(dev, false);
    if (ret < 0) {
        return ret;
    }

    LOG_INF("PAW3222 hard power cycle complete: power_logic=%d power_raw=%d cs_logic=%d "
            "cs_raw=%d irq_logic=%d irq_raw=%d",
            gpio_pin_get_dt(&cfg->power_gpio), paw32xx_gpio_raw_get(&cfg->power_gpio),
            gpio_pin_get_dt(cs), paw32xx_gpio_raw_get(cs),
            gpio_is_ready_dt(&cfg->irq_gpio) ? gpio_pin_get_dt(&cfg->irq_gpio) : -ENODEV,
            paw32xx_gpio_raw_get(&cfg->irq_gpio));

    return 0;
}
#endif

// Define a custom sign_extend function to avoid conflict with Zephyr's implementation
static inline int32_t _sign_extend(uint32_t value, uint8_t index) {
    __ASSERT_NO_MSG(index <= 31);

    uint8_t shift = 31 - index;

    return (int32_t)(value << shift) >> shift;
}

#if IS_ENABLED(CONFIG_PAW3222_DIAG_12BIT_MODE) || IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
static int16_t paw32xx_decode_12(uint8_t lo, uint8_t hi_nibble) {
    return (int16_t)_sign_extend((uint16_t)lo | ((uint16_t)(hi_nibble & 0x0f) << 8), 11);
}
#endif

#if IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
struct paw32xx_motion_packet {
    uint8_t motion;
    uint8_t x_raw;
    uint8_t y_raw;
    uint8_t xy_hi;
    uint8_t motion_after;
    uint8_t iqc;
    uint8_t shutter;
    uint8_t frame_avg;
    int16_t x8;
    int16_t y8;
    int16_t x12;
    int16_t y12;
};
#endif

static int paw32xx_read_reg(const struct device *dev, uint8_t addr, uint8_t *value) {
    const struct paw32xx_config *cfg = dev->config;
    int ret;

    addr &= ~SPI_WRITE;

#if IS_ENABLED(CONFIG_PAW3222_DIAG_SPLIT_READ)
    uint8_t data = 0;
    struct spi_config spi_config = cfg->spi.config;
    const struct spi_buf tx_buf = {
        .buf = &addr,
        .len = sizeof(addr),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };
    const struct spi_buf rx_buf = {
        .buf = &data,
        .len = sizeof(data),
    };
    const struct spi_buf_set rx = {
        .buffers = &rx_buf,
        .count = 1,
    };

    spi_config.cs = (struct spi_cs_control){0};

    paw32xx_spi_transaction_begin(dev);
    ret = paw32xx_force_cs(dev, true);
    if (ret < 0) {
        goto split_read_end;
    }

    ret = spi_write(cfg->spi.bus, &spi_config, &tx);
    if (ret < 0) {
        goto split_read_release_cs;
    }

    k_busy_wait(CONFIG_PAW3222_DIAG_READ_DELAY_US);

    ret = spi_read(cfg->spi.bus, &spi_config, &rx);
    if (ret == 0) {
        *value = data;
    }

split_read_release_cs:
    {
        int cs_ret = paw32xx_force_cs(dev, false);
        if (ret == 0 && cs_ret < 0) {
            ret = cs_ret;
        }
    }

split_read_end:
    paw32xx_spi_transaction_end(dev);
    return ret;
#else
    const struct spi_buf tx_buf = {
        .buf = &addr,
        .len = sizeof(addr),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };

    struct spi_buf rx_buf[] = {
        {
            .buf = NULL,
            .len = sizeof(addr),
        },
        {
            .buf = value,
            .len = 1,
        },
    };
    const struct spi_buf_set rx = {
        .buffers = rx_buf,
        .count = ARRAY_SIZE(rx_buf),
    };

    paw32xx_spi_transaction_begin(dev);
    ret = spi_transceive_dt(&cfg->spi, &tx, &rx);
    paw32xx_spi_transaction_end(dev);

    return ret;
#endif
}

static int paw32xx_write_reg(const struct device *dev, uint8_t addr, uint8_t value) {
    const struct paw32xx_config *cfg = dev->config;
    int ret;

    uint8_t write_buf[] = {addr | SPI_WRITE, value};
    const struct spi_buf tx_buf = {
        .buf = write_buf,
        .len = sizeof(write_buf),
    };
    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };

    paw32xx_spi_transaction_begin(dev);
    ret = spi_write_dt(&cfg->spi, &tx);
    paw32xx_spi_transaction_end(dev);

    return ret;
}

static int paw32xx_update_reg(const struct device *dev, uint8_t addr, uint8_t mask, uint8_t value) {
    uint8_t val;
    int ret;

    ret = paw32xx_read_reg(dev, addr, &val);
    if (ret < 0) {
        return ret;
    }

    val = (val & ~mask) | (value & mask);

    ret = paw32xx_write_reg(dev, addr, val);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

#if !IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
static int paw32xx_read_xy(const struct device *dev, int16_t *x, int16_t *y) {
    uint8_t x_raw;
    uint8_t y_raw;
    int ret;
#if IS_ENABLED(CONFIG_PAW3222_DIAG_12BIT_MODE)
    uint8_t xy_hi;
#endif

    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_X, &x_raw);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_Y, &y_raw);
    if (ret < 0) {
        return ret;
    }

#if IS_ENABLED(CONFIG_PAW3222_DIAG_12BIT_MODE)
    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_XY_HI, &xy_hi);
    if (ret < 0) {
        return ret;
    }

    *x = paw32xx_decode_12(x_raw, xy_hi >> 4);
    *y = paw32xx_decode_12(y_raw, xy_hi);
#else
    *x = (int16_t)_sign_extend(x_raw, PAW32XX_DATA_SIZE_BITS - 1);
    *y = (int16_t)_sign_extend(y_raw, PAW32XX_DATA_SIZE_BITS - 1);
#endif

    return 0;
}
#endif

#if IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
static int paw32xx_read_motion_packet(const struct device *dev, struct paw32xx_motion_packet *pkt) {
    int ret;

    *pkt = (struct paw32xx_motion_packet){0};

    ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &pkt->motion);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_X, &pkt->x_raw);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_Y, &pkt->y_raw);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_XY_HI, &pkt->xy_hi);
    if (ret < 0) {
        return ret;
    }

    pkt->x8 = (int16_t)_sign_extend(pkt->x_raw, 7);
    pkt->y8 = (int16_t)_sign_extend(pkt->y_raw, 7);
    pkt->x12 = paw32xx_decode_12(pkt->x_raw, pkt->xy_hi >> 4);
    pkt->y12 = paw32xx_decode_12(pkt->y_raw, pkt->xy_hi);

    ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &pkt->motion_after);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_IQC, &pkt->iqc);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_SHUTTER, &pkt->shutter);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_FRAME_AVG, &pkt->frame_avg);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

static void paw32xx_log_motion_packet(const struct device *dev, const char *reason,
                                      const struct paw32xx_motion_packet *pkt) {
    struct paw32xx_data *data = dev->data;
    const struct paw32xx_config *cfg = dev->config;
    int irq_pin = gpio_is_ready_dt(&cfg->irq_gpio) ? gpio_pin_get_dt(&cfg->irq_gpio) : -ENODEV;
    int irq_raw = paw32xx_gpio_raw_get(&cfg->irq_gpio);

    data->raw_log_count++;

    LOG_INF("PAW3222 raw packet: n=%u reason=%s m1=0x%02x xl=0x%02x yl=0x%02x hi=0x%02x "
            "m2=0x%02x valid=%d dxovf=%d dyovf=%d reserved=0x%02x irq_pin=%d irq_raw=%d",
            (unsigned int)data->raw_log_count, reason, pkt->motion, pkt->x_raw, pkt->y_raw,
            pkt->xy_hi, pkt->motion_after, (pkt->motion & MOTION_STATUS_MOTION) != 0,
            (pkt->motion & MOTION_STATUS_DX_OVF) != 0,
            (pkt->motion & MOTION_STATUS_DY_OVF) != 0,
            pkt->motion & MOTION_STATUS_RESERVED_MASK, irq_pin, irq_raw);
    LOG_INF("PAW3222 raw decode: n=%u reason=%s dx8=%d dy8=%d dx12=%d dy12=%d iqc=0x%02x "
            "shutter=0x%02x frame_avg=0x%02x",
            (unsigned int)data->raw_log_count, reason, pkt->x8, pkt->y8, pkt->x12, pkt->y12,
            pkt->iqc, pkt->shutter, pkt->frame_avg);
}
#endif

static int paw32xx_interrupt_configure(const struct device *dev, gpio_flags_t flags) {
    const struct paw32xx_config *cfg = dev->config;

    if (!gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    return gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, flags);
}

static int paw32xx_interrupt_enable(const struct device *dev) {
    return paw32xx_interrupt_configure(dev, GPIO_INT_LEVEL_LOW);
}

static int paw32xx_interrupt_disable(const struct device *dev) {
    return paw32xx_interrupt_configure(dev, GPIO_INT_DISABLE);
}

static void paw32xx_motion_timer_handler(struct k_timer *timer) {
    struct paw32xx_data *data = CONTAINER_OF(timer, struct paw32xx_data, motion_timer);
    k_work_submit(&data->motion_work);
}

#if IS_ENABLED(CONFIG_PAW3222_DIAG_FORCE_POLLING)
static void paw32xx_poll_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct paw32xx_data *data = CONTAINER_OF(dwork, struct paw32xx_data, poll_work);
    const struct paw32xx_config *cfg = data->dev->config;

    data->poll_count++;
    if (paw32xx_diag_should_log(data->poll_count)) {
        LOG_INF("PAW3222 force poll: count=%u irq=%u work=%u sample=%u irq_pin=%d",
                (unsigned int)data->poll_count, (unsigned int)data->motion_irq_count,
                (unsigned int)data->motion_work_count, (unsigned int)data->motion_sample_count,
                gpio_pin_get_dt(&cfg->irq_gpio));
    }

    k_work_submit(&data->motion_work);
    k_work_schedule(&data->poll_work, K_MSEC(CONFIG_PAW3222_DIAG_POLL_INTERVAL_MS));
}
#endif

static void paw32xx_motion_work_handler(struct k_work *work) {
    struct paw32xx_data *data = CONTAINER_OF(work, struct paw32xx_data, motion_work);
    const struct device *dev = data->dev;
    const struct paw32xx_config *cfg = dev->config;
    uint8_t val;
    int16_t x, y;
    int ret;
#if IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
    struct paw32xx_motion_packet pkt;
#endif

    data->motion_work_count++;
    if (paw32xx_diag_should_log(data->motion_work_count)) {
        LOG_INF("PAW3222 motion work: count=%u irq=%u irq_pin=%d",
                (unsigned int)data->motion_work_count, (unsigned int)data->motion_irq_count,
                gpio_pin_get_dt(&cfg->irq_gpio));
    }

#if IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
    ret = paw32xx_read_motion_packet(dev, &pkt);
    val = pkt.motion;
#else
    ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &val);
#endif
    if (ret < 0) {
        LOG_ERR("PAW3222 motion packet read failed: %d; re-enabling IRQ", ret);
        paw32xx_interrupt_enable(dev);
        return;
    }

    if ((val & MOTION_STATUS_MOTION) == 0x00) {
        data->no_motion_count++;
        if (paw32xx_diag_should_log(data->no_motion_count)) {
            LOG_INF("PAW3222 no motion: count=%u motion=0x%02x irq_pin=%d",
                    (unsigned int)data->no_motion_count, val, gpio_pin_get_dt(&cfg->irq_gpio));
        }

#if IS_ENABLED(CONFIG_PAW3222_DIAG_LOG_NO_MOTION_DELTAS)
        if (paw32xx_diag_should_log(data->no_motion_count)) {
            paw32xx_log_motion_packet(dev, "no-motion", &pkt);
        }
#endif

        // No motion detected, re-enable interrupts and wait for next interrupt
        paw32xx_interrupt_enable(dev);

        if (gpio_pin_get_dt(&cfg->irq_gpio) == 0) {
            return;
        }
    }

#if IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
#if IS_ENABLED(CONFIG_PAW3222_DIAG_12BIT_MODE)
    x = pkt.x12;
    y = pkt.y12;
#else
    x = pkt.x8;
    y = pkt.y8;
#endif
    ret = 0;
#else
    ret = paw32xx_read_xy(dev, &x, &y);
#endif
    if (ret < 0) {
        LOG_ERR("PAW3222 delta read failed: %d; re-enabling IRQ", ret);
        paw32xx_interrupt_enable(dev);
        return;
    }

    data->motion_sample_count++;
    if (paw32xx_diag_should_log(data->motion_sample_count)) {
        LOG_INF("PAW3222 sample: count=%u irq=%u work=%u motion=0x%02x x=%d y=%d irq_pin=%d",
                (unsigned int)data->motion_sample_count, (unsigned int)data->motion_irq_count,
                (unsigned int)data->motion_work_count, val, x, y, gpio_pin_get_dt(&cfg->irq_gpio));
#if IS_ENABLED(CONFIG_PAW3222_DIAG_RAW_BURST_LOG)
        paw32xx_log_motion_packet(dev, "sample", &pkt);
#endif
    }

    LOG_DBG("x=%4d y=%4d", x, y);

    input_report_rel(data->dev, INPUT_REL_X, x, false, K_FOREVER);
    input_report_rel(data->dev, INPUT_REL_Y, y, true, K_FOREVER);

    // Schedule next check after 15ms without using interrupts
    k_timer_start(&data->motion_timer, K_MSEC(15), K_NO_WAIT);
}

static void paw32xx_motion_handler(const struct device *gpio_dev, struct gpio_callback *cb,
                                   uint32_t pins) {
    struct paw32xx_data *data = CONTAINER_OF(cb, struct paw32xx_data, motion_cb);
    const struct device *dev = data->dev;

    ARG_UNUSED(gpio_dev);
    ARG_UNUSED(pins);

    data->motion_irq_count++;

    // Disable interrupts while timer is active
    paw32xx_interrupt_disable(dev);

    // Cancel any pending timer
    k_timer_stop(&data->motion_timer);

    // Process motion
    k_work_submit(&data->motion_work);
}

static void paw32xx_diag_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct paw32xx_data *data = CONTAINER_OF(dwork, struct paw32xx_data, diag_work);
    const struct device *dev = data->dev;
    const struct paw32xx_config *cfg = dev->config;
    uint8_t product_id = 0;
    uint8_t product_id2 = 0;
    uint8_t motion = 0;
    uint8_t operation_mode = 0;
    uint8_t configuration = 0;
    uint8_t mouse_option = 0;
    uint8_t iqc = 0;
    uint8_t shutter = 0;
    uint8_t frame_avg = 0;
    int product_ret;
    int product2_ret;
    int motion_ret;
    int operation_ret;
    int configuration_ret;
    int mouse_option_ret;
    int iqc_ret;
    int shutter_ret;
    int frame_avg_ret;
    int irq_pin = -ENODEV;
    int irq_raw = -ENODEV;
    int power_pin = -ENODEV;
    int power_raw = -ENODEV;

    if (gpio_is_ready_dt(&cfg->irq_gpio)) {
        irq_pin = gpio_pin_get_dt(&cfg->irq_gpio);
        irq_raw = paw32xx_gpio_raw_get(&cfg->irq_gpio);
    }

    if (cfg->power_gpio.port != NULL && gpio_is_ready_dt(&cfg->power_gpio)) {
        power_pin = gpio_pin_get_dt(&cfg->power_gpio);
        power_raw = paw32xx_gpio_raw_get(&cfg->power_gpio);
    }

    product_ret = paw32xx_read_reg(dev, PAW32XX_PRODUCT_ID1, &product_id);
    product2_ret = paw32xx_read_reg(dev, PAW32XX_PRODUCT_ID2, &product_id2);
    motion_ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &motion);
    operation_ret = paw32xx_read_reg(dev, PAW32XX_OPERATION_MODE, &operation_mode);
    configuration_ret = paw32xx_read_reg(dev, PAW32XX_CONFIGURATION, &configuration);
    mouse_option_ret = paw32xx_read_reg(dev, PAW32XX_MOUSE_OPTION, &mouse_option);
    iqc_ret = paw32xx_read_reg(dev, PAW32XX_IQC, &iqc);
    shutter_ret = paw32xx_read_reg(dev, PAW32XX_SHUTTER, &shutter);
    frame_avg_ret = paw32xx_read_reg(dev, PAW32XX_FRAME_AVG, &frame_avg);

    data->diag_report_count++;
    LOG_INF("PAW3222 diag status: report=%u pid=%d/0x%02x pid2=%d/0x%02x motion=%d/0x%02x "
            "op=%d/0x%02x cfg=%d/0x%02x mouse=%d/0x%02x irq_pin=%d irq_raw=%d "
            "power_pin=%d power_raw=%d",
            (unsigned int)data->diag_report_count, product_ret, product_id, product2_ret,
            product_id2, motion_ret, motion, operation_ret, operation_mode, configuration_ret,
            configuration, mouse_option_ret, mouse_option, irq_pin, irq_raw, power_pin,
            power_raw);
    LOG_INF("PAW3222 diag counters: report=%u irq=%u work=%u sample=%u no_motion=%u poll=%u "
            "raw=%u iqc=%d/0x%02x shutter=%d/0x%02x frame=%d/0x%02x",
            (unsigned int)data->diag_report_count, (unsigned int)data->motion_irq_count,
            (unsigned int)data->motion_work_count, (unsigned int)data->motion_sample_count,
            (unsigned int)data->no_motion_count, (unsigned int)data->poll_count,
            (unsigned int)data->raw_log_count, iqc_ret, iqc, shutter_ret, shutter, frame_avg_ret,
            frame_avg);

    if (data->diag_report_count < DIAG_STATUS_MAX_REPORTS) {
        k_work_schedule(&data->diag_work, K_MSEC(DIAG_STATUS_INTERVAL_MS));
    }
}

int paw32xx_set_resolution(const struct device *dev, uint16_t res_cpi) {
    uint8_t val;
    int ret;

    if (!IN_RANGE(res_cpi, RES_MIN, RES_MAX)) {
        LOG_ERR("res_cpi out of range: %d", res_cpi);
        return -EINVAL;
    }

    val = res_cpi / RES_STEP;

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_DISABLE);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_CPI_X, val);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_CPI_Y, val);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_ENABLE);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

int paw32xx_force_awake(const struct device *dev, bool enable) {
    uint8_t val = enable ? 0 : OPERATION_MODE_SLP_MASK;
    int ret;

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_DISABLE);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_update_reg(dev, PAW32XX_OPERATION_MODE, OPERATION_MODE_SLP_MASK, val);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_ENABLE);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

#if IS_ENABLED(CONFIG_PAW3222_DIAG_REFERENCE_INIT_SEQUENCE)
struct paw32xx_reg_value {
    uint8_t addr;
    uint8_t value;
};

static int paw32xx_apply_reference_init_sequence(const struct device *dev) {
    static const struct paw32xx_reg_value init_sequence[] = {
        {PAW32XX_WRITE_PROTECT, WRITE_PROTECT_DISABLE},
        {PAW32XX_CPI_X, 0x23},
        {PAW32XX_CPI_Y, 0x24},
        {PAW32XX_MOUSE_OPTION, 0x1c},
        {PAW32XX_OPERATION_MODE, 0xa1},
        {0x2b, 0x6d},
        {0x30, 0x2e},
        {0x5c, 0xdf},
        {0x7f, 0x01},
        {PAW32XX_CONFIGURATION, 0x14},
        {0x31, 0x25},
        {0x34, 0xc4},
        {0x36, 0xcc},
        {0x37, 0x42},
        {0x38, 0x01},
        {0x3a, 0x76},
        {0x3b, 0x34},
        {0x42, 0x39},
        {0x43, 0xf2},
        {0x44, 0x39},
        {0x45, 0xf0},
        {0x46, 0x12},
        {0x47, 0x39},
        {0x48, 0xe3},
        {0x49, 0x48},
        {0x4a, 0xd3},
        {0x4b, 0x98},
        {0x64, 0x46},
        {0x71, 0x28},
        {0x72, 0x28},
        {0x7f, 0x00},
        {PAW32XX_WRITE_PROTECT, WRITE_PROTECT_ENABLE},
    };

    LOG_INF("PAW3222 reference init sequence start");

    for (size_t i = 0; i < ARRAY_SIZE(init_sequence); i++) {
        int ret = paw32xx_write_reg(dev, init_sequence[i].addr, init_sequence[i].value);

        if (ret < 0) {
            LOG_ERR("PAW3222 reference init write failed: index=%u reg=0x%02x val=0x%02x ret=%d",
                    (unsigned int)i, init_sequence[i].addr, init_sequence[i].value, ret);
            return ret;
        }
    }

    LOG_INF("PAW3222 reference init sequence complete");

    return 0;
}
#endif

#if IS_ENABLED(CONFIG_PAW3222_DIAG_12BIT_MODE)
static int paw32xx_set_12bit_mode(const struct device *dev, bool enable) {
    uint8_t val = enable ? MOUSE_OPTION_12BIT_MODE : 0;
    int ret;

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_DISABLE);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_MOUSE_OPTION, val);
    if (ret < 0) {
        return ret;
    }

    ret = paw32xx_write_reg(dev, PAW32XX_WRITE_PROTECT, WRITE_PROTECT_ENABLE);
    if (ret < 0) {
        return ret;
    }

    LOG_INF("PAW3222 12-bit mode=%d mouse_option=0x%02x", enable, val);

    return 0;
}
#endif

static int paw32xx_configure(const struct device *dev) {
    const struct paw32xx_config *cfg = dev->config;
    uint8_t val = 0;
    uint8_t product_id2 = 0;
    bool force_awake = cfg->force_awake || IS_ENABLED(CONFIG_PAW3222_DIAG_FORCE_AWAKE);
    int ret;
    int retry_count = 10;

    LOG_INF("PAW3222 configure start");

    // Check if the device is ready
    while (retry_count--) {
        ret = paw32xx_read_reg(dev, PAW32XX_PRODUCT_ID1, &val);
        if (ret < 0) {
            LOG_WRN("PAW3222 product id read failed: ret=%d retries_left=%d", ret, retry_count);
            if (retry_count == 0) {
                return ret;
            }
#if DT_INST_NODE_HAS_PROP(0, power_gpios)
            ret = paw32xx_power_cycle(dev);
            if (ret < 0) {
                return ret;
            }
#else
            k_sleep(K_MSEC(100)); // Wait before retrying
#endif
            continue;
        }

        if (val != PRODUCT_ID_PAW32XX) {
            LOG_ERR("Invalid product id: %02x", val);

            if (retry_count == 0) {
                return -ENODEV; // Device not ready after retries
            }
#if DT_INST_NODE_HAS_PROP(0, power_gpios)
            ret = paw32xx_power_cycle(dev);
            if (ret < 0) {
                return ret;
            }
#else
            k_sleep(K_MSEC(100)); // Wait before retrying
#endif
            continue;
        }
        else {
            LOG_INF("PAW3222 product id ok: 0x%02x", val);
            ret = paw32xx_read_reg(dev, PAW32XX_PRODUCT_ID2, &product_id2);
            if (ret < 0) {
                LOG_WRN("PAW3222 product id2 read failed: %d", ret);
            } else {
                LOG_INF("PAW3222 product id2: 0x%02x expected=0x%02x", product_id2,
                        PRODUCT_ID2_PAW3222);
            }
            break; // Device is ready
        }
    }

    ret = paw32xx_update_reg(dev, PAW32XX_CONFIGURATION, CONFIGURATION_RESET, CONFIGURATION_RESET);
    if (ret < 0) {
        LOG_ERR("PAW3222 reset command failed: %d", ret);
        return ret;
    }

    k_sleep(K_MSEC(CONFIG_PAW3222_DIAG_RESET_DELAY_MS));

#if IS_ENABLED(CONFIG_PAW3222_DIAG_REFERENCE_INIT_SEQUENCE)
    ret = paw32xx_apply_reference_init_sequence(dev);
    if (ret < 0) {
        LOG_ERR("PAW3222 reference init sequence failed: %d", ret);
        return ret;
    }
#endif

    if (cfg->res_cpi > 0) {
        ret = paw32xx_set_resolution(dev, cfg->res_cpi);
        if (ret < 0) {
            LOG_ERR("PAW3222 set resolution failed: %d", ret);
        } else {
            LOG_INF("PAW3222 resolution set: %d cpi", cfg->res_cpi);
        }
    }

#if IS_ENABLED(CONFIG_PAW3222_DIAG_12BIT_MODE)
    ret = paw32xx_set_12bit_mode(dev, true);
    if (ret < 0) {
        LOG_ERR("PAW3222 12-bit mode configure failed: %d", ret);
        return ret;
    }
#endif

    ret = paw32xx_force_awake(dev, force_awake);
    if (ret < 0) {
        LOG_ERR("PAW3222 force awake configure failed: %d", ret);
    } else {
        LOG_INF("PAW3222 force_awake=%d configured", force_awake);
    }

    // Dummy reads to clear any residual data
    ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &val);
    LOG_INF("PAW3222 dummy motion read: ret=%d val=0x%02x", ret, val);
    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_X, &val);
    LOG_INF("PAW3222 dummy x read: ret=%d val=0x%02x", ret, val);
    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_Y, &val);
    LOG_INF("PAW3222 dummy y read: ret=%d val=0x%02x", ret, val);
    ret = paw32xx_read_reg(dev, PAW32XX_DELTA_XY_HI, &val);
    LOG_INF("PAW3222 dummy xy_hi read: ret=%d val=0x%02x", ret, val);

    LOG_INF("PAW3222 configure complete");

    return 0;
}

#if IS_ENABLED(CONFIG_PAW3222_DIAG_DELAYED_REINIT)
static void paw32xx_reinit_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct paw32xx_data *data = CONTAINER_OF(dwork, struct paw32xx_data, reinit_work);
    const struct device *dev = data->dev;
    const struct paw32xx_config *cfg = dev->config;
    uint8_t product_id = 0;
    uint8_t motion = 0;
    int ret;

    data->reinit_count++;
    LOG_INF("PAW3222 delayed reinit start: count=%u irq_pin=%d power_pin=%d",
            (unsigned int)data->reinit_count, gpio_pin_get_dt(&cfg->irq_gpio),
            cfg->power_gpio.port ? gpio_pin_get_dt(&cfg->power_gpio) : -ENODEV);

    k_timer_stop(&data->motion_timer);
    ret = paw32xx_interrupt_disable(dev);
    if (ret < 0) {
        LOG_WRN("PAW3222 delayed reinit IRQ disable failed: %d", ret);
    }

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
    ret = paw32xx_power_cycle(dev);
    if (ret < 0) {
        LOG_ERR("PAW3222 delayed reinit power cycle failed: %d", ret);
        return;
    }
#endif

    ret = paw32xx_configure(dev);
    if (ret < 0) {
        LOG_ERR("PAW3222 delayed reinit configure failed: %d", ret);
        return;
    }

    ret = paw32xx_interrupt_enable(dev);
    if (ret < 0) {
        LOG_ERR("PAW3222 delayed reinit IRQ enable failed: %d", ret);
        return;
    }

    ret = paw32xx_read_reg(dev, PAW32XX_PRODUCT_ID1, &product_id);
    if (ret < 0) {
        LOG_WRN("PAW3222 delayed reinit product read failed: %d", ret);
    }
    ret = paw32xx_read_reg(dev, PAW32XX_MOTION, &motion);
    if (ret < 0) {
        LOG_WRN("PAW3222 delayed reinit motion read failed: %d", ret);
    }

    LOG_INF("PAW3222 delayed reinit complete: pid=0x%02x motion=0x%02x irq_pin=%d power_pin=%d",
            product_id, motion, gpio_pin_get_dt(&cfg->irq_gpio),
            cfg->power_gpio.port ? gpio_pin_get_dt(&cfg->power_gpio) : -ENODEV);
}
#endif

static int paw32xx_init(const struct device *dev) {
    const struct paw32xx_config *cfg = dev->config;
    struct paw32xx_data *data = dev->data;
    int ret;

    LOG_INF("PAW3222 init start: spi=%s irq=%s/%u power=%s/%u", cfg->spi.bus->name,
            cfg->irq_gpio.port ? cfg->irq_gpio.port->name : "none",
            (unsigned int)cfg->irq_gpio.pin,
            cfg->power_gpio.port ? cfg->power_gpio.port->name : "none",
            (unsigned int)cfg->power_gpio.pin);

    if (!spi_is_ready_dt(&cfg->spi)) {
        LOG_ERR("%s is not ready", cfg->spi.bus->name);
        return -ENODEV;
    }

#if defined(CONFIG_SOC_SERIES_NRF52X)
    data->spim = paw32xx_nrf52_spim_from_bus(dev);
#endif

    paw32xx_sdio_init(data);
    paw32xx_sdio_disconnect(data);

    data->dev = dev;

    k_work_init(&data->motion_work, paw32xx_motion_work_handler);
    k_work_init_delayable(&data->diag_work, paw32xx_diag_work_handler);
#if IS_ENABLED(CONFIG_PAW3222_DIAG_FORCE_POLLING)
    k_work_init_delayable(&data->poll_work, paw32xx_poll_work_handler);
#endif
#if IS_ENABLED(CONFIG_PAW3222_DIAG_DELAYED_REINIT)
    k_work_init_delayable(&data->reinit_work, paw32xx_reinit_work_handler);
#endif
    // Initialize the timer for delayed motion checks
    k_timer_init(&data->motion_timer, paw32xx_motion_timer_handler, NULL);

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
    // Initialize power GPIO if defined
#if IS_ENABLED(CONFIG_PAW3222_DIAG_SKIP_INIT_POWER_CYCLE)
    ret = paw32xx_power_on_without_cycle(dev);
#else
    ret = paw32xx_power_cycle(dev);
#endif
    if (ret != 0) {
        return ret;
    }
#endif

    if (!gpio_is_ready_dt(&cfg->irq_gpio)) {
        LOG_ERR("%s is not ready", cfg->irq_gpio.port->name);
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    if (ret != 0) {
        LOG_ERR("Motion pin configuration failed: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->motion_cb, paw32xx_motion_handler, BIT(cfg->irq_gpio.pin));

    ret = gpio_add_callback_dt(&cfg->irq_gpio, &data->motion_cb);
    if (ret < 0) {
        LOG_ERR("Could not set motion callback: %d", ret);
        return ret;
    }

    ret = paw32xx_configure(dev);
    if (ret != 0) {
        LOG_ERR("Device configuration failed: %d", ret);
        return ret;
    }

    ret = paw32xx_interrupt_enable(dev);
    if (ret != 0) {
        LOG_ERR("Motion interrupt configuration failed: %d", ret);
        return ret;
    }
    LOG_INF("PAW3222 motion IRQ enabled");

    LOG_INF("PAW3222 runtime power management disabled");

    LOG_INF("PAW3222 init complete");
#if IS_ENABLED(CONFIG_PAW3222_DIAG_FORCE_POLLING)
    LOG_INF("PAW3222 force polling enabled: interval=%d ms",
            CONFIG_PAW3222_DIAG_POLL_INTERVAL_MS);
    k_work_schedule(&data->poll_work, K_MSEC(CONFIG_PAW3222_DIAG_POLL_INTERVAL_MS));
#endif
#if IS_ENABLED(CONFIG_PAW3222_DIAG_DELAYED_REINIT)
    LOG_INF("PAW3222 delayed reinit enabled: delay=%d ms",
            CONFIG_PAW3222_DIAG_REINIT_DELAY_MS);
    k_work_schedule(&data->reinit_work, K_MSEC(CONFIG_PAW3222_DIAG_REINIT_DELAY_MS));
#endif
    k_work_schedule(&data->diag_work, K_MSEC(DIAG_STATUS_DELAY_MS));

    return 0;
}

#ifdef CONFIG_PM_DEVICE
static int paw32xx_pm_action(const struct device *dev, enum pm_device_action action) {
    const struct paw32xx_config *cfg = dev->config;
    struct paw32xx_data *data = dev->data;
    int ret;
    uint8_t val;

    switch (action) {
    case PM_DEVICE_ACTION_SUSPEND:
        // Disable IRQ interrupt
        ret = paw32xx_interrupt_disable(dev);
        if (ret < 0) {
            LOG_ERR("Failed to disable IRQ interrupt: %d", ret);
            return ret;
        }

        // Disconnect IRQ GPIO
        ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_DISCONNECTED);
        if (ret < 0) {
            LOG_ERR("Failed to disconnect IRQ GPIO: %d", ret);
            return ret;
        }

        val = CONFIGURATION_PD_ENH;
        ret = paw32xx_update_reg(dev, PAW32XX_CONFIGURATION, CONFIGURATION_PD_ENH, val);
        if (ret < 0) {
            return ret;
        }

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
        // Power off the device
        gpio_pin_configure_dt(&cfg->spi.config.cs.gpio, GPIO_INPUT | GPIO_PULL_DOWN);
#if defined(CONFIG_SOC_SERIES_NRF52X)
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_miso_psel), NRF_GPIO_PIN_PULLDOWN);
        nrf_gpio_cfg_input(paw32xx_nrf52_psel_to_pin(data->spim_sclk_psel), NRF_GPIO_PIN_PULLDOWN);
#endif
        gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT | GPIO_PULL_DOWN);
        gpio_pin_configure_dt(&cfg->power_gpio, GPIO_INPUT | GPIO_PULL_DOWN);
#endif

        break;

    case PM_DEVICE_ACTION_RESUME:

#if DT_INST_NODE_HAS_PROP(0, power_gpios)
        ret = paw32xx_power_cycle(dev);
        if (ret < 0) {
            return ret;
        }

        ret = paw32xx_configure(dev);
        if (ret < 0) {
            return ret;
        }
#endif

        val = 0;
        ret = paw32xx_update_reg(dev, PAW32XX_CONFIGURATION, CONFIGURATION_PD_ENH, val);
        if (ret < 0) {
            return ret;
        }

        // Reconfigure IRQ GPIO as input
        ret = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
        if (ret < 0) {
            LOG_ERR("Failed to configure IRQ GPIO: %d", ret);
            return ret;
        }

        // Re-enable IRQ interrupt
        ret = paw32xx_interrupt_enable(dev);
        if (ret < 0) {
            LOG_ERR("Failed to enable IRQ interrupt: %d", ret);
            return ret;
        }
        data->diag_report_count = 0;
        k_work_schedule(&data->diag_work, K_MSEC(DIAG_STATUS_DELAY_MS));
        break;

    default:
        return -ENOTSUP;
    }

    return 0;
}
#endif

#define PAW32XX_SPI_MODE                                                                           \
    (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_TRANSFER_MSB)

#define PAW32XX_INIT(n)                                                                            \
    BUILD_ASSERT(IN_RANGE(DT_INST_PROP_OR(n, res_cpi, RES_MIN), RES_MIN, RES_MAX),                 \
                 "invalid res-cpi");                                                               \
                                                                                                   \
    static const struct paw32xx_config paw32xx_cfg_##n = {                                         \
        .spi = SPI_DT_SPEC_INST_GET(n, PAW32XX_SPI_MODE, 0),                                       \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                                           \
        .power_gpio = GPIO_DT_SPEC_INST_GET_OR(n, power_gpios, {0}),                               \
        .res_cpi = DT_INST_PROP_OR(n, res_cpi, -1),                                                \
        .force_awake = DT_INST_PROP(n, force_awake),                                               \
    };                                                                                             \
                                                                                                   \
    static struct paw32xx_data paw32xx_data_##n;                                                   \
                                                                                                   \
    PM_DEVICE_DT_INST_DEFINE(n, paw32xx_pm_action);                                                \
                                                                                                   \
    DEVICE_DT_INST_DEFINE(n, paw32xx_init, PM_DEVICE_DT_INST_GET(n), &paw32xx_data_##n,            \
                          &paw32xx_cfg_##n, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(PAW32XX_INIT)

#endif // DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
