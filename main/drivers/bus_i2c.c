#include "drivers/bus_i2c.h"
#include "esp_log.h"

static const char *TAG = "bus_i2c";
static const int I2C_XFER_TIMEOUT_MS = 20;

esp_err_t busI2cInit(i2c_port_num_t port, int sdaGpio, int sclGpio, i2c_master_bus_handle_t *outBus)
{
    const i2c_master_bus_config_t busCfg = {
        .i2c_port = port,
        .sda_io_num = sdaGpio,
        .scl_io_num = sclGpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = true,
            .allow_pd = false,
        },
    };

    esp_err_t err = i2c_new_master_bus(&busCfg, outBus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t busI2cAddDevice(i2c_master_bus_handle_t bus, uint16_t addr, uint32_t speedHz, busDevice_t *outDev)
{
    const i2c_device_config_t devCfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = speedHz,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false,
        },
    };

    i2c_master_dev_handle_t devHandle = NULL;
    esp_err_t err = i2c_master_bus_add_device(bus, &devCfg, &devHandle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device(0x%02X) failed: %s", addr, esp_err_to_name(err));
        return err;
    }

    outDev->busHandle = bus;
    outDev->devHandle = devHandle;
    outDev->address = addr;
    outDev->speedHz = speedHz;
    return ESP_OK;
}

bool busI2cProbe(i2c_master_bus_handle_t bus, uint16_t addr)
{
    return i2c_master_probe(bus, addr, 50) == ESP_OK;
}

bool busWriteReg(const busDevice_t *dev, uint8_t reg, uint8_t val)
{
    const uint8_t payload[2] = { reg, val };
    return i2c_master_transmit(dev->devHandle, payload, sizeof(payload), I2C_XFER_TIMEOUT_MS) == ESP_OK;
}

bool busReadReg(const busDevice_t *dev, uint8_t reg, uint8_t *outVal)
{
    return i2c_master_transmit_receive(dev->devHandle, &reg, 1, outVal, 1, I2C_XFER_TIMEOUT_MS) == ESP_OK;
}

bool busReadBuf(const busDevice_t *dev, uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(dev->devHandle, &reg, 1, buf, len, I2C_XFER_TIMEOUT_MS) == ESP_OK;
}
