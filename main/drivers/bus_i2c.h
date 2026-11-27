#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct busDevice_s {
    i2c_master_bus_handle_t busHandle;
    i2c_master_dev_handle_t devHandle;
    uint16_t                address;
    uint32_t                speedHz;
} busDevice_t;

esp_err_t busI2cInit(i2c_port_num_t port, int sdaGpio, int sclGpio, i2c_master_bus_handle_t *outBus);
esp_err_t busI2cAddDevice(i2c_master_bus_handle_t bus, uint16_t addr, uint32_t speedHz, busDevice_t *outDev);
bool busI2cProbe(i2c_master_bus_handle_t bus, uint16_t addr);

bool busWriteReg(const busDevice_t *dev, uint8_t reg, uint8_t val);
bool busReadReg(const busDevice_t *dev, uint8_t reg, uint8_t *outVal);
bool busReadBuf(const busDevice_t *dev, uint8_t reg, uint8_t *buf, size_t len);
