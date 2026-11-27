#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "drivers/accgyro.h"
#include "drivers/bus_i2c.h"

/* LSM6DS3 / LSM6DSL / LSM6DSO register map (modeled after INAV accgyro_lsm6dxx.h) */
typedef enum {
    LSM6DS3_REG_INT1_CTRL  = 0x0D, /* INT1 pin control */
    LSM6DS3_REG_INT2_CTRL  = 0x0E, /* INT2 pin control */
    LSM6DS3_REG_WHO_AM_I   = 0x0F, /* Chip ID */
    LSM6DS3_REG_CTRL1_XL   = 0x10, /* Accelerometer ODR & scale */
    LSM6DS3_REG_CTRL2_G    = 0x11, /* Gyroscope ODR & scale */
    LSM6DS3_REG_CTRL3_C    = 0x12, /* Control 3: BDU, H_LACTIVE, PP_OD, IF_INC, SW_RESET */
    LSM6DS3_REG_CTRL4_C    = 0x13, /* Control 4 */
    LSM6DS3_REG_CTRL6_C    = 0x15, /* Control 6 */
    LSM6DS3_REG_CTRL7_G    = 0x16, /* Control 7 */
    LSM6DS3_REG_CTRL8_XL   = 0x17, /* Control 8 */
    LSM6DS3_REG_STATUS_REG = 0x1E, /* Status: TDA(2), GDA(1), XLDA(0) */
    LSM6DS3_REG_OUT_TEMP_L = 0x20, /* Temperature LSB */
    LSM6DS3_REG_OUT_TEMP_H = 0x21, /* Temperature MSB */
    LSM6DS3_REG_OUTX_L_G   = 0x22, /* Gyro X LSB (12-byte burst: GX,GY,GZ,AX,AY,AZ) */
    LSM6DS3_REG_OUTX_L_XL  = 0x28, /* Accel X LSB */
} lsm6ds3Register_e;

/* Known WHO_AM_I chip IDs */
#define LSM6DS3_CHIP_ID         0x69
#define LSM6DSL_CHIP_ID         0x6A /* LSM6DSL / LSM6DS3TR-C */
#define LSM6DSO_CHIP_ID         0x6C

/* Register bit fields */
#define LSM6DS3_INT1_DRDY_G     (1U << 1)
#define LSM6DS3_INT1_DRDY_XL    (1U << 0)

#define LSM6DS3_CTRL3_BDU       (1U << 6)
#define LSM6DS3_CTRL3_IF_INC    (1U << 2)
#define LSM6DS3_CTRL3_SW_RESET  (1U << 0)

#define LSM6DS3_STATUS_GDA      (1U << 1)
#define LSM6DS3_STATUS_XLDA     (1U << 0)

/* ODR values (bits 7:4 of CTRL1_XL and CTRL2_G) */
#define LSM6DS3_ODR_104HZ       (0x04U << 4)
#define LSM6DS3_ODR_208HZ       (0x05U << 4)
#define LSM6DS3_ODR_416HZ       (0x06U << 4)
#define LSM6DS3_ODR_833HZ       (0x07U << 4)

/* Accel full-scale values (bits 3:2 of CTRL1_XL) */
#define LSM6DS3_XL_FS_2G        (0x00U << 2)
#define LSM6DS3_XL_FS_16G       (0x01U << 2)
#define LSM6DS3_XL_FS_4G        (0x02U << 2)
#define LSM6DS3_XL_FS_8G        (0x03U << 2)

/* Gyro full-scale values (bits 3:2 of CTRL2_G) */
#define LSM6DS3_G_FS_250DPS     (0x00U << 2)
#define LSM6DS3_G_FS_500DPS     (0x01U << 2)
#define LSM6DS3_G_FS_1000DPS    (0x02U << 2)
#define LSM6DS3_G_FS_2000DPS    (0x03U << 2)

bool lsm6ds3GyroDetect(gyroDev_t *gyro, busDevice_t *busDev, sensor_align_e align);
bool lsm6ds3AccDetect(accDev_t *acc, busDevice_t *busDev, sensor_align_e align);
uint8_t lsm6ds3GetChipId(void);

/* Optional INT1 DRDY hardware interrupt binding for FreeRTOS task pacing */
esp_err_t lsm6ds3AttachInt1(int int1Gpio, TaskHandle_t notifyTask);
bool lsm6ds3WaitDataReady(uint32_t timeoutMs, bool *outUsedIrq);
