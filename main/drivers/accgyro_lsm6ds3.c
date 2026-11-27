#include <string.h>
#include "drivers/accgyro_lsm6ds3.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "lsm6ds3";

/* Shared context for synchronous 12-byte gyro+accel burst reads */
typedef struct {
    busDevice_t *busDev;
    uint8_t      chipId;
    bool         detected;
    bool         accCacheValid;
    int16_t      cachedAcc[XYZ_AXIS_COUNT];
    int          int1Gpio;
    TaskHandle_t drdyTask;
} lsm6ds3Context_t;

static lsm6ds3Context_t s_ctx = {
    .int1Gpio = -1,
};

static inline int16_t le16_to_i16(const uint8_t *buf, size_t idx)
{
    return (int16_t)((uint16_t)buf[idx * 2U] | ((uint16_t)buf[idx * 2U + 1U] << 8));
}

static void IRAM_ATTR lsm6ds3Int1IsrHandler(void *arg)
{
    TaskHandle_t task = (TaskHandle_t)arg;
    if (task != NULL) {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(task, &higherPriorityTaskWoken);
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
}

static bool lsm6ds3ProbeChip(busDevice_t *busDev)
{
    uint8_t whoAmI = 0;
    for (int attempt = 0; attempt < 5; attempt++) {
        if (busReadReg(busDev, LSM6DS3_REG_WHO_AM_I, &whoAmI)) {
            switch (whoAmI) {
                case LSM6DS3_CHIP_ID:
                case LSM6DSL_CHIP_ID:
                case LSM6DSO_CHIP_ID:
                    s_ctx.chipId = whoAmI;
                    s_ctx.busDev = busDev;
                    s_ctx.detected = true;
                    ESP_LOGI(TAG, "Detected LSM6Dxx chip: WHO_AM_I = 0x%02X at I2C 0x%02X",
                             whoAmI, busDev->address);
                    return true;
                default:
                    ESP_LOGW(TAG, "Unexpected WHO_AM_I = 0x%02X (attempt %d)", whoAmI, attempt + 1);
                    break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGE(TAG, "LSM6DS3 detection failed at I2C 0x%02X", busDev->address);
    return false;
}

static void lsm6ds3ConfigureHardware(gyroDev_t *gyro)
{
    busDevice_t *dev = gyro->busDev;

    /* 1. Software reset for deterministic state (matches INAV accgyro_lsm6dxx) */
    busWriteReg(dev, LSM6DS3_REG_CTRL3_C, LSM6DS3_CTRL3_SW_RESET);
    vTaskDelay(pdMS_TO_TICKS(20));

    /* 2. CTRL3_C: BDU=1 (latch MSB/LSB), IF_INC=1 (auto-increment), INT active-high push-pull */
    busWriteReg(dev, LSM6DS3_REG_CTRL3_C, LSM6DS3_CTRL3_BDU | LSM6DS3_CTRL3_IF_INC);

    /* 3. CTRL1_XL: 416 Hz ODR, +/-4g range (0.122 mg/LSB -> 8196.72 LSB/g) */
    busWriteReg(dev, LSM6DS3_REG_CTRL1_XL, LSM6DS3_ODR_416HZ | LSM6DS3_XL_FS_4G);

    /* 4. CTRL2_G: 416 Hz ODR + selected full-scale range */
#if defined(CONFIG_IMU_GYRO_RANGE_2000DPS)
    const uint8_t gyroFsBits = LSM6DS3_G_FS_2000DPS;
    gyro->scale = 0.070f;
#elif defined(CONFIG_IMU_GYRO_RANGE_1000DPS)
    const uint8_t gyroFsBits = LSM6DS3_G_FS_1000DPS;
    gyro->scale = 0.035f;
#else
    /* Default +/-500 dps: 17.50 mdps/LSB for highest robot precision */
    const uint8_t gyroFsBits = LSM6DS3_G_FS_500DPS;
    gyro->scale = 0.01750f;
#endif
    busWriteReg(dev, LSM6DS3_REG_CTRL2_G, LSM6DS3_ODR_416HZ | gyroFsBits);

    /* 5. INT1_CTRL: route Gyro Data-Ready (GDA) pulse/level to INT1; disable INT2 */
    busWriteReg(dev, LSM6DS3_REG_INT1_CTRL, LSM6DS3_INT1_DRDY_G);
    busWriteReg(dev, LSM6DS3_REG_INT2_CTRL, 0x00);

    /* Actual hardware ODR = 416 Hz -> 2404 us */
    gyro->sampleRateIntervalUs = 2404;

    vTaskDelay(pdMS_TO_TICKS(50));

    /* Dummy read clears any pending DRDY latch so INT1 can assert a clean rising edge */
    uint8_t dummy[12];
    (void)busReadBuf(dev, LSM6DS3_REG_OUTX_L_G, dummy, sizeof(dummy));
}

static bool lsm6ds3GyroDataReady(gyroDev_t *gyro)
{
    uint8_t status = 0;
    if (!busReadReg(gyro->busDev, LSM6DS3_REG_STATUS_REG, &status)) {
        return false;
    }
    return (status & LSM6DS3_STATUS_GDA) != 0;
}

static bool lsm6ds3GyroRead(gyroDev_t *gyro)
{
    /* Single atomic 12-byte I2C burst reads both Gyro (0x22..0x27) and Accel (0x28..0x2D) */
    uint8_t data[12];
    if (!busReadBuf(gyro->busDev, LSM6DS3_REG_OUTX_L_G, data, sizeof(data))) {
        return false;
    }

    gyro->gyroADCRaw[X] = (float)le16_to_i16(data, 0);
    gyro->gyroADCRaw[Y] = (float)le16_to_i16(data, 1);
    gyro->gyroADCRaw[Z] = (float)le16_to_i16(data, 2);

    s_ctx.cachedAcc[X] = le16_to_i16(data, 3);
    s_ctx.cachedAcc[Y] = le16_to_i16(data, 4);
    s_ctx.cachedAcc[Z] = le16_to_i16(data, 5);
    s_ctx.accCacheValid = true;
    return true;
}

static bool lsm6ds3AccRead(accDev_t *acc)
{
    if (s_ctx.accCacheValid) {
        acc->ADCRaw[X] = (float)s_ctx.cachedAcc[X];
        acc->ADCRaw[Y] = (float)s_ctx.cachedAcc[Y];
        acc->ADCRaw[Z] = (float)s_ctx.cachedAcc[Z];
        s_ctx.accCacheValid = false;
        return true;
    }

    uint8_t data[6];
    if (!busReadBuf(acc->busDev, LSM6DS3_REG_OUTX_L_XL, data, sizeof(data))) {
        return false;
    }
    acc->ADCRaw[X] = (float)le16_to_i16(data, 0);
    acc->ADCRaw[Y] = (float)le16_to_i16(data, 1);
    acc->ADCRaw[Z] = (float)le16_to_i16(data, 2);
    return true;
}

static bool lsm6ds3ReadTemperature(gyroDev_t *gyro, int16_t *tempDeciC)
{
    uint8_t data[2];
    if (!busReadBuf(gyro->busDev, LSM6DS3_REG_OUT_TEMP_L, data, sizeof(data))) {
        return false;
    }
    const int16_t raw = le16_to_i16(data, 0);
    /* LSM6DS3: 16 LSB/degC, LSM6DSL/LSM6DSO: 256 LSB/degC, both offset +25 degC */
    const float divisor = (s_ctx.chipId == LSM6DS3_CHIP_ID) ? 16.0f : 256.0f;
    const float tempC = 25.0f + ((float)raw / divisor);
    *tempDeciC = (int16_t)(tempC * 10.0f);
    return true;
}

static void lsm6ds3AccInit(accDev_t *acc)
{
    /* Sensor registers are configured in gyroInit; +/-4g -> 0.122 mg/LSB */
    acc->acc_1G = 1.0f / 0.000122f; /* 8196.72 LSB per 1g */
}

bool lsm6ds3GyroDetect(gyroDev_t *gyro, busDevice_t *busDev, sensor_align_e align)
{
    if (!lsm6ds3ProbeChip(busDev)) {
        return false;
    }

    gyro->busDev = busDev;
    gyro->initFn = lsm6ds3ConfigureHardware;
    gyro->readFn = lsm6ds3GyroRead;
    gyro->temperatureFn = lsm6ds3ReadTemperature;
    gyro->intStatusFn = lsm6ds3GyroDataReady;
    gyro->gyroAlign = align;
    return true;
}

bool lsm6ds3AccDetect(accDev_t *acc, busDevice_t *busDev, sensor_align_e align)
{
    if (!s_ctx.detected) {
        return false;
    }

    acc->busDev = busDev;
    acc->initFn = lsm6ds3AccInit;
    acc->readFn = lsm6ds3AccRead;
    acc->accAlign = align;
    return true;
}

uint8_t lsm6ds3GetChipId(void)
{
    return s_ctx.chipId;
}

esp_err_t lsm6ds3AttachInt1(int int1Gpio, TaskHandle_t notifyTask)
{
    s_ctx.int1Gpio = int1Gpio;
    s_ctx.drdyTask = notifyTask;

    if (int1Gpio < 0 || notifyTask == NULL) {
        ESP_LOGI(TAG, "INT1 disabled (using polled/STATUS_REG pacing)");
        return ESP_OK;
    }

    const gpio_config_t ioCfg = {
        .pin_bit_mask = (1ULL << int1Gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE, /* keeps unconnected pin LOW */
        .intr_type = GPIO_INTR_POSEDGE,
    };
    esp_err_t err = gpio_config(&ioCfg);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    err = gpio_isr_handler_add((gpio_num_t)int1Gpio, lsm6ds3Int1IsrHandler, (void *)notifyTask);
    if (err != ESP_OK) {
        return err;
    }

    /* Clear latched DRDY once after ISR is armed so the next sample fires a rising edge */
    if (s_ctx.busDev != NULL) {
        uint8_t dummy[12];
        (void)busReadBuf(s_ctx.busDev, LSM6DS3_REG_OUTX_L_G, dummy, sizeof(dummy));
    }

    ESP_LOGI(TAG, "INT1 DRDY interrupt attached on GPIO %d", int1Gpio);
    return ESP_OK;
}

bool lsm6ds3WaitDataReady(uint32_t timeoutMs, bool *outUsedIrq)
{
    if (s_ctx.int1Gpio >= 0 && s_ctx.drdyTask != NULL) {
        /* If INT1 is already latched high (missed edge), read immediately */
        if (gpio_get_level((gpio_num_t)s_ctx.int1Gpio) == 1) {
            if (outUsedIrq) {
                *outUsedIrq = true;
            }
            return true;
        }

        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeoutMs)) > 0) {
            if (outUsedIrq) {
                *outUsedIrq = true;
            }
            return true;
        }
    }

    if (outUsedIrq) {
        *outUsedIrq = false;
    }
    return false;
}
