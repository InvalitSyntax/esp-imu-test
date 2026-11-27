#include <stdatomic.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "common/time_utils.h"
#include "drivers/accgyro_lsm6ds3.h"
#include "drivers/bus_i2c.h"
#include "flight/imu.h"
#include "io/telemetry.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

static const char *TAG = "app_main";

static i2c_master_bus_handle_t s_i2cBus = NULL;
static busDevice_t s_imuBusDev;

static atomic_bool s_reqTare = false;
static atomic_bool s_reqCalibrate = false;

static void imuTask(void *arg)
{
    (void)arg;

    /* Bind optional INT1 DRDY GPIO interrupt to wake this task at exact hardware ODR */
    esp_err_t intErr = lsm6ds3AttachInt1(CONFIG_IMU_INT1_GPIO, xTaskGetCurrentTaskHandle());
    if (intErr != ESP_OK) {
        ESP_LOGW(TAG, "Failed to attach INT1 on GPIO %d (%s); using polled mode",
                 CONFIG_IMU_INT1_GPIO, esp_err_to_name(intErr));
    }

    bool wasCalibrated = false;
    bool irqFallbackLogged = false;
    uint32_t consecutiveTimeouts = 0;

    while (true) {
        if (atomic_exchange(&s_reqCalibrate, false)) {
            wasCalibrated = false;
            gyroStartCalibration();
        }
        if (atomic_exchange(&s_reqTare, false)) {
            imuResetOrientation();
        }

        bool usedIrq = false;
        if (CONFIG_IMU_INT1_GPIO >= 0) {
            if (!lsm6ds3WaitDataReady(3, &usedIrq)) {
                consecutiveTimeouts++;
                if (consecutiveTimeouts == 20 && !irqFallbackLogged) {
                    ESP_LOGW(TAG, "No INT1 signal on GPIO %d; running in polled fallback (connect INT1 anytime for IRQ pacing)",
                             CONFIG_IMU_INT1_GPIO);
                    irqFallbackLogged = true;
                }
            } else {
                if (irqFallbackLogged) {
                    ESP_LOGI(TAG, "INT1 signal detected on GPIO %d; switched to hardware IRQ pacing",
                             CONFIG_IMU_INT1_GPIO);
                    irqFallbackLogged = false;
                }
                consecutiveTimeouts = 0;
            }
        } else {
            /* INT1 disabled via menuconfig: pace at ~416 Hz using 2 ms FreeRTOS delay */
            vTaskDelay(pdMS_TO_TICKS(2));
        }

        const timeUs_t nowUs = timeMicros();

        /* 1. Synchronous 12-byte I2C burst inside gyroUpdate() + cached accel read */
        const bool gyroOk = gyroUpdate();
        const bool accOk = accUpdate();

        /* 2. Reset orientation cleanly on the calibration-complete transition */
        const bool isCalibrated = gyroIsCalibrationComplete();
        if (!wasCalibrated && isCalibrated) {
            imuResetOrientation();
            wasCalibrated = true;
        }

        /* 3. Update INAV Mahony AHRS attitude */
        if (gyroOk && accOk && isCalibrated) {
            imuUpdateAttitude(nowUs);
        }
    }
}

static void telemetryTask(void *arg)
{
    (void)arg;

    const TickType_t pollPeriod = pdMS_TO_TICKS(10);
    timeMs_t lastTxMs = timeMillis();

    while (true) {
        const telemetryCmd_e cmd = telemetryPollCommand();
        if (cmd == TELEMETRY_CMD_TARE) {
            atomic_store(&s_reqTare, true);
        } else if (cmd == TELEMETRY_CMD_CALIBRATE) {
            atomic_store(&s_reqCalibrate, true);
        }

        const timeMs_t nowMs = timeMillis();
        if ((nowMs - lastTxMs) >= (timeMs_t)CONFIG_IMU_TELEMETRY_PERIOD_MS) {
            lastTxMs = nowMs;

            imuStateSnapshot_t snap;
            imuGetStateSnapshot(&snap);
            if (snap.calibrated) {
                telemetrySendImuSnapshot(&snap);
            }
        }

        vTaskDelay(pollPeriod);
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(telemetryInit());
    ESP_LOGI(TAG, "Starting ESP-IDF LSM6DS3 AHRS (INAV architecture)");

    /* 1. Initialize ESP-IDF v6.0 I2C master bus */
    ESP_ERROR_CHECK(busI2cInit(
        CONFIG_IMU_I2C_PORT,
        CONFIG_IMU_I2C_SDA_GPIO,
        CONFIG_IMU_I2C_SCL_GPIO,
        &s_i2cBus
    ));
    ESP_ERROR_CHECK(busI2cAddDevice(
        s_i2cBus,
        CONFIG_IMU_I2C_ADDR,
        CONFIG_IMU_I2C_FREQ_HZ,
        &s_imuBusDev
    ));

    /* 2. Initialize Gyro & Accel sensor layers (HW-661 physical alignment = CW270_DEG) */
    const gyroConfig_t gyroCfg = {
        .gyroLpfHz = CONFIG_IMU_GYRO_LPF_HZ,
        .calWindowMs = CONFIG_IMU_GYRO_CAL_TIME_MS,
        .calStdDevThresholdDps = (float)CONFIG_IMU_GYRO_CAL_THRESHOLD_MDPS * 0.001f,
#if defined(CONFIG_IMU_ENABLE_STATIC_ZUPT)
        .enableStaticZupt = true,
#else
        .enableStaticZupt = false,
#endif
        .sensorAlign = CW270_DEG,
    };

    if (!gyroInit(&s_imuBusDev, &gyroCfg, telemetrySendLine)) {
        ESP_LOGE(TAG, "Gyro init failed! Check SDA(GPIO %d), SCL(GPIO %d), addr 0x%02X",
                 CONFIG_IMU_I2C_SDA_GPIO, CONFIG_IMU_I2C_SCL_GPIO, CONFIG_IMU_I2C_ADDR);
        return;
    }

    const accConfig_t accCfg = {
        .accLpfHz = CONFIG_IMU_ACC_LPF_HZ,
        .sensorAlign = CW270_DEG,
    };

    if (!accInit(&s_imuBusDev, &accCfg, gyro.targetLooptimeUs)) {
        ESP_LOGE(TAG, "Accelerometer init failed!");
        return;
    }

    /* 3. Initialize Mahony AHRS flight IMU */
    const imuConfig_t imuCfg = {
        .dcm_kp_acc = CONFIG_IMU_DCM_KP_ACC_X10000,
        .dcm_ki_acc = CONFIG_IMU_DCM_KI_ACC_X10000,
    };
    imuInit(&imuCfg);

    /* 4. Spawn real-time IMU task (high priority) and telemetry task (lower priority) */
    xTaskCreate(imuTask, "imu_task", 4096, NULL, 10, NULL);
    xTaskCreate(telemetryTask, "telemetry_task", 4096, NULL, 4, NULL);

    ESP_LOGI(TAG, "Tasks started (I2C=%d Hz, SDA=%d, SCL=%d, INT1=%d, GyroLPF=%d Hz, AccLPF=%d Hz)",
             CONFIG_IMU_I2C_FREQ_HZ, CONFIG_IMU_I2C_SDA_GPIO, CONFIG_IMU_I2C_SCL_GPIO,
             CONFIG_IMU_INT1_GPIO, CONFIG_IMU_GYRO_LPF_HZ, CONFIG_IMU_ACC_LPF_HZ);
}
