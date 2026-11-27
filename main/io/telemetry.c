#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_log.h"
#include "io/telemetry.h"

static const char *TAG = "telemetry";

esp_err_t telemetryInit(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = 1024,
        .rx_buffer_size = 256,
    };

    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "usb_serial_jtag_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Route stdio / ESP_LOG through the interrupt-driven USB-Serial-JTAG driver */
    usb_serial_jtag_vfs_use_driver();
    return ESP_OK;
}

void telemetrySendLine(const char *line)
{
    if (line == NULL || !usb_serial_jtag_is_connected()) {
        return;
    }

    char buf[192];
    const int n = snprintf(buf, sizeof(buf), "%s\n", line);
    if (n > 0) {
        const size_t len = ((size_t)n < sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1U);
        usb_serial_jtag_write_bytes(buf, len, pdMS_TO_TICKS(5));
    }
}

void telemetrySendImuSnapshot(const imuStateSnapshot_t *snap)
{
    if (snap == NULL || !usb_serial_jtag_is_connected()) {
        return;
    }

    char buf[192];
    const int n = snprintf(
        buf, sizeof(buf),
        "Roll:%.2f,Pitch:%.2f,Yaw:%.2f,AX:%.2f,AY:%.2f,AZ:%.2f,GX:%.1f,GY:%.1f,GZ:%.1f,Q:%.4f,%.4f,%.4f,%.4f\n",
        snap->attitude.roll,
        snap->attitude.pitch,
        snap->attitude.yaw,
        snap->accSensorG.x,
        snap->accSensorG.y,
        snap->accSensorG.z,
        snap->gyroSensorDps.x,
        snap->gyroSensorDps.y,
        snap->gyroSensorDps.z,
        snap->orientation.q0,
        snap->orientation.q1,
        snap->orientation.q2,
        snap->orientation.q3
    );

    if (n > 0) {
        const size_t len = ((size_t)n < sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1U);
        usb_serial_jtag_write_bytes(buf, len, pdMS_TO_TICKS(5));
    }
}

telemetryCmd_e telemetryPollCommand(void)
{
    uint8_t ch = 0;
    while (usb_serial_jtag_read_bytes(&ch, 1, 0) > 0) {
        if (ch == 't' || ch == 'T' || ch == '0') {
            return TELEMETRY_CMD_TARE;
        }
        if (ch == 'c' || ch == 'C') {
            return TELEMETRY_CMD_CALIBRATE;
        }
    }
    return TELEMETRY_CMD_NONE;
}
