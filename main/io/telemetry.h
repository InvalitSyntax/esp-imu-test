#pragma once

#include "esp_err.h"
#include "flight/imu.h"

typedef enum {
    TELEMETRY_CMD_NONE = 0,
    TELEMETRY_CMD_TARE,
    TELEMETRY_CMD_CALIBRATE,
} telemetryCmd_e;

esp_err_t telemetryInit(void);
void telemetrySendLine(const char *line);
void telemetrySendImuSnapshot(const imuStateSnapshot_t *snap);
telemetryCmd_e telemetryPollCommand(void);
