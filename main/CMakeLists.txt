idf_component_register(
    SRCS
        "app_main.c"
        "common/maths.c"
        "common/filter.c"
        "common/calibration.c"
        "drivers/bus_i2c.c"
        "drivers/accgyro_lsm6ds3.c"
        "sensors/boardalignment.c"
        "sensors/gyro.c"
        "sensors/acceleration.c"
        "flight/imu.c"
        "io/telemetry.c"
    INCLUDE_DIRS
        "."
    REQUIRES
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_usb_serial_jtag
        esp_timer
        vfs
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wno-unused-parameter)
