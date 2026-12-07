idf_component_register(
    SRCS
        "src/bno08x_sh2.c"
        "src/bno08x_hal.c"
        "sh2/sh2.c"
        "sh2/shtp.c"
        "sh2/sh2_SensorValue.c"
        "sh2/sh2_util.c"
        "sh2/euler.c"
    INCLUDE_DIRS "include" "sh2"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES esp_driver_spi esp_driver_gpio
    PRIV_REQUIRES esp_timer
)

# Operations that CEVA's library would otherwise wait on forever (see sh2/UPSTREAM.md).
set_source_files_properties("sh2/sh2.c" PROPERTIES COMPILE_DEFINITIONS
    "SH2_DEFAULT_OP_TIMEOUT_US=(${CONFIG_BNO08X_SH2_OP_TIMEOUT_MS}*1000UL)")
