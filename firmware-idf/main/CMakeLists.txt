idf_component_register(
    SRCS
        "main.cpp"
        "sensors.cpp"
        "wifi_fast.cpp"
        "mqtt_mini.cpp"
        "ha_discovery.cpp"
    INCLUDE_DIRS
        "."
    PRIV_REQUIRES
        driver
        esp_adc
        esp_wifi
        esp_netif
        esp_event
        nvs_flash
        lwip
        esp_timer
        mbedtls
)

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-exceptions -fno-rtti)
