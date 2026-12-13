idf_component_register(
    SRCS
        "main.cpp"
        "adaptive_sampler.cpp"
        "sensors.cpp"
        "wifi_fast.cpp"
        "mqtt_mini.cpp"
        "ha_discovery.cpp"
        "node_config.cpp"
        "captive_portal.cpp"
        "ota_pull.cpp"
    INCLUDE_DIRS
        "."
    PRIV_REQUIRES
        app_update
        driver
        esp_adc
        esp_event
        esp_http_client
        esp_http_server
        esp_https_ota
        esp_netif
        esp_timer
        esp_wifi
        lwip
        mbedtls
        nvs_flash
)

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-exceptions -fno-rtti)
