idf_component_register(
    SRCS
        "grok_engine.cpp"
        "grok_sense.cpp"
        "stackchan_hw.cpp"
        "grok_ble.cpp"
        "grok_app.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        eh_agent
        bt
        driver
        nvs_flash
        esp_lcd
        esp_timer
        esp_driver_i2c
        esp_driver_uart
        esp_driver_gpio
        esp_driver_spi
        espressif__esp_lcd_ili9341
        espressif__bmi270
        json
)

set_source_files_properties(grok_engine.cpp PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")
