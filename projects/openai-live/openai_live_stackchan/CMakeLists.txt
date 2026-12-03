# Build openai/openai-live-esp32 examples/stackchan from immutable upstream source.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    set(ex "${OPENAI_LIVE_SRC_DIR}/examples/stackchan/main")
    set(m5 "${OPENAI_LIVE_SRC_DIR}/examples/m5stack/main")
    set(common "${OPENAI_LIVE_SRC_DIR}/examples/common")
    set(srcs
        "${ex}/main.cpp"
        "${ex}/AppSupport.cpp"
        "${ex}/Lights.cpp"
        "${ex}/Motion.cpp"
        "${m5}/Audio.cpp"
        "${m5}/Camera.cpp"
        "${m5}/View.cpp"
        "${common}/StandaloneWifi.cpp"
        "${common}/fonts/live_font_16.c"
        "${common}/fonts/live_font_18.c"
        "${common}/fonts/live_font_22.c"
    )
    set_source_files_properties("${ex}/main.cpp" PROPERTIES COMPILE_DEFINITIONS "app_main=openai_live_main")
endif()

idf_component_register(
    SRCS ${srcs}
    PRIV_INCLUDE_DIRS "${ex}" "${m5}" "${common}" "${common}/fonts"
    PRIV_REQUIRES
        live_esp32
        espressif__m5stack_core_s3
        espressif__esp_new_jpeg
        esp_wifi
        esp_event
        esp_netif
        esp_http_server
        nvs_flash
        esp_driver_uart
        esp_driver_usb_serial_jtag
        esp_app_format
    WHOLE_ARCHIVE
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-missing-field-initializers -Wno-deprecated-declarations)
endif()
