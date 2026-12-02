# Build upstream m5stack/StackChan factory firmware (v1.6.2) from immutable pinned sources.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(FetchContent)

    FetchContent_Declare(stackchan_src
        URL https://codeload.github.com/m5stack/StackChan/tar.gz/28b9f0c8bd6acd81cb3c70f1a93c3e373b39d400
        URL_HASH SHA256=6f9888f33cee24e78e1fd6b0bed5be78b57527f65cfad07e5042f768fd847849
        PATCH_COMMAND git apply --no-index --whitespace=nowarn "${CMAKE_CURRENT_LIST_DIR}/esphub.patch")
    FetchContent_GetProperties(stackchan_src)
    if(NOT stackchan_src_POPULATED)
        FetchContent_Populate(stackchan_src)
    endif()

    set(SC_FW "${stackchan_src_SOURCE_DIR}/firmware")
    set(SC_MAIN "${SC_FW}/main")

    FetchContent_Declare(xiaozhi_src
        URL https://codeload.github.com/78/xiaozhi-esp32/tar.gz/49b4380b3faa0ceadd28a3e78aaf0f311c46c57e
        URL_HASH SHA256=b3460397122eff7edeb8c07bd9c26e2c216b24cc2e5c2d836ec2209ba5be0c63
        PATCH_COMMAND git apply --no-index --whitespace=nowarn "${SC_FW}/patches/xiaozhi-esp32.patch"
              COMMAND git apply --no-index --whitespace=nowarn "${CMAKE_CURRENT_LIST_DIR}/xiaozhi_esphub.patch")
    FetchContent_GetProperties(xiaozhi_src)
    if(NOT xiaozhi_src_POPULATED)
        FetchContent_Populate(xiaozhi_src)
    endif()

    FetchContent_Declare(mooncake_src
        URL https://codeload.github.com/Forairaaaaa/mooncake/tar.gz/572a7e488641f1c3f22e85d65c27f095ecf27d12
        URL_HASH SHA256=73ab8eaf57f8f72a8f80f61393c9c5d9be39a0ab45f588861e2c55d0891bb8b7)
    FetchContent_GetProperties(mooncake_src)
    if(NOT mooncake_src_POPULATED)
        FetchContent_Populate(mooncake_src)
    endif()

    FetchContent_Declare(mooncake_log_src
        URL https://codeload.github.com/Forairaaaaa/mooncake_log/tar.gz/554d55cd8c6e551b911b99cad274a46929f05bae
        URL_HASH SHA256=11cca774d6a7e5e6cac81cda288163263239513fb188b090b8c4be150a34f8d7)
    FetchContent_GetProperties(mooncake_log_src)
    if(NOT mooncake_log_src_POPULATED)
        FetchContent_Populate(mooncake_log_src)
    endif()

    FetchContent_Declare(smooth_ui_src
        URL https://codeload.github.com/Forairaaaaa/smooth_ui_toolkit/tar.gz/2a18ff5d3fd6b402339d0f4f3c2834f574e3cb05
        URL_HASH SHA256=83e19eb00f18c4116f4f7228f884343501effbb000e905e59aac0555e7cd7728)
    FetchContent_GetProperties(smooth_ui_src)
    if(NOT smooth_ui_src_POPULATED)
        FetchContent_Populate(smooth_ui_src)
    endif()

    FetchContent_Declare(arduinojson_src
        URL https://codeload.github.com/bblanchon/ArduinoJson/tar.gz/733bc4ee82630c88c0a619a883cd3a206efae977
        URL_HASH SHA256=dbe5dde2fe21d2bb52c808099d49062b9e7db4262b3fcdf1e448df7c493f1f54)
    FetchContent_GetProperties(arduinojson_src)
    if(NOT arduinojson_src_POPULATED)
        FetchContent_Populate(arduinojson_src)
    endif()

    set(XIAOZHI_MAIN "${xiaozhi_src_SOURCE_DIR}/main")
    set(BOARD_TYPE "m5stack-stack-chan")
    set(BOARD_NAME "m5stack-stack-chan")
    set(BOARD_MANUFACTURER "m5stack")
    set(BUILTIN_TEXT_FONT font_noto_sans_basic_20_4)
    set(BUILTIN_ICON_FONT font_material_symbols_20_4)
    set(DEFAULT_EMOJI_COLLECTION noto-color-emoji_64)

    if(CONFIG_LANGUAGE_ZH_CN)
        set(LANG_DIR "zh-CN")
    elseif(CONFIG_LANGUAGE_ZH_TW)
        set(LANG_DIR "zh-TW")
    elseif(CONFIG_LANGUAGE_JA_JP)
        set(LANG_DIR "ja-JP")
    else()
        set(LANG_DIR "en-US")
    endif()

    set(LANG_HEADER "${XIAOZHI_MAIN}/assets/lang_config.h")
    execute_process(
        COMMAND python3 "${xiaozhi_src_SOURCE_DIR}/scripts/gen_lang.py"
                --language "${LANG_DIR}"
                --output "${LANG_HEADER}"
        RESULT_VARIABLE gen_lang_result
    )
    if(NOT gen_lang_result EQUAL 0)
        message(FATAL_ERROR "Failed to generate ${LANG_HEADER} for ${LANG_DIR}")
    endif()

    file(GLOB lang_sounds "${XIAOZHI_MAIN}/assets/locales/${LANG_DIR}/*.ogg")
    if(NOT LANG_DIR STREQUAL "en-US")
        file(GLOB en_us_sounds "${XIAOZHI_MAIN}/assets/locales/en-US/*.ogg")
        set(existing_names "")
        foreach(sound_file ${lang_sounds})
            get_filename_component(fname ${sound_file} NAME)
            list(APPEND existing_names ${fname})
        endforeach()
        foreach(en_sound ${en_us_sounds})
            get_filename_component(fname ${en_sound} NAME)
            if(NOT ${fname} IN_LIST existing_names)
                list(APPEND lang_sounds ${en_sound})
            endif()
        endforeach()
    endif()
    file(GLOB common_sounds
        "${XIAOZHI_MAIN}/assets/common/*.ogg"
        "${SC_MAIN}/assets/sfx/*.ogg"
    )

    file(GLOB_RECURSE stackchan_sources
        "${SC_MAIN}/apps/*.c"
        "${SC_MAIN}/apps/*.cc"
        "${SC_MAIN}/apps/*.cpp"
        "${SC_MAIN}/assets/*.c"
        "${SC_MAIN}/assets/*.cc"
        "${SC_MAIN}/assets/*.cpp"
        "${SC_MAIN}/hal/*.c"
        "${SC_MAIN}/hal/*.cc"
        "${SC_MAIN}/hal/*.cpp"
        "${SC_MAIN}/stackchan/*.c"
        "${SC_MAIN}/stackchan/*.cc"
        "${SC_MAIN}/stackchan/*.cpp"
    )
    list(APPEND stackchan_sources "${SC_MAIN}/main.cpp")

    file(GLOB_RECURSE mooncake_sources
        "${mooncake_src_SOURCE_DIR}/src/*.c"
        "${mooncake_src_SOURCE_DIR}/src/*.cc"
        "${mooncake_src_SOURCE_DIR}/src/*.cpp"
    )
    file(GLOB_RECURSE mooncake_log_sources
        "${mooncake_log_src_SOURCE_DIR}/src/*.c"
        "${mooncake_log_src_SOURCE_DIR}/src/*.cc"
        "${mooncake_log_src_SOURCE_DIR}/src/*.cpp"
    )
    file(GLOB_RECURSE smooth_ui_sources
        "${smooth_ui_src_SOURCE_DIR}/src/*.c"
        "${smooth_ui_src_SOURCE_DIR}/src/*.cc"
        "${smooth_ui_src_SOURCE_DIR}/src/*.cpp"
    )

    set(sources
        "${XIAOZHI_MAIN}/audio/audio_codec.cc"
        "${XIAOZHI_MAIN}/audio/audio_service.cc"
        "${XIAOZHI_MAIN}/audio/demuxer/ogg_demuxer.cc"
        "${XIAOZHI_MAIN}/audio/codecs/no_audio_codec.cc"
        "${XIAOZHI_MAIN}/audio/codecs/dummy_audio_codec.cc"
        "${XIAOZHI_MAIN}/audio/audio_debugger.cc"
        "${XIAOZHI_MAIN}/audio/engines/afe_audio_engine.cc"
        "${XIAOZHI_MAIN}/audio/wake_words/custom_wake_word.cc"
        "${XIAOZHI_MAIN}/audio/wake_words/wake_word_audio_cache.cc"
        "${XIAOZHI_MAIN}/led/single_led.cc"
        "${XIAOZHI_MAIN}/notify/notify_player.cc"
        "${XIAOZHI_MAIN}/display/display.cc"
        "${XIAOZHI_MAIN}/display/text_glyph.cc"
        "${XIAOZHI_MAIN}/display/lcd_display.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/lvgl_display.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/emoji_collection.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/lvgl_theme.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/lvgl_font.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/dynamic_glyph_cache.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/lvgl_image.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/gif/lvgl_gif.cc"
        "${XIAOZHI_MAIN}/display/lvgl_display/gif/gifdec.c"
        "${XIAOZHI_MAIN}/display/lvgl_display/jpg/image_to_jpeg.cpp"
        "${XIAOZHI_MAIN}/display/lvgl_display/jpg/jpeg_to_image.c"
        "${XIAOZHI_MAIN}/protocols/protocol.cc"
        "${XIAOZHI_MAIN}/protocols/text_glyph_payload.cc"
        "${XIAOZHI_MAIN}/protocols/mqtt_protocol.cc"
        "${XIAOZHI_MAIN}/protocols/websocket_protocol.cc"
        "${XIAOZHI_MAIN}/mcp_server.cc"
        "${XIAOZHI_MAIN}/system_info.cc"
        "${XIAOZHI_MAIN}/application.cc"
        "${XIAOZHI_MAIN}/ota.cc"
        "${XIAOZHI_MAIN}/settings.cc"
        "${XIAOZHI_MAIN}/device_state_machine.cc"
        "${XIAOZHI_MAIN}/assets.cc"
        "${XIAOZHI_MAIN}/boards/common/board.cc"
        "${XIAOZHI_MAIN}/boards/common/wifi_board.cc"
        "${XIAOZHI_MAIN}/boards/common/axp2101.cc"
        "${XIAOZHI_MAIN}/boards/common/backlight.cc"
        "${XIAOZHI_MAIN}/boards/common/button.cc"
        "${XIAOZHI_MAIN}/boards/common/i2c_device.cc"
        "${XIAOZHI_MAIN}/boards/common/power_save_timer.cc"
        "${XIAOZHI_MAIN}/boards/common/press_to_talk_mcp_tool.cc"
        "${XIAOZHI_MAIN}/boards/common/sleep_timer.cc"
        "${XIAOZHI_MAIN}/boards/common/system_reset.cc"
        "${XIAOZHI_MAIN}/boards/common/esp_video.cc"
        "${XIAOZHI_MAIN}/boards/m5stack/core-s3/cores3_audio_codec.cc"
        ${stackchan_sources}
        ${mooncake_sources}
        ${mooncake_log_sources}
        ${smooth_ui_sources}
    )

    set_source_files_properties("${SC_MAIN}/main.cpp" PROPERTIES COMPILE_DEFINITIONS "app_main=stackchan_main")

    set(includes
        "${SC_MAIN}"
        "${XIAOZHI_MAIN}"
        "${XIAOZHI_MAIN}/display"
        "${XIAOZHI_MAIN}/display/lvgl_display"
        "${XIAOZHI_MAIN}/display/lvgl_display/jpg"
        "${XIAOZHI_MAIN}/audio"
        "${XIAOZHI_MAIN}/audio/demuxer"
        "${XIAOZHI_MAIN}/protocols"
        "${XIAOZHI_MAIN}/boards/common"
        "${XIAOZHI_MAIN}/boards/m5stack/core-s3"
        "${mooncake_src_SOURCE_DIR}/src"
        "${mooncake_log_src_SOURCE_DIR}/src"
        "${smooth_ui_src_SOURCE_DIR}/src"
        "${smooth_ui_src_SOURCE_DIR}/src/lvgl"
        "${arduinojson_src_SOURCE_DIR}/src"
    )
endif()

idf_component_register(
    SRCS ${sources}
    EMBED_FILES ${lang_sounds} ${common_sounds}
    PRIV_INCLUDE_DIRS ${includes}
    PRIV_REQUIRES
        eh_agent
        esp_pm
        esp_psram
        esp_netif
        esp_wifi
        esp_event
        esp_http_client
        esp_http_server
        esp_https_ota
        esp-tls
        mbedtls
        espressif__cjson
        esp_eth
        esp_lcd
        esp_timer
        esp_partition
        esp_driver_ledc
        esp_driver_tsens
        esp_driver_gpio
        esp_driver_uart
        esp_driver_spi
        esp_driver_i2c
        esp_driver_i2s
        esp_driver_jpeg
        esp_driver_ppa
        esp_app_format
        app_update
        spi_flash
        nvs_flash
        console
        efuse
        bt
        fatfs
        pthread
        http_parser
        espressif__esp-now
    WHOLE_ARCHIVE
)

if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_23)
    target_compile_options(${COMPONENT_LIB} PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++23>
        -Wno-missing-field-initializers)
    target_compile_definitions(${COMPONENT_LIB}
        PRIVATE FIRMWARE_VERSION=\"1.6.2\"
        PRIVATE BOARD_TYPE=\"${BOARD_TYPE}\" BOARD_NAME=\"${BOARD_NAME}\"
        PRIVATE BOARD_MANUFACTURER=\"${BOARD_MANUFACTURER}\"
        PRIVATE BUILTIN_TEXT_FONT=${BUILTIN_TEXT_FONT} BUILTIN_ICON_FONT=${BUILTIN_ICON_FONT}
        PRIVATE TEXT_FONT_SIZE=20 TEXT_FONT_BPP=4)

    idf_build_get_property(build_components BUILD_COMPONENTS)
    function(find_component_by_pattern PATTERN COMPONENT_VAR PATH_VAR)
        foreach(COMPONENT ${build_components})
            if(COMPONENT MATCHES "${PATTERN}")
                set(${COMPONENT_VAR} ${COMPONENT} PARENT_SCOPE)
                idf_component_get_property(COMPONENT_PATH ${COMPONENT} COMPONENT_DIR)
                set(${PATH_VAR} "${COMPONENT_PATH}" PARENT_SCOPE)
                break()
            endif()
        endforeach()
    endfunction()

    find_component_by_pattern("espressif__esp-sr" ESP_SR_COMPONENT ESP_SR_COMPONENT_PATH)
    find_component_by_pattern("xiaozhi-fonts" XIAOZHI_FONTS_COMPONENT XIAOZHI_FONTS_COMPONENT_PATH)

    partition_table_get_partition_info(assets_size "--partition-name assets" "size")
    partition_table_get_partition_info(assets_offset "--partition-name assets" "offset")
    if("${assets_size}" AND "${assets_offset}" AND CONFIG_FLASH_DEFAULT_ASSETS)
        set(GENERATED_ASSETS_BIN "${CMAKE_BINARY_DIR}/generated_assets.bin")
        add_custom_command(
            OUTPUT ${GENERATED_ASSETS_BIN}
            COMMAND python3 "${xiaozhi_src_SOURCE_DIR}/scripts/build_default_assets.py"
                    --sdkconfig "${SDKCONFIG}"
                    --output "${GENERATED_ASSETS_BIN}"
                    --builtin_text_font "${BUILTIN_TEXT_FONT}"
                    --emoji_collection "${DEFAULT_EMOJI_COLLECTION}"
                    --extra_files "${SC_MAIN}/assets/assets_bin"
                    --esp_sr_model_path "${ESP_SR_COMPONENT_PATH}/model"
                    --noto_fonts_path "${XIAOZHI_FONTS_COMPONENT_PATH}"
                    --max_size "${assets_size}"
            DEPENDS
                "${SDKCONFIG}"
                "${xiaozhi_src_SOURCE_DIR}/scripts/build_default_assets.py"
            COMMENT "Building StackChan default assets.bin"
            VERBATIM
        )
        add_custom_target(generated_default_assets ALL
            DEPENDS ${GENERATED_ASSETS_BIN}
        )
        esptool_py_flash_to_partition(flash "assets" "${GENERATED_ASSETS_BIN}")
    endif()
endif()
