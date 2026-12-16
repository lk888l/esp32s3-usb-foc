idf_component_register(SRCS "src/module.cpp" "src/protocol.cpp" "src/reference_json.cpp" "src/cogging_json.cpp" INCLUDE_DIRS "include"
    REQUIRES app knob_core knob_hal knob_encoder knob_usb json nvs_flash esp_driver_uart esp_timer esp_app_format)
# Keep Xtensa L32R literals with the header-defined IRAM calibration routines.
if(CONFIG_IDF_TARGET_ARCH_XTENSA)
    set_source_files_properties(src/module.cpp src/protocol.cpp PROPERTIES COMPILE_OPTIONS "-mtext-section-literals")
endif()
