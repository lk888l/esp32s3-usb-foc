idf_component_register(SRCS "src/board.cpp" "src/bus_voltage.cpp" INCLUDE_DIRS "include"
    REQUIRES knob_core knob_encoder esp_driver_mcpwm esp_driver_gpio esp_adc esp_timer
    PRIV_REQUIRES efuse)
# IDF 5.5's coefficient accessor is private. Consume its actual declaration and
# data rather than copying coefficients or depending on an opaque handle layout.
# board.cpp deliberately rejects other IDF series/targets pending revalidation.
idf_component_get_property(adc_component_dir esp_adc COMPONENT_DIR)
target_include_directories(${COMPONENT_LIB} SYSTEM PRIVATE "${adc_component_dir}")
