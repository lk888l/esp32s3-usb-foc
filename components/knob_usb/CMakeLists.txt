idf_component_register(SRCS "src/usb_device.cpp" INCLUDE_DIRS "include"
    REQUIRES esp_tinyusb esp_timer esp_hw_support app)

# TinyUSB shares this buffer size between HID control and interrupt transfers.
# The PTP default certification Feature needs 1 report ID + 256 data bytes on EP0.
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_compile_definitions(${tusb_lib} PUBLIC CFG_TUD_HID_EP_BUFSIZE=257)
