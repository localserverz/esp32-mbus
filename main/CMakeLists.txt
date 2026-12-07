idf_component_register(SRCS "main.c" "radio.c"
                       INCLUDE_DIRS "."
                       REQUIRES cc1101 wmbus esp_driver_gpio esp_driver_usb_serial_jtag esp_timer)
