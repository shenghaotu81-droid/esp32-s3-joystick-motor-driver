idf_component_register(SRCS "station_example_main.c" "foc_uart.c"
                            "usb_hid_host.c" "usb_xinput_host.c"
                    PRIV_REQUIRES esp_driver_uart esp_timer usb
                    INCLUDE_DIRS ".")
