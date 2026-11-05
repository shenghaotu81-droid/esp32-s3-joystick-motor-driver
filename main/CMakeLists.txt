idf_component_register(SRCS "station_example_main.c" "servo_pwm.c" "udp_ctrl.c"
                            "usb_hid_host.c" "usb_xinput_host.c"
                    PRIV_REQUIRES esp_wifi nvs_flash esp_driver_mcpwm esp_timer lwip usb
                    INCLUDE_DIRS ".")
