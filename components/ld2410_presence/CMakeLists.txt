idf_component_register(SRCS "ld2410_sensor.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES freertos esp_driver_uart esp_timer jef-sure__ld2410c)
