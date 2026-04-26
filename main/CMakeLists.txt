idf_component_register(
    SRCS 
        "bmp280 example.c"
                       
    INCLUDE_DIRS
        "."
    REQUIRES
        esp_driver_i2c
        )
