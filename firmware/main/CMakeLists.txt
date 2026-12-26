idf_component_register(SRCS "main.c" "audio.c" "clips.c" "imu.c" "motor.c" "secondary_outputs.c" "pow_sense.c" "pow_detect.c" "throw_detect.c"
                       PRIV_REQUIRES esp_driver_i2s esp_driver_gpio esp_driver_sdmmc esp_driver_i2c esp_driver_dac esp_driver_ledc fatfs sdmmc esp_audio_codec esp_adc esp_hw_support esp_rom esp_timer
                       INCLUDE_DIRS ".")
