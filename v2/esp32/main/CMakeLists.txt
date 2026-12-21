idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES codemap2 espressif__esp32-camera espressif__esp-dsp driver esp_timer
)
