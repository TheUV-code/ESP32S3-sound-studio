idf_component_register(
    SRCS
        "main.c"
        "audio_engine.c"
        "chain.c"
        "scenes.c"
        "usb_audio_io.c"
        "generators.c"
        "console_cmds.c"
        "modules/modules.c"
        "modules/mod_gain.c"
        "modules/mod_eq.c"
        "modules/mod_comp.c"
        "modules/mod_limit.c"
        "modules/mod_gate.c"
        "modules/mod_filter.c"
    INCLUDE_DIRS "." "modules"
    PRIV_REQUIRES console esp_timer esp_driver_uart nvs_flash
)
