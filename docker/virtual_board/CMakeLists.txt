# Extra ESP-IDF component, copied next to the authors' components for emulation only.
# The authors' sources are not edited: the calls below are redirected by the linker.
idf_component_register(SRCS "virtual_board.cpp"
                       REQUIRES m5stack__m5unified esp_eth esp_netif esp_wifi esp_event
                                wifi_provisioning lwip esp_timer
                       WHOLE_ARCHIVE)
set(wrapped
    _ZN2m59I2C_Class5beginEv
    _ZNK2m59I2C_Class5startEhbm
    _ZNK2m59I2C_Class4stopEv
    _ZNK2m59I2C_Class5writeEh
    _ZNK2m59I2C_Class5writeEPKhj
    _ZNK2m59I2C_Class4readEPhjb
    esp_netif_create_default_wifi_sta
    esp_netif_create_default_wifi_ap
    esp_random
    esp_wifi_init
    esp_wifi_set_ps
    esp_wifi_set_mode
    esp_wifi_get_config
    esp_wifi_start
    wifi_prov_mgr_init
    wifi_prov_mgr_deinit
    wifi_prov_mgr_is_provisioned)
foreach(symbol ${wrapped})
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=${symbol}")
endforeach()
