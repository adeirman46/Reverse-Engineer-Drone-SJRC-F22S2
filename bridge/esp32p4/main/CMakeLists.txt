idf_component_register(SRCS "main.c" "usb_aoa.c" "net.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_eth esp_netif esp_event esp_timer esp_driver_gpio lwip soc)
