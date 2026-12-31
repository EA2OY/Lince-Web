idf_component_register(
    SRCS
        "main.c"
        "link_transport.c"
        "link_scope.c"
        "link_audio.c"
        "link_net.c"
        "link_eth.c"
        "link_remote.c"
        "link_cluster.c"
        "link_wifi.c"
        "link_hid.c"
        "link_web.c"
        "link_cli.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "web/index.html"
    REQUIRES
        lincebus
        nvs_flash
        spi_flash
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        esp_http_client
        mbedtls
        cjson
        lwip
        console
        esp_driver_uart
        esp_driver_gpio
        esp_driver_tsens
        esp_timer
        cherryusb
)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u lince_uac_ac_class_info" "-u lince_uac_as_class_info" "-u lince_ax88179_class_info")
