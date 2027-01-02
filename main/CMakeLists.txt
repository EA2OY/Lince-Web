# La página, en una sola pieza y comprimida (ver herramientas/junta_web.py)
set(LINCE_WEB "${CMAKE_BINARY_DIR}/web")
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
  idf_build_get_property(LINCE_PY PYTHON)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/web/index.html" "${CMAKE_CURRENT_LIST_DIR}/web/panel.html"
    "${CMAKE_CURRENT_LIST_DIR}/web/extra.js" "${CMAKE_CURRENT_LIST_DIR}/web/ingles.js" "${CMAKE_CURRENT_LIST_DIR}/../herramientas/junta_web.py")
  execute_process(COMMAND ${LINCE_PY} "${CMAKE_CURRENT_LIST_DIR}/../herramientas/junta_web.py" "${CMAKE_CURRENT_LIST_DIR}/web" "${LINCE_WEB}" RESULT_VARIABLE LINCE_MAL)
  if(LINCE_MAL)
    message(FATAL_ERROR "No se ha podido juntar la página web")
  endif()
endif()

idf_component_register(
    SRCS
        "main.c"
        "link_transport.c"
        "link_scope.c"
        "link_audio.c"
        "link_net.c"
        "link_eth.c"
        "link_rtlsdr.c"
        "link_sdr_bus.c"
        "link_radio.c"
        "lora_rx.c"
        "sdr_deco.c"
        "link_remote.c"
        "link_cluster.c"
        "link_wifi.c"
        "link_hid.c"
        "link_web.c"
        "link_sys.c"
        "link_cli.c"
    INCLUDE_DIRS "."
    EMBED_FILES "${LINCE_WEB}/index.html.gz" "${LINCE_WEB}/panel.html.gz"
    REQUIRES
        lincebus
        nvs_flash
        spi_flash
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        esp_http_client
        esp_https_server
        app_update
        espcoredump
        esp_app_format
        bootloader_support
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
# Las cuentas del receptor, deprisa: el resto se compila para depurar
set_source_files_properties(link_rtlsdr.c lora_rx.c sdr_deco.c link_radio.c PROPERTIES COMPILE_OPTIONS "-O2;-Wno-parentheses;-Wno-misleading-indentation")
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u lince_uac_ac_class_info" "-u lince_uac_as_class_info" "-u lince_ax88179_class_info" "-u lince_rtlsdr_class_info")
