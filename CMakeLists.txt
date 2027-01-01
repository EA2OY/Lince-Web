cmake_minimum_required(VERSION 3.16)
set(PROJECT_VER "0.9.2-beta")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lince_link)

# CherryUSB solo admite un hub de 4 puertos. Aquí se pone en 3 y 7, para hubs de verdad y en cascada.
# managed_components no está en Git: sin esto, quien compile desde cero pierde el cambio.
# Va después de project(), que es quien baja el componente la primera vez.
set(LINCE_USBCFG "${CMAKE_CURRENT_LIST_DIR}/managed_components/cherry-embedded__cherryusb/osal/idf/usb_config.h")
if(NOT EXISTS "${LINCE_USBCFG}")
  message(FATAL_ERROR "No está CherryUSB: ${LINCE_USBCFG}")
endif()
file(READ "${LINCE_USBCFG}" LINCE_TXT)
string(REGEX REPLACE "(#define CONFIG_USBHOST_MAX_EXTHUBS +)[0-9]+" "\\13" LINCE_NEW "${LINCE_TXT}")
string(REGEX REPLACE "(#define CONFIG_USBHOST_MAX_EHPORTS +)[0-9]+" "\\17" LINCE_NEW "${LINCE_NEW}")
if(NOT LINCE_NEW STREQUAL LINCE_TXT)
  file(WRITE "${LINCE_USBCFG}" "${LINCE_NEW}")
endif()
