cmake_minimum_required(VERSION 3.16)
set(PROJECT_VER "0.9.3-beta")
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

# Arreglos de los cuelgues al desconectar y reconectar aparatos
idf_build_get_property(LINCE_PY PYTHON)

# Al reiniciar sin cortar la corriente, un aparato puede no contestar a la primera (el receptor, o la radio) y CherryUSB no lo vuelve a intentar.
# Aquí se le añaden cuatro intentos más.
set(LINCE_HUB "${CMAKE_CURRENT_LIST_DIR}/managed_components/cherry-embedded__cherryusb/class/hub/usbh_hub.c")
file(READ "${LINCE_HUB}" LINCE_TXT)
string(FIND "${LINCE_TXT}" "lince_otra" LINCE_YA)
if(LINCE_YA EQUAL -1)
  string(REPLACE "    uint16_t portchange_index;\n    uint16_t portstatus;" "    uint16_t portchange_index;\n    uint8_t lince_otra[16] = { 0 };\n    uint16_t portstatus;" LINCE_NEW "${LINCE_TXT}")
  string(REPLACE "enumerate fail\\r\\n\", child->port);\n" "enumerate fail\\r\\n\", port + 1);\n                        if (port < 16 && lince_otra[port]++ < 4) { usb_osal_msleep(250); portchange_index |= (1 << (port + 1)); port--; }\n" LINCE_NEW "${LINCE_NEW}")
  string(FIND "${LINCE_NEW}" "lince_otra[port]++" LINCE_YA)
  if(LINCE_YA EQUAL -1)
    message(WARNING "CherryUSB ha cambiado: no se han podido añadir los reintentos del hub")
  else()
    file(WRITE "${LINCE_HUB}" "${LINCE_NEW}")
  endif()
endif()
execute_process(COMMAND ${LINCE_PY} "${CMAKE_CURRENT_LIST_DIR}/herramientas/parche_usb.py" "${CMAKE_CURRENT_LIST_DIR}/managed_components/cherry-embedded__cherryusb" RESULT_VARIABLE LINCE_MAL)
if(LINCE_MAL)
  message(FATAL_ERROR "No se han podido poner los arreglos de CherryUSB")
endif()
