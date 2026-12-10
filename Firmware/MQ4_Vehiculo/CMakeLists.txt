cmake_minimum_required(VERSION 3.16)

# Componente compartido con el control remoto (protocolo del enlace de 433 MHz)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(MQ4_Vehiculo)
