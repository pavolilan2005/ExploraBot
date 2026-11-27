cmake_minimum_required(VERSION 3.16)
# PlatformIO proporciona src y su componente interno mediante EXTRA_COMPONENT_DIRS.
if(NOT DEFINED EXTRA_COMPONENT_DIRS)
    set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/src")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(estacion_terrena)
