# ESP32-C6 MAX31865 Temperature Sensor Node
# LoRa Wireless Communication + ULP LP-Core Co-processor
# FreeRTOS based firmware
cmake_minimum_required(VERSION 3.16)

set(PROJECT_NAME "max31865_temp_node")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(${PROJECT_NAME})
