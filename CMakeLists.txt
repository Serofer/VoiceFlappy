cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME VoiceFlappy)


# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # FreeRTOS Core:
    RTOS/FreeRTOS/croutine.c
    RTOS/FreeRTOS/event_groups.c
    RTOS/FreeRTOS/list.c
    RTOS/FreeRTOS/queue.c
    RTOS/FreeRTOS/stream_buffer.c
    RTOS/FreeRTOS/tasks.c
    RTOS/FreeRTOS/timers.c

    # FreeRTOS port:
    RTOS/FreeRTOS/portable/GCC/ARM_CM4F/port.c

    # tband:
    RTOS/tband/src/tband.c
    RTOS/tband/src/tband_freertos.c
    RTOS/tband/src/tband_backend.c
    Core/Src/tband_config.c

    # App:
    Application/application.c

    #Drivers:
    Application/ssd1309_driver.c
    Application/dsp.c

    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # FreeRTOS:
    RTOS/FreeRTOS/include

    # FreeRTOS port:
    RTOS/FreeRTOS/portable/GCC/ARM_CM4F/

    # tband:
    RTOS/tband/inc/
    RTOS/tband/portable/GCC_ARM_CM4F_FREERTOS/

    # App:
    Application/

    # Add user defined include paths
    Libs/CMSIS_DSP
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    ${CMAKE_CURRENT_LIST_DIR}/Libs/CMSIS_DSP/libarm_cortexM4lf_math.a


    # Add user defined libraries
)

# Enable additional warnings:
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
