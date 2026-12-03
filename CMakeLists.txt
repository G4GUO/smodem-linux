cmake_minimum_required(VERSION 3.16)
project(smodem C CXX)

# smodem -- MIL-STD-188-110D style modem.
#
# This is the Linux build.  The Visual Studio project files were removed along with
# the Windows build; see PORTING.md for what the port changed.
#
#   cmake -S . -B build                        # with the Radioberry radio
#   cmake -S . -B build -DSMODEM_RADIO=OFF     # no radio: DSP only
#
# Options
#   SMODEM_RADIO   ON/OFF  build the Radioberry front end (default ON)
#   SMODEM_RB_DIR  path    the radioberry C library (default ../hf_libs/radioberry)
#   SMODEM_NATIVE  ON      -march=native (default OFF: portable binaries)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(SMODEM_RADIO ON CACHE BOOL "Build the Radioberry radio front end")
set(SMODEM_RB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../hf_libs/radioberry"
    CACHE PATH "Directory holding radioberry.c and radioberry.h")
set(SMODEM_NATIVE OFF CACHE BOOL "Build with -march=native")

file(GLOB SMODEM_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/smodem/*.cpp)

if(SMODEM_RADIO)
    if(NOT EXISTS ${SMODEM_RB_DIR}/radioberry.c)
        message(FATAL_ERROR "SMODEM_RADIO=ON but ${SMODEM_RB_DIR}/radioberry.c does not"
                            " exist; set SMODEM_RB_DIR, or configure with -DSMODEM_RADIO=OFF")
    endif()
    list(APPEND SMODEM_SOURCES ${SMODEM_RB_DIR}/radioberry.c)
    message(STATUS "Radioberry: ${SMODEM_RB_DIR}")
else()
    message(STATUS "Radioberry: off -- building the DSP path only")
    list(REMOVE_ITEM SMODEM_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/smodem/radio.cpp)
endif()

add_executable(smodem ${SMODEM_SOURCES})

target_include_directories(smodem PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/smodem)

# These sources are MSVC-era C++: they use M_PI and friends, which glibc only
# exposes with _GNU_SOURCE.
target_compile_definitions(smodem PRIVATE _GNU_SOURCE)

if(SMODEM_RADIO)
    target_include_directories(smodem PRIVATE ${SMODEM_RB_DIR})
else()
    # mdefs.h defines __RADIO__ unless this is set.
    target_compile_definitions(smodem PRIVATE SMODEM_NO_RADIO)
endif()

target_link_libraries(smodem PRIVATE m pthread)

if(NOT MSVC)
    target_compile_options(smodem PRIVATE -Wall -Wextra -Wno-unused-parameter
                                           -Wno-sign-compare -Wno-unused-but-set-variable)
endif()

if(SMODEM_NATIVE)
    target_compile_options(smodem PRIVATE -march=native)
endif()

install(TARGETS smodem RUNTIME DESTINATION bin)
