cmake_minimum_required(VERSION 3.16)
project(realtime_audio_dsp VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(RTDSP_BUILD_TESTS "Build unit tests" ON)
option(RTDSP_BUILD_APPS "Build command-line tools" ON)
option(RTDSP_SANITIZE "Build with AddressSanitizer and UBSan" OFF)

if(MSVC)
    set(RTDSP_WARNINGS /W4)
else()
    set(RTDSP_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)
endif()

if(RTDSP_SANITIZE AND NOT MSVC)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()

add_library(rtdsp
    src/wav.cpp
    src/fft.cpp
    src/biquad.cpp
    src/fir.cpp
    src/stft.cpp
    src/noise_reduction.cpp
    src/echo_canceller.cpp
    src/signals.cpp
    src/metrics.cpp
    src/block_runner.cpp
)
target_include_directories(rtdsp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(rtdsp PRIVATE ${RTDSP_WARNINGS})

if(RTDSP_BUILD_APPS)
    foreach(app rtdsp_filter rtdsp_denoise rtdsp_aec rtdsp_demo)
        add_executable(${app} apps/${app}.cpp)
        target_link_libraries(${app} PRIVATE rtdsp)
        target_compile_options(${app} PRIVATE ${RTDSP_WARNINGS})
    endforeach()
endif()

if(RTDSP_BUILD_TESTS)
    enable_testing()
    foreach(t test_fft test_wav test_biquad test_fir test_stft test_block_runner
              test_noise_reduction test_echo_canceller)
        add_executable(${t} tests/${t}.cpp)
        target_link_libraries(${t} PRIVATE rtdsp)
        target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
        target_compile_options(${t} PRIVATE ${RTDSP_WARNINGS})
        add_test(NAME ${t} COMMAND ${t})
    endforeach()
endif()
