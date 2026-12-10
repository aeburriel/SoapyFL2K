# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Antonio Eugenio Burriel <aeburriel@gmail.com>

cmake_minimum_required(VERSION 3.16)
project(SoapyFL2K VERSION 0.2.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(GNUInstallDirs)

find_package(SoapySDR "0.8" NO_MODULE REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FL2K REQUIRED IMPORTED_TARGET libosmo-fl2k)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wno-unused-parameter -O3 -fno-math-errno)
endif()

SOAPY_SDR_MODULE_UTIL(
    TARGET fl2kSupport
    SOURCES
        Registration.cpp
        Settings.cpp
        Streaming.cpp
    LIBRARIES
        PkgConfig::FL2K
)
