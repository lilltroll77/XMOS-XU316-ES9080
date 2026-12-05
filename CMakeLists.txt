cmake_minimum_required(VERSION 3.21)
include($ENV{XMOS_CMAKE_PATH}/xcommon.cmake)
project(hello_world)

set(APP_HW_TARGET XU316-1024-QF60A-C32.xn)

# One build config so far. -g lets xgdb bind breakpoints. -O0 keeps the source lines.
#set(APP_COMPILER_FLAGS_Debug -g -O0)
set(APP_COMPILER_FLAGS_Debug -O3 -Os -fxscope )
#-DNO_STDIO

set(APP_DEPENDENT_MODULES "lib_spdif(7.0.0)" "lib_i2c(6.4.1)" "lib_xassert(4.3.2)" "lib_src(2.5.0)")
set(XMOS_SANDBOX_DIR ${CMAKE_SOURCE_DIR}/../xmos_sandbox)

XMOS_REGISTER_APP()
