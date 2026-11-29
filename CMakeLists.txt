cmake_minimum_required(VERSION 3.10)
project(sdr_test CXX)


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(SOAPYSDR REQUIRED SoapySDR)


add_executable(sdr_test src/main.cpp)

target_include_directories(sdr_test PRIVATE ${SOAPYSDR_INCLUDE_DIRS})
target_link_libraries(sdr_test PRIVATE ${SOAPYSDR_LIBRARIES} m)
target_compile_options(sdr_test PRIVATE ${SOAPYSDR_CFLAGS_OTHER})