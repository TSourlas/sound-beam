# beam-vision for the Luckfox Pico Max (RV1106G3, Buildroot, uclibc).
#
# Cross build (Ubuntu 22.04 with the Luckfox SDK, as in luckfox_pico_rknn_example):
#   export LUCKFOX_SDK=~/luckfox-pico
#   cmake -S fw/vision -B build/vision -DCMAKE_TOOLCHAIN_FILE=fw/vision/toolchain-rv1106.cmake
#   cmake --build build/vision
# Host build (stubs, for compile checks only):  cmake -S fw/vision -B build/vision-host
cmake_minimum_required(VERSION 3.16)
project(beam_vision C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(COMMON ${CMAKE_CURRENT_SOURCE_DIR}/../common)

add_executable(beam-vision
    src/main.cpp src/bearing.cpp src/tracker.cpp src/models.cpp src/rknn_model.cpp
    src/gallery.cpp src/camera.cpp src/uart_link.cpp ${COMMON}/proto/beam_link.c)
target_include_directories(beam-vision PRIVATE src ${COMMON}/proto)
target_compile_options(beam-vision PRIVATE -Wall -Wextra -O2)

if(DEFINED ENV{LUCKFOX_SDK} AND CMAKE_CROSSCOMPILING)
    set(SDK $ENV{LUCKFOX_SDK})
    # paths as laid out in luckfox-pico (media/ and the rknpu2 runtime for rv1106 / uclibc)
    set(RKNN_DIR ${SDK}/media/rknpu2/runtime/Linux/librknn_api)
    set(MPI_DIR  ${SDK}/media/rockit/rockit)
    set(AIQ_DIR  ${SDK}/media/isp/release_camera_engine_rkaiq_rv1106_arm-rockchip830-linux-uclibcgnueabihf)
    set(RGA_DIR  ${SDK}/media/rga/release_rga_rv1106_arm-rockchip830-linux-uclibcgnueabihf)
    target_compile_definitions(beam-vision PRIVATE BEAM_HAVE_RKNN BEAM_HAVE_RKMPI BEAM_HAVE_RGA RV1106_1103)
    target_include_directories(beam-vision PRIVATE
        ${RKNN_DIR}/include ${MPI_DIR}/mpi/sdk/include ${AIQ_DIR}/include/uAPI2 ${AIQ_DIR}/include/common
        ${AIQ_DIR}/include/xcore ${AIQ_DIR}/include/algos ${AIQ_DIR}/include/iq_parser ${AIQ_DIR}/include/iq_parser_v2
        ${RGA_DIR}/include ${SDK}/media/samples/example/common)
    target_link_directories(beam-vision PRIVATE ${RKNN_DIR}/armhf-uclibc ${MPI_DIR}/lib ${AIQ_DIR}/lib ${RGA_DIR}/lib)
    target_link_libraries(beam-vision PRIVATE rknnmrt rockit rockchip_mpp rkaiq rga pthread)
endif()

install(TARGETS beam-vision DESTINATION oem/beam)
install(FILES S99beam-vision DESTINATION etc/init.d PERMISSIONS OWNER_EXECUTE OWNER_READ OWNER_WRITE)
