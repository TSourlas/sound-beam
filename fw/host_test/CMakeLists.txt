# Host-side tests: the portable firmware code (fw/common) built with the system compiler.
#   cmake -S fw/host_test -B build/host_test -G Ninja && cmake --build build/host_test && ctest --test-dir build/host_test
# or simply: fw/host_test/run_tests.sh
cmake_minimum_required(VERSION 3.16)
project(beam_host_test C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(COMMON ${CMAKE_CURRENT_SOURCE_DIR}/../common)
add_compile_options(-Wall -Wextra -Wno-unused-parameter -O2)

add_library(beam_common STATIC
    ${COMMON}/dsp/beam_dsp.c
    ${COMMON}/proto/beam_link.c
    ${COMMON}/motion/beam_accel.c
    ${COMMON}/motion/beam_axis.c
    ${COMMON}/motion/beam_foc.c
    ${COMMON}/motion/beam_motion.c)
target_include_directories(beam_common PUBLIC ${COMMON}/dsp ${COMMON}/proto ${COMMON}/motion)
target_link_libraries(beam_common PUBLIC m)

enable_testing()
add_executable(test_dsp test_dsp.c)
target_link_libraries(test_dsp beam_common)
target_compile_definitions(test_dsp PRIVATE VEC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/vectors")
add_test(NAME dsp_vs_python COMMAND test_dsp)

add_executable(test_proto test_proto.c)
target_link_libraries(test_proto beam_common)
add_test(NAME proto COMMAND test_proto)

add_executable(test_motion test_motion.c)
target_link_libraries(test_motion beam_common)
add_test(NAME motion COMMAND test_motion)

add_executable(test_accel test_accel.c)
target_link_libraries(test_accel beam_common)
add_test(NAME accel COMMAND test_accel)

add_executable(test_axis test_axis.c)
target_link_libraries(test_axis beam_common)
add_test(NAME axis COMMAND test_axis)

# Vision geometry/tracker (pure C++, no RKNN) from fw/vision
set(VISION ${CMAKE_CURRENT_SOURCE_DIR}/../vision)
add_executable(test_vision test_vision.cpp ${VISION}/src/bearing.cpp ${VISION}/src/tracker.cpp ${COMMON}/proto/beam_link.c)
target_include_directories(test_vision PRIVATE ${VISION}/src ${COMMON}/proto)
add_test(NAME vision COMMAND test_vision)
