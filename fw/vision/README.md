# fw/vision: Luckfox Pico Max (RV1106G3) app

Pure parts (`bearing`, `tracker`) are host-tested in
`fw/host_test`. NPU, camera and RGA code is enabled by `BEAM_HAVE_RKNN/RKMPI/RGA` when cross
compiling with the Luckfox SDK (see CMakeLists.txt); on the host the same sources build with stubs.
