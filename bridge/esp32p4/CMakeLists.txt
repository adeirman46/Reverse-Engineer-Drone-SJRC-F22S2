# Pindad UGV-UAV USB bridge for the ESP32-P4 (ESP-IDF 6.1). Build: idf.py build; flash: idf.py -p PORT flash
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(pindad_bridge)

# Receive from the remote in transfers of up to CONFIG_TINYUSB_VENDOR_EPSIZE bytes instead of one 64-byte packet
# at a time: with single packets the endpoint is busy between packets and the remote's USB waits for the next
# millisecond, which caps the link near 64 KB/s (the video needs about 430 KB/s). A transfer still ends at the
# remote's short packet, so nothing waits long.
idf_component_get_property(tinyusb_lib espressif__esp_tinyusb COMPONENT_LIB)
target_compile_definitions(${tinyusb_lib} PRIVATE CFG_TUD_VENDOR_RX_NEED_ZLP=1)
