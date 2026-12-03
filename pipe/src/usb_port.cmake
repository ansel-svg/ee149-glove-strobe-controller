# Adds the receiver port helper to the pipe program (LF copies usb_port.c next to the generated CMakeLists).
target_sources(${LF_MAIN_TARGET} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/usb_port.c)
