# lfc copies usb_port.c next to the generated code, this makes it actually compile it
target_sources(${LF_MAIN_TARGET} PRIVATE usb_port.c)
