idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES driver usb_device_uac
)