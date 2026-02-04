set(srcs "flowdeck_v1v2.c" "pmw3901.c")

if(CONFIG_OPTICAL_FLOW_BACKEND_UART)
    list(APPEND srcs "optical_flow_uart.c")
endif()

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES crazyflie config deck driver)