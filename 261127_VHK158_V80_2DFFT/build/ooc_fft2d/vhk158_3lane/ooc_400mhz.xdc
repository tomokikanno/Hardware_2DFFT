create_clock -period 2.500 -name aclk [get_ports aclk]
set_property HD.CLK_SRC BUFGCE_X0Y0 [get_ports aclk]
set_property GCLK_DESKEW CALIBRATED [get_nets aclk]
