import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/adfa-viona/Downloads/asv_sim_ws_fixed/install/asv_sim'
