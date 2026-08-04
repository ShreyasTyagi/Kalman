import sys, cflib.crtp
from cflib.bootloader import Bootloader, Target
cflib.crtp.init_drivers()
bl = Bootloader()
try:
    if not bl.start_bootloader(warm_boot=False):
        print("Not in bootloader."); sys.exit(1)
    bl.flash(sys.argv[1], targets=[Target('cf2','stm32','fw',[],[])])
    bl.reset_to_firmware(); print("DONE.")
finally:
    bl.close()
