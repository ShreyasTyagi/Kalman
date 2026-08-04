# CMSIS — pruned

Upstream CMSIS_5 is ~196 MB, almost all of it documentation, device packs,
RTOS/NN/DAP components, and vendor examples the Crazyflie build never touches.

Only the parts referenced by `vendor/Kbuild` and the firmware include paths are
vendored here:

- `CMSIS/Core/` — `Core/Include` is on the include path
- `CMSIS/DSP/Include/` — on the include path
- `CMSIS/DSP/Source/` — compiled; every object in `vendor/Kbuild` lives here

Restore the full tree if you need anything else:

    git clone https://github.com/ARM-software/CMSIS_5.git
