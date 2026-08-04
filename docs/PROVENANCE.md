# Provenance

Everything is vendored. Nothing is fetched at build time. This file records
what came from where, at which version, and what was changed — because vendored
code without provenance is unmaintainable.

## Vendored components

| Path | Origin | Version | Licence |
|---|---|---|---|
| `src/stm32/` | [bitcraze/crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware) | `9ea01cd3c0522ca3f9bc1be9082acee1f9fa2848` (2026-06-18) | GPL-3.0 |
| `src/stm32/vendor/CMSIS/` | [ARM-software/CMSIS_5](https://github.com/ARM-software/CMSIS_5) | submodule pin of the above | Apache-2.0 |
| `src/stm32/vendor/FreeRTOS/` | [FreeRTOS/FreeRTOS-Kernel](https://github.com/FreeRTOS/FreeRTOS-Kernel) | submodule pin | MIT |
| `src/stm32/vendor/{libdw1000,cmock,unity}/` | Bitcraze / ThrowTheSwitch | submodule pins | MIT / BSD |
| `src/gap/`, `src/nina/`, `src/client/`, `src/docker/` | [idsia-robotics/nanocockpit](https://github.com/idsia-robotics/nanocockpit) | `741f12b` | Apache-2.0 |
| `src/gap/examples/pulp-frontnet/app/networks/frontnet-160x32-bgaug/` | DORY-generated from PULP-Frontnet | as shipped with NanoCockpit `741f12b` | Apache-2.0 |

The firmware version was verified, not guessed: all 293 stock files retained
from the original working tree are byte-identical to `9ea01cd`.

> [!NOTE]
> `src/stm32/` is GPL-3.0 while the rest is Apache-2.0. Check the licence
> implications before publishing this repository or reusing it commercially.
> <!-- TODO: confirm with your supervisors which licence the combined work
>      ships under. -->

## Pruning

`src/stm32/vendor/CMSIS/` is **not** the complete CMSIS_5 tree. Upstream is
~196 MB, almost all documentation, device packs, and RTOS/NN/DAP components the
Crazyflie build never references. Only `CMSIS/Core/`, `CMSIS/DSP/Include/` and
`CMSIS/DSP/Source/` are kept — the include paths and every object listed in
`vendor/Kbuild`. See `src/stm32/vendor/CMSIS/PRUNED.md`.

Unused FreeRTOS compiler ports (IAR, Keil, Renesas, Softune, …) were also
dropped; the GCC ARM_CM4F port used by the Crazyflie is present.

Nothing else was pruned. Build output, virtualenvs, and captured frames are
excluded by `.gitignore`, not deleted from upstream sources.

## Toolchain versions

| | |
|---|---|
| NRF51 firmware | **2021.06**, flashed from cfclient — see caution below |
| GAP SDK | **v3.8.1** (Docker, `src/docker/gapsdk`) |
| ESP-IDF | **v5.3.1** (Docker, `src/docker/espidf`) |
| Python | **3.11** |
| JTAG | Olimex ARM-USB-TINY-H |

> [!CAUTION]
> The NRF51 and STM32 firmware versions must match. Flash the 2021.06 release
> from cfclient *before* loading this STM32 build. A 2026.04-era NRF against
> this STM32 build produces frozen `pm.vbat` readings and parameter writes that
> fail silently with no error. See `NOTES.md`.

## Original work

| Path | |
|---|---|
| `src/stm32/examples/app_trackmin/` | the follow controller — entirely ours |
| `eval/` | the whole evaluation pipeline |
| `tools/setup.sh`, `flash_gap8.sh`, `flash_stm32.py`, `snapshot_build.sh`, `capture_trial.sh` | ours |
| `docs/` | ours |

## Modifications to vendored code

| File | Change | Why |
|---|---|---|
| `src/stm32/Makefile` | `ARCH_CFLAGS += -Wno-error=unused-function` | stock `-Werror` rejects the app build |
| `src/gap/examples/pulp-frontnet/Makefile` | added `STREAM` variable | selects the streamer at build time instead of by editing a header |
| `src/gap/examples/pulp-frontnet/config.h` | `STREAMER_DISABLE` no longer hardcoded | driven by `STREAM`; header keeps a 30 fps fallback |
| `src/gap/examples/pulp-frontnet/config.h` | verbose defines gated | <!-- TODO --> |
| `src/client/.../cfclient/__init__.py` | <!-- TODO --> | |
| `src/client/.../ui/tabs/FlightTab.py` | <!-- TODO --> | |

Diffs for the two snapshotted builds: `prebuilt/*/patch.diff`.

## Known gaps

> [!WARNING]
> **1. The AI-deck driver is stock, so the app never receives an inference.**
>
> `app_trackmin` defines `inference_stamped_callback(const inference_stamped_t*)`
> and waits to be called. Nothing in stock `crazyflie-firmware` calls it —
> `src/deck/drivers/src/aideck.c` has to parse the GAP8 UART protocol and invoke
> it. That is the same file as the `consolePutchar` fix.
>
> As vendored, the build succeeds and the drone flies, but `track.detected`
> stays 0 and it follows nothing.
>
> <!-- TODO: recover your modified aideck.c and commit it over the stock file,
>      then record the diff in the table above. Without it this repo does not
>      reproduce a working system, which is the one thing it claims to do. -->

> [!WARNING]
> **2. The fp32 reference is not vendored.**
>
> `eval/run_fp32.py` needs the PULP-Frontnet PyTorch tree and the
> `Frontnet160x32.pt` checkpoint. Neither is here, so the fp32 half of the
> evaluation cannot be reproduced from this repo alone.
>
> <!-- TODO: vendor github.com/idsia-robotics/pulp-frontnet (PyTorch/ only) and
>      the checkpoint, or state plainly in eval/README.md that this half needs
>      an external download. -->

> [!WARNING]
> **3. `tools/capture_trial.sh` calls `/tmp/logdata.py`**, which is not in this
> repo. The script does not run on a fresh clone.
>
> <!-- TODO: move logdata.py into tools/ and fix the path. -->
