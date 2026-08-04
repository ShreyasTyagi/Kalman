# Setup and reproduction

Tested on Ubuntu 22.04 / 24.04, Python 3.11. All sources are vendored — there
is nothing to clone beyond this repository.

## Hardware

| Item | Notes |
|---|---|
| Crazyflie 2.1 | |
| AI-deck 1.1 | GAP8 + Himax HM01B0 + NINA-W102 ESP32 |
| Crazyradio PA | |
| Olimex ARM-USB-TINY-H | JTAG, required for GAP8 and NINA |
| <!-- TODO: flow deck? --> | |

## 1. Host environment

```bash
./tools/setup.sh          # defaults to python3.11
source venv/bin/activate
```

Creates `venv/`, installs the pinned dependencies, and installs `cfclient` and
`aideck_cpx_streamer` editable from `src/client/`. Nothing is downloaded from
another repository.

Python 3.11 specifically — the 2021-era client stack (PyQt5, pyqtgraph,
asyncqt) does not build on 3.12+.

> The evaluation scripts additionally need `torch`, `pandas`, `matplotlib` and
> `pillow`, which are **not** in `requirements.txt`.
> <!-- TODO: pin them, or split into requirements-flight/-eval.txt -->

## 2. Flash order

Order matters. Flash NRF51 first or you will chase phantom bugs — frozen
battery voltage and silently-failing parameter writes.

### 2a. NRF51 — once per Crazyflie

From cfclient, flash the **2021.06** release. This brings the NRF to a version
compatible with the STM32 build below.

### 2b. STM32

```bash
source venv/bin/activate
cd src/stm32/examples/app_trackmin
make clean && make -j8
make cload
```

`CRAZYFLIE_BASE := ../..` resolves to `src/stm32/`, so the app builds
out-of-tree against the vendored firmware with no path configuration.

If `make clean` leaves stale objects behind (it does — see `NOTES.md`):

```bash
find . -name '*.o' -delete && find . -name '*.d' -delete
```

To reflash a known-good snapshot instead of building:

```bash
python tools/flash_stm32.py prebuilt/<snapshot>/cf2.bin
```

> [!WARNING]
> The vendored `src/stm32/` is stock apart from one `Makefile` flag. The
> AI-deck driver modification that delivers inference to the app is **not
> included yet** — see "Known gaps" in `PROVENANCE.md`. Until it is, the app
> flies but `track.detected` stays 0.

### 2c. GAP8

Requires GAP SDK v3.8.1 via the Docker container in `src/docker/gapsdk`.

```bash
source venv/bin/activate
cd src/gap && gap8 3.8.1
> cd examples/pulp-frontnet
> make clean && make STREAM=0 all flash      # 30 fps, flight
```

Switching frame rate is a reflash, nothing else:

| | |
|---|---|
| `make STREAM=0 all flash` | ~30 fps, no Wi-Fi frames — **flight** |
| `make STREAM=1 all flash` | ~0.85 fps, frames stream — **capture** |

Always `make clean` between modes; object files do not track the define.
`tools/flash_gap8.sh flight|capture` does the clean-build-flash sequence and
prints which mode it produced.

The container writes root-owned files into the source tree. Afterwards:

```bash
sudo chown -R $USER:$USER .
```

### 2d. NINA ESP32

Requires ESP-IDF v5.3.1 via the container in `src/docker/espidf`. Only needed
if you are changing the Wi-Fi side; otherwise the stock AI-deck image is fine.

<!-- TODO: paste the openocd invocation you actually used, and note which
     Olimex cfg file worked. The upstream one needed adjusting. -->

## 3. Flying

```
track.enable  0 -> 1    takeoff and follow
track.enable  1 -> 0    land
```

Props-off sign check of the forward velocity is mandatory before any propped
flight — see the warning in the top-level README.

Useful log variables: `track.detected`, `track.inf_x`, `track.inf_y`,
`track.inf_z`, `track.phi`, `track.velCmd`, `track.distErr`, `track.distFilt`.

## 4. Capturing a trial

```bash
tools/flash_gap8.sh capture     # STREAM=1; STREAM=0 sends no frames
tools/capture_trial.sh          # webcam + radio log, 120 s
```

Frames land as `<trial>/camera_raw/00000.png`, 160×160. Pose logs arrive over
the radio as CSV — see `eval/logs/` for the format.

<!-- TODO: capture_trial.sh calls /tmp/logdata.py, which is not in this repo. -->

## 5. Running the evaluation

```bash
python eval/run_fp32.py \
  --data   <trials-dir> \
  --pf     <pulp-frontnet>/PyTorch \
  --model  <pulp-frontnet>/PyTorch/Models/Frontnet160x32.pt \
  --crop   top \
  --out    eval/results/fp32_results.csv
```

Writes per-frame predictions plus a `.summary.csv` of per-trial statistics, and
prints inference latency.

<!-- TODO: the PULP-Frontnet PyTorch tree and Frontnet160x32.pt are the one
     thing NOT vendored. Vendor them, or say so plainly in eval/README.md. -->

Plot a single trial's pose trace:

```bash
python eval/plot_pose.py        # TODO: hardcodes an absolute CSV path — argparse it
```

## 6. Snapshotting a working build

```bash
tools/snapshot_build.sh <short-label>
```

Copies `cf2.bin` into `prebuilt/<timestamp>_<label>/` alongside the commit, the
diff, and `git status`. Two such snapshots ship with this repo.

<!-- TODO: snapshot_build.sh still points at ~/nc-repro/repo and
     src/stm32/app/cf2.bin. Update the paths for this layout. -->
