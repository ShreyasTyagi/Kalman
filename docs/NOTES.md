# Engineering notes

Failures, dead ends, and non-obvious behaviour. Written symptom-first, because
the symptom is what the next person will search for.

<!-- TODO (Shreyas): fill in the sections below. Each is a real failure you hit
     and diagnosed; only you have the details. Structure to keep:

       ### Symptom  — what you actually observed, verbatim if there was an error
       **Cause**    — what it turned out to be
       **Fix**      — the concrete change
       **Cost**     — roughly how long it took to find (useful signal)
-->

---

## Flight

### Drone flips immediately on takeoff, only with the AI-deck attached

**Cause.** `consolePutchar` in `src/deck/drivers/src/aideck.c` floods the
console from an interrupt-adjacent path, starving the stabiliser loop.

**Fix.** <!-- TODO: exact change. Also commit the patch — see PROVENANCE.md;
     without it a bootstrapped tree still has this bug. -->

**Cost.** <!-- TODO -->

### `track.detected` stays 0; the drone flies but follows nothing

**Cause.** Nothing is calling `inference_stamped_callback()`. The app defines
it and waits; the AI-deck deck driver
(`src/stm32/src/deck/drivers/src/aideck.c`) has to parse the GAP8 UART protocol
and invoke it. Stock firmware does not.

**Fix.** The modified `aideck.c` — the same file as the `consolePutchar` fix.

> [!WARNING]
> That modification is **not committed in this repo yet**. See "Known gaps" in
> `PROVENANCE.md`. As vendored, this failure is expected.

### `pm.vbat` frozen; parameter writes accepted but never applied

**Cause.** NRF51 firmware from the 2026.04 release running against a
2021.06-era STM32 build. The mismatch is silent — no error, no warning; the
parameter write returns success and does nothing.

**Fix.** Flash the 2021.06 firmware from cfclient *before* loading the STM32
build. Once per Crazyflie.

**Cost.** <!-- TODO -->

### `inf_z` is not usable for altitude control

**Symptom.** Feeding `inf_z` into altitude control makes the drone climb.

**Cause.** `inf_z` behaves as a roughly constant offset, not a height signal —
measured at about **+0.33 m at every tested position**, regardless of actual
geometry. `eval/logs/*.csv` shows `track.inf_z` sitting in a 0.32–0.37 band
across trials taken at very different distances and lateral offsets, while
`track.inf_x` moves as expected.

**Fix.** `app_trackmin` logs `inf_z` and never lets it reach the controller.
Height is pinned to the `hoverZ` parameter. This is why the drone does not
climb to the ceiling.

<!-- TODO: is this a units problem, a training-target problem, or a genuine
     limitation of the network? Worth one paragraph — it is the kind of thing
     a reviewer will ask about. -->

---

## Build

### `make clean` does not clean; rebuilds produce a stale binary

**Cause.** Object files under the out-of-tree app's build directory survive
`clean` and get linked into the next build.

**Fix.** `find . -name '*.o' -delete && find . -name '*.d' -delete` before
rebuilding.

<!-- TODO: flashtrack.sh handled this and is not in this repo. Add it under
     tools/, or fold the cleanup into the documented build step. -->

**Cost.** Recurring — this bit more than once.

### Flashed `STREAM=0` but still seeing 0.85 fps (or vice versa)

**Cause.** Object files do not track the compile-time define, so a rebuild
without `make clean` links the previous mode's objects.

**Fix.** Always `make clean` between modes. `tools/flash_gap8.sh` does this.

### GAP SDK Docker writes root-owned files into the source tree

**Symptom.** `Permission denied` when deleting `BUILD/` as your own user.

**Fix.** `sudo chown -R $USER:$USER .` after container builds, or run the
container with `--user $(id -u):$(id -g)`.

---

## Host environment

### `cfclient` fails to install or import on Python 3.12+

**Cause.** The 2021-era client stack (PyQt5, pyqtgraph, Quamash/asyncqt) does
not build against newer Python.

**Fix.** Python **3.11**. `requirements.txt` is a freeze of the working set.

---

## Evaluation methodology

### The network sees only the top 96 rows

Frames captured via the streamer are 160×160, but the GAP8 network input is
15360 bytes = 160 × 96. `run_fp32.py --crop top` reproduces this. Feeding the
full frame, or cropping from the bottom, produces a silently different result.

### Variance-based person detector — negative result

<!-- TODO: this is the most valuable thing in the file. Write it properly:
     - what the detector did
     - why it looked like it worked
     - how the synchronized webcam recording invalidated it
     - why that motivates appearance-based re-identification after occlusion

     Neither the detector code nor the video is in this repo any more, so the
     claim is currently unverifiable. Either recover both, or state the result
     as a finding without implying the evidence ships here. -->

### Ground truth

Five fixed standing positions, tape-measured, drone stationary. Notation
`(x, y)` in metres: `x` forward from the drone, `y` lateral, positive left.

<!-- TODO: frames per trial, recording length, lighting and background
     conditions, whether the same person was used throughout. All of it
     matters for reproducing the numbers. -->
