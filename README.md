# Autonomous Person-Following Nano-Drone using PULP-Frontnet on Crazyflie 2.1
A 27-gram drone that finds a person with its own camera and follows them, running the whole neural network onboard. No external computer, no motion capture, no GPS. The camera, the network and the controller all live on the drone itself.

## Core concepts implemented :

- Onboard CNN inference on a RISC-V multicore SoC
- 8-bit quantized network deployment
- Camera acquisition and cropping on embedded hardware
- Inter-processor communication over UART and SPI
- Closed-loop velocity control from network output
- Exponential moving average filtering
- Saturation clamping for stability
- Quantitative evaluation against measured ground truth

## What the system does

The drone looks straight ahead with a small grayscale camera. Every frame goes into a neural network which outputs where the person is relative to the drone. The controller turns that into a velocity command, and the drone moves to keep the person at a fixed distance in front of it.

The whole loop closes onboard. Inference runs at about 30 frames per second and the control task runs every 20 milliseconds at 50 Hz, and none of it leaves the drone.

## Hardware

- **Crazyflie 2.1** : The base drone. Weighs 27 grams. Runs the flight controller on an STM32F405 and the radio on an NRF51822.
- **AI-deck 1.1** : An add-on board that gives the drone eyes and a brain. It carries three things :
  - **GAP8** : A 9-core RISC-V processor. 1 fabric controller core plus an 8-core cluster. This is what runs the neural network.
  - **Himax HM01B0** : A grayscale camera. Very low power, which matters when your whole power budget is a 250 mAh battery.
  - **NINA-W102** : An ESP32 module which handles Wi-Fi, used only for streaming frames to my laptop during debugging.
- **Crazyradio PA** : USB dongle to talk to the drone from the laptop.
- **Olimex ARM-USB-TINY-H** : JTAG programmer. Needed to flash the GAP8 and the ESP32, since they cannot be flashed over the radio.

## System Architecture

Three separate processors have to cooperate, and each one is programmed with a different toolchain. This was the part I underestimated the most.

- **Camera to GAP8** : The Himax captures a 162x162 grayscale frame. GAP8 crops it and hands it to the network.
- **GAP8** : Runs the quantized Frontnet network on the 8-core cluster and produces four numbers, which are x, y, z and phi.
- **GAP8 to STM32** : The four numbers are sent over UART to the flight controller.
- **STM32** : Runs my tracking application. It filters the numbers, converts them into a velocity setpoint, and hands that to the commander which drives the motors.
- **GAP8 to NINA to laptop** : Optional. Streams camera frames over Wi-Fi for debugging. This path is disabled during flight, for reasons explained further down.

## The Network

The network is PULP-Frontnet, from IDSIA. It is a small convolutional network designed specifically to fit on a microcontroller-class device.

- **Input** : A 160x96 grayscale image. Note that the camera gives 160x160 but the network only consumes the **top 96 rows**. The input buffer is 15360 bytes, which is exactly 160 x 96.
- **Body** : 8 convolutional layers with batch normalisation and ReLU, one pooling layer.
- **Output** : A fully connected layer producing 4 values.

| Output | Meaning |
|---|---|
| x | Forward distance to the person, in metres |
| y | Lateral offset, in metres, positive to the left |
| z | Height of the person relative to the drone, in metres |
| phi | Orientation of the person, in radians |

The version flashed on the drone is `frontnet-160x32-bgaug`, quantized to **8-bit integers** and compiled to C code by the DORY tool. Quantization is not optional here. The GAP8 has no floating point unit worth using and only 512 KB of L2 memory, so a float model simply will not run at a useful speed.

## Control Law

Once the network output arrives, the controller has to turn four noisy numbers into motion. I kept this deliberately simple.

### Filtering

A single exponential moving average is applied to x and y :

xF = xF + α (x - xF)

yF = yF + α (y - yF)

where α = 0.30. Only one smoothing knob, so there is only one thing to tune.

### Velocity commands

Forward velocity holds a set distance :

vx = clamp(distKp × (xF - desiredDist), velMax)

Lateral velocity centres the person :

vy = clamp(latKp × yF, velMax)

### Yaw command

The bearing to the person is computed first, then converted to a yaw rate :

bearing = atan2(yF, max(xF, bearFloor))

yawRate = clamp(yawKp × bearing, yawMax)

The `bearFloor` term stops the denominator collapsing when the person walks very close to the drone, which otherwise makes the bearing swing wildly.

### Height

z = hoverZ

Height is a constant. This is intentional and I explain why in the challenges section.

### Default parameters

| Parameter | Default | Meaning |
|---|---|---|
| hoverZ | 0.80 m | Flight height, fixed |
| alpha | 0.30 | EMA smoothing factor |
| desiredDist | 1.50 m | Distance to hold from the person |
| distKp | 0.60 | Forward gain |
| latKp | 0.80 | Lateral gain |
| velMax | 0.25 m/s | Hard clamp on both horizontal axes |
| yawKp | 30.0 | Yaw gain |
| yawMax | 25.0 deg/s | Hard clamp on yaw rate |
| bearFloor | 0.80 m | Floor on the atan2 denominator |

The important design decision here is that the clamps are **hard limits, not suggestions**. The stabilizer saturates when a single bad inference gets amplified into an aggressive setpoint. The fix is not more filtering, it is capping how much damage one bad frame can do. If the drone still misbehaves, turn velMax and yawMax down, not up.

### Flight state machine

The application runs a small state machine so that one parameter controls everything :

IDLE → TAKEOFF → TRACK → LAND → STOP → IDLE

Setting `track.enable` to 1 takes off and starts following. Setting it back to 0 lands. If inference goes stale for more than 250 ms, velocities are zeroed but the drone keeps hovering rather than falling out of the sky.

## The two frame rates

This confused me for a long time so it deserves its own section.

Streaming camera frames over Wi-Fi and running inference both need GAP8 cycles, and there are not enough for both. There is no clever configuration that gives you both. You pick one at build time :

| Build | Inference rate | Wi-Fi frames | Use for |
|---|---|---|---|
| `make STREAM=0 all flash` | **~30 fps** | none | Flying |
| `make STREAM=1 all flash` | **~0.85 fps** | yes | Capturing data, debugging |

Originally this was a `#define` buried in `config.h`, which meant I kept flying builds that I thought were fast and were not. I moved it into the Makefile so it is a visible build argument, and wrote `tools/flash_gap8.sh flight` and `tools/flash_gap8.sh capture` so it is one command either way.

One thing to remember : always `make clean` between the two modes. The object files do not track the define, so a rebuild without cleaning silently links the previous mode.

## Dataset and Evaluation

To check whether the onboard network is actually accurate, I compared it against the unquantized model running on my laptop, using positions I measured with tape.

- The drone was placed stationary.
- A person stood at 5 fixed positions, measured with a tape measure.
- Positions are written as (x, y) in metres, x forward and y lateral.
- The GAP8 predictions were logged over the radio at 30 fps into CSV files.
- The same scenes were run through the fp32 model on the laptop using `eval/run_fp32.py`.

The raw logs are in `eval/logs/` and the working spreadsheet is in `eval/results/`.

## Results

![GAP8 vs fp32 vs ground truth](eval/results/gap8_vs_fp32.png)

Mean absolute error across the 5 positions :

| Model | Error in x (forward) | Error in y (lateral) |
|---|---|---|
| GAP8, int8, onboard | **0.179 m** | **0.126 m** |
| fp32 reference, laptop | 0.531 m | 0.167 m |

Per-position numbers are in `eval/results/comparison.csv`.

### An important caveat

The quantized model scoring better than the fp32 model looks like a surprising result, and it would be wrong to report it as one. **The two models are from different training runs, not just different precisions.** The onboard model `frontnet-160x32-bgaug` was trained with background augmentation and the fp32 checkpoint was not. So this comparison says nothing at all about the cost of quantization. It only says that the model actually flying on the drone is accurate enough to fly with.

To measure quantization properly I would need to quantize the same checkpoint and compare that. That is future work.

## Demo

### First person view

The camera feed as the drone sees it, with the network output drawn on top.

[Download FPV demo (8 MB)](media/fpv_demo.mp4)

### Third person view

The drone following a person across the lab.

[Download FPV demo (8 MB)](media/tpv_demo.mp4)

## How to recreate this build

Everything needed is vendored inside this repository. There are no submodules and nothing is downloaded from another repository at build time. See `docs/PROVENANCE.md` for the exact versions of everything and what was changed.

### Step 1 : Host environment

```bash
./tools/setup.sh
source venv/bin/activate
```

This creates the virtual environment and installs `cfclient` from `src/client/`. **Python 3.11 is required.** The client stack is from 2021 and does not build on 3.12 or newer.


### Step 2 : STM32 flight controller

```bash
cd src/stm32/examples/app_trackmin
make clean && make -j8
make cload
```

The application builds out of tree against the vendored firmware, so there are no paths to configure.

### Step 3 : GAP8

This needs the GAP SDK v3.8.1 Docker container, defined in `src/docker/gapsdk`.

```bash
cd src/gap && gap8 3.8.1
> cd examples/pulp-frontnet
> make clean && make STREAM=0 all flash
```

Use `STREAM=0` for flying and `STREAM=1` for capturing data.

The container runs as root and leaves root-owned files in the source tree, so run `sudo chown -R $USER:$USER .` afterwards or your next clean will fail.

### Step 4 : NINA ESP32

Only needed if you are changing the Wi-Fi side. Needs the ESP-IDF v5.3.1 container in `src/docker/espidf`, and the Olimex JTAG programmer.


### Step 5 : Fly

Connect with cfclient, then set `track.enable` to 1. Set it back to 0 to land.

Before flying with propellers on, do the props-off test. Move a target closer and further and confirm that `track.vx` is positive when the person is far and negative when they are close. A sign error here drives the drone straight into the person.

## Challenges faced

This is the section I would have wanted to read before starting, so I am writing it properly. Almost none of this is documented anywhere.

### The drone flipped on every takeoff

The drone would arm, spin up, and immediately flip over. It only happened with the AI-deck attached, which made me suspect a weight or balance problem for far too long.

The actual cause was `consolePutchar` being called in a flood from `aideck.c`, from a path close to an interrupt. This starved the stabilizer loop of the time it needed, so by the time the attitude controller ran, the drone was already tipping. It was not a control tuning problem at all, it was a scheduling problem.



### inf_z is not a height signal

I assumed the z output of the network was the person's height and tried to use it for altitude control. The drone climbed.

Looking at the logs, `inf_z` sits at roughly **+0.33 m at every single tested position**, regardless of the actual geometry. Across all five ground truth positions it stayed in a 0.32 to 0.37 band while `inf_x` moved exactly as expected. It is behaving as a constant offset, not a measurement.

So the controller logs `inf_z` and never lets it touch the motors. Height is nailed to `hoverZ`. This is why the drone does not climb to the ceiling.


### make clean did not clean

I would change the source, rebuild, flash, and get the old behaviour back. Object files were surviving `make clean` and being linked into the next build. This one cost me the most time in total because it did not fail loudly, it just quietly gave me the previous binary and made me distrust changes that were actually correct.

The workaround is to delete them explicitly :

```bash
find . -name '*.o' -delete && find . -name '*.d' -delete
```

### cfclient would not install

The Crazyflie client stack is from 2021 and depends on PyQt5, pyqtgraph and asyncqt, none of which build on modern Python. I lost a day to this before accepting that the answer is simply to use Python 3.11. `requirements.txt` is a freeze of the set that actually works.

### Streaming and inference cannot coexist

I spent a while thinking my network was slow, when in fact it was fine and the Wi-Fi streamer was eating the cycles. 0.85 fps with streaming, 30 fps without. Covered in its own section above.

### A negative result on person detection

Before using Frontnet I tried a much simpler idea : detect a person using frame-to-frame variance, on the theory that a moving person creates variance and a static background does not. It appeared to work when I eyeballed it.

I then recorded a webcam video synchronised with the drone's own log, so I could compare what the detector claimed against what was actually happening in the room. It did not hold up. The variance was tracking lighting changes and camera noise, not the person.

This was disappointing at the time but it is the reason the project moved to a proper appearance-based network, and it is the motivation for the re-identification work I want to do next. A negative result that changes your direction is still a result.


### Three chips, three toolchains

Not a bug, but worth stating. The STM32 builds with GCC ARM, the GAP8 needs a RISC-V toolchain inside a Docker container, and the ESP32 needs a completely different Docker container. Two of the three need a JTAG programmer. A change that touches the protocol between processors means rebuilding and reflashing more than one of them, in the right order.

## Current limitation

There is one thing still missing from this repository and I would rather say it clearly than let someone discover it.

`app_trackmin` defines `inference_stamped_callback()` and waits to be called with an inference. In stock Crazyflie firmware, **nothing calls it.** The AI-deck driver has to parse the UART protocol from the GAP8 and invoke it, and that is a modification to `aideck.c` which is not committed here yet.

So as this repository currently stands, the code builds and the drone flies, but `track.fresh` stays 0 and it will not follow anything. Recovering and committing that file is the first thing on my list.

# Future Improvements

There are several directions this can go.

- **Re-identification after occlusion** : Right now if the person walks behind something, the drone loses them completely and has no way to know it is the same person when they reappear. An appearance-based re-identification step would fix this. This is the direction I am most interested in.
- **Proper quantization study** : Quantize the same checkpoint that the fp32 model uses, so the comparison actually measures quantization instead of measuring two different training runs.
- **Use inf_z properly** : Understand why it behaves as a constant and either fix it or drop it from the network output.
- **More ground truth positions** : Five positions is thin. More positions, and moving targets rather than only static ones.
- **Recover the streaming path** : It would be genuinely useful to see what the network sees while flying, even at a reduced frame rate.
- **Onboard logging** : Currently everything is logged over the radio, which limits both range and rate.

## What I learned :

This was much harder than anything I had built before, and most of the difficulty was not where I expected it. I expected the neural network to be the hard part. It was not, it was already trained and it worked. The hard part was everything around it.

- Deploying a neural network onto hardware with no floating point unit and half a megabyte of memory
- Quantization as a deployment requirement rather than an optimisation
- Getting three different processors with three different toolchains to cooperate
- Debugging failures that produce no error message at all, like the silent NRF mismatch
- That timing and scheduling can look exactly like a control tuning problem
- Building a controller that is safe by construction, using hard clamps instead of trusting the input
- Measuring against real ground truth instead of trusting a number that looks reasonable
- That a negative result which changes your direction is worth keeping and writing down
- Writing things down while I still remember why, because I have already forgotten and re-derived the same fix twice

## Credits

Built on [PULP-Frontnet](https://github.com/idsia-robotics/pulp-frontnet) and [NanoCockpit](https://github.com/idsia-robotics/nanocockpit) by Elia Cereda, Alessandro Giusti and Daniele Palossi at IDSIA, and on [crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware) by Bitcraze.
