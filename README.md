# 24 V DC Motor Controller

A custom PCB that drives a 24 V brushed gearmotor. It uses a discrete four-MOSFET H-bridge, two IR2101 gate drivers, a Raspberry Pi Pico 2 (RP2350), encoder feedback, and high-side current sensing. The firmware is in C.

I designed the board in KiCad, had it made at JLCPCB, and soldered it by hand.

![3D view of the board from KiCad](docs/board-3d.png)

The finished board:

![Assembled board](docs/board-top.jpg)

[Schematic](docs/schematic.svg) | [PCB layout](docs/pcb-layout.png) | [3D view from above](docs/board-3d-top.png) | [Parts list](hardware/bom.csv)

## How it works

- **Power:** 24 V is stepped down to 12 V for the gate drivers and 5 V for the Pico.
- **H-bridge:** four IRLZ44N MOSFETs. The high side uses a bootstrap supply.
- **Dead time:** the IR2101 does not stop both MOSFETs in a leg from turning on together, so the RP2350's PWM hardware adds 1 µs of dead time on both edges.
- **Speed control:** a PID loop runs at 100 Hz using a quadrature encoder (1,920 counts per output turn).
- **Current sensing:** an INA219 reads a 10 mΩ shunt.
- **Safety:** gates are driven low first at boot, duty is capped at 92%, direction changes pause for 250 ms, and a watchdog resets the board if the code hangs.

## Measured results

| | Expected | Measured |
|---|---|---|
| 12 V rail | 11.88 V | 11.97 V |
| 5 V rail | 5.03 V | 5.0 V |
| Encoder signal at the Pico | 3.25 V | 3.25 V |
| PWM frequency | 20 kHz | 19.6 kHz (multimeter) |
| Idle current at 24 V | tens of mA | 18 mA |
| Speed at 15% duty, no load | about 50 RPM | 63 RPM |
| Supply current at 15% duty, no load | not predicted | 40 mA |

I then closed the speed loop, and the motor reached a commanded 1,500 counts/s.

## What went wrong

- **The 5 V rail read 11.15 V.** I checked the rails before connecting the Pico, so nothing was damaged. The cause was an open solder joint on a feedback resistor.
- **Four solder joints looked fine but were open.** They were on pads tied to large copper areas, which pull heat away. After that I checked every joint with a multimeter.
- **I lost two current sensors.** One was soldered with the supply still connected. The other failed when a 24 V wire was loose in its terminal. The INA219 is only rated to 26 V, so the next version would use a 36 V part.

## Not tested yet

- Dead time on an oscilloscope
- Reversing the motor while it is running
- A full recording of the speed step response
- Running under load

## Folders

- `hardware/`: KiCad 10 project, Gerbers as ordered, and parts list
- `firmware/`: C code for the Pico SDK
- `tools/`: script that plots a step-response log
- `docs/`: board pictures, schematic, and layout

The bring-up steps are called "rungs" in the code comments.

## Build the firmware

Needs the [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.1.1, CMake, and the Arm GCC toolchain.

```sh
git clone --recurse-submodules https://github.com/moqualqudah-gif/dc-motor-controller.git
cd dc-motor-controller/firmware
mkdir build && cd build
cmake .. && make
```

Hold BOOTSEL while plugging in the Pico, then copy `motor_fw.uf2` onto it.

## License

MIT. The Pico symbol and footprint come from [KiCad-RP-Pico](https://github.com/ncarandini/KiCad-RP-Pico), which has its own license.
