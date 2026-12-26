# Personal sound beam

**A directional speaker that follows a person.** 84 ultrasonic transducers send sound in a narrow
beam, a camera in the middle of them finds the listener's face, and two motors keep the beam on
them. Music comes from a phone over Bluetooth.

**[Print files](stl/)** · [Circuit boards](boards/) · [Firmware](fw/) · [Simulation](sim/) ·
[Parts to buy](#parts) · [Ultrasound level](#ultrasound-level)

![The speaker on its desk stand](docs/images/beam-front.jpg)

![The speaker pulled apart](docs/images/exploded.jpg)

> **Not built yet (December 2026).** The parts are printed and the boards are ordered, but none
> of this has run on real hardware. The pictures are renders, except the photo of the printed parts,
> and the numbers below come from the design and the simulation, not from measurements.

| | |
|---|---|
| Sound | 84 × 40 kHz transducers (16 mm) in 4 zones, driven at 20 V |
| Beam | About 3° wide, roughly 1 to 15 kHz (−3 dB, simulated). Weak bass |
| Movement | Pan ±170°, tilt −95° to +65°, two GM3506 gimbal motors with magnetic angle sensors |
| Tracking | Luckfox Pico Max and an SC3336 camera: face detection and recognition at 640 × 480, with infrared light in the dark |
| Main board | RP2350 for audio, array and motors, ESP32 for Bluetooth and the setup page |
| Power | USB-C PD, 20 V, 45 W charger recommended |
| Size | Head 172 × 172 mm, desk stand 130 mm across |

## How it works

**Why it is directional.** Sound spreads out when its wave is longer than the speaker is wide. At
1 kHz a wave is 34 cm. At 40 kHz it is 8.6 mm, about 19 times smaller than this array, so it leaves
as a beam.

**How it becomes audible.** The music is carried in the strength of a 40 kHz tone. Ultrasound this
strong distorts a little as it travels through air, and that distortion contains the original music.
It builds up along the beam, so the air in front of the speaker acts as the loudspeaker. This is
called a parametric array.

**What the firmware corrects.** The audible sound follows the square of the signal's envelope, so
the firmware takes the square root first. The effect also gets 12 dB weaker for every octave down,
so it evens out the response above about 1 kHz and adds harmonics that suggest the missing bass.

```
 phone ─ Bluetooth ─► ESP32 ─ I2S ─► RP2350 ─► 8 half-bridge legs, 40 kHz ─► 84 transducers
                                       ▲  └──► pan and tilt motors ◄─ angle sensors
                                       │
 camera ─► Luckfox Pico ─ angle, distance
           (finds and recognises the face)
```

It follows one enrolled face and ignores everyone else. When it loses sight of them it stays where
it was pointing.

![The simulated beam: the 40 kHz carrier on the left, the audible sound on the right](sim/out/beam_pattern.png)

## Ultrasound level

Read this before building one. Loud airborne ultrasound can't be heard, so nothing warns you when
the level is high.

- The firmware caps the estimated level at the listener at **120 dB SPL**, 130 dB in boost, with
  a hard ceiling of 135 dB (`BEAM_US_*` in `fw/common/proto/beam_proto.h`).
- That is above the 110 dB this design first aimed for. At 110 dB the simulated sound is very quiet.
- The estimate has not been checked against a measurement. At full drive the model gives about
  140 dB at 2 m.

Check the exposure limits that apply where you live, measure the real level before anyone sits in
the beam, and lower the caps if in doubt. Dogs and cats can hear 40 kHz, so keep pets away.

## The parts

### Circuit boards

Five custom boards, KiCad 10. Each folder has the schematic, the layout, a STEP model and a BOM.
Below, each board in 3D and its copper layers. In the 3D pictures the RP2350, the USB-C ports, the
four large coils and the two small buttons on the main board are simplified shapes.

**[Array](boards/array/)**: The 84 transducers around the camera hole, and six infrared LEDs.

<img src="docs/images/boards/array-3d.jpg" width="49%" alt="Array board in 3D"> <img src="docs/images/boards/array-layout.png" width="49%" alt="Array board layout: front and back copper">

**[Main](boards/main/)**: RP2350, ESP32, drivers for the array and both motors, power supplies. 4 layers.

<img src="docs/images/boards/main-3d.jpg" width="49%" alt="Main board in 3D"> <img src="docs/images/boards/main-layout.png" width="49%" alt="Main board layout: front, ground, power and back copper">

**[Pan sensor (`yoke`)](boards/yoke/)**: Pan angle sensor and accelerometer, in the fork.

<img src="docs/images/boards/yoke-3d.jpg" width="49%" alt="Pan sensor board in 3D"> <img src="docs/images/boards/yoke-layout.png" width="49%" alt="Pan sensor board layout: front and back copper">

**[Tilt sensor (`tiltenc`)](boards/tiltenc/)**: Tilt angle sensor, at the tilt motor.

<img src="docs/images/boards/tiltenc-3d.jpg" width="49%" alt="Tilt sensor board in 3D"> <img src="docs/images/boards/tiltenc-layout.png" width="49%" alt="Tilt sensor board layout: front and back copper">

**[Power (`base`)](boards/base/)**: USB-C power input, three buttons and the status light.

<img src="docs/images/boards/base-3d.jpg" width="49%" alt="Power board in 3D"> <img src="docs/images/boards/base-layout.png" width="49%" alt="Power board layout: front and back copper">

### Printing

![The 3D printed parts](docs/images/printed-parts.jpg)

PLA on a smooth plate with a 0.4 mm nozzle. The files fit a Bambu A1 mini (180 × 180 mm) and need no
supports. About 430 g of white and 60 g of charcoal. `cad/` has the same parts as STEP files.

| File | Pieces | Colour |
|---|---|---|
| `head_shell`, `hub_left`, `hub_right` | 1 each | White |
| `yoke_arm_left`, `yoke_arm_right`, `yoke_hub`, `hub_lid`, `clock_collar`, `chamber_plug` | 1 each | White |
| `base_top`, `base_bottom`, `mount_desk_puck` | 1 each | White |
| `grille`, `camera_bracket`, `cup_cap`, `bayonet_male` | 1 each | Charcoal |
| `magnet_holder` | 2 | Charcoal |
| `button_cap` | 3 | Charcoal |
| `light_ring` | 1 | Translucent |

### Parts

- 2 iPower GM3506 gimbal motors, without encoders
- Luckfox Pico Max (RV1106G3), without soldered headers, and an SC3336 camera with its cable
- 2 diametrically magnetised magnets, 6 × 2.5 mm
- 6802-2RS ball bearing (15 × 24 × 5 mm)
- Flat cables with 1.0 mm pitch and contacts on the **same side**: 10-pin of about 550 mm, 20-pin of about 250 mm.
  The opposite-side type puts 20 V on logic pins
- 2 × 6 IDC ribbon (120 to 150 mm) and box header, 6-pin JST-SH cable wired pin 1 to pin 1, 2.4 GHz antenna with a U.FL plug
- Steel disc for the stand, 124 × 4 mm (`cad/steel_disc.dxf`)
- M3 heat-set inserts, and M2, M2.5 and M3 screws
- USB-C PD charger that offers 20 V

## Firmware

| Path | What |
|---|---|
| `fw/rp2350/` | Audio processing, the array drive, motor control and tracking. Pico SDK 2.1 or later |
| `fw/esp32/` | Bluetooth audio, the setup page and updates. ESP-IDF 5.2 or later |
| `fw/vision/` | The camera, face recognition and tracking on the Luckfox. The models aren't included, see [`models/`](fw/vision/models/README.md) |
| `fw/common/` | Code shared by the three: audio, motion, the link protocol and the pin map |
| `fw/host_test/` | Tests that run on a computer |

The RP2350 firmware builds. The ESP32 firmware hasn't been compiled since the last pin changes, and
only the vision app's tracker and aiming maths have been tested, on a computer without a camera.

The tests need CMake and Ninja:

```
sh fw/host_test/run_tests.sh
```

They compare the audio code with the simulation's output and cover the motion control, the link
protocol, the accelerometer driver and the tracker.

`sim/` holds the Python model of the sound path that set the filters and the drive.
See [sim/README.md](sim/README.md).

## Credits

Built by [Thanasis Sourlas](https://sourlas.com). The hardware was designed with
[Backplane](https://github.com/BackplaneWorks/Backplane) and [KiCad](https://www.kicad.org).

Released under the [MIT License](LICENSE): code, firmware, circuit boards and printed parts.
`fw/rp2350/pico_sdk_import.cmake` is from the Raspberry Pi Pico SDK and keeps its own license.
