# Actuator Console — servos and pyros from one window

A bench tool: every actuator on the Master's PCA9685 (TVC X/Y, thrust clamp,
aerocover latch, four fins) and the three pyro channels on the Navigation MCU,
driven from a Python GUI over USB. Styled with the VoltinoLabs design system.

![Actuator Console](screenshot.png)

| part | runs on | file |
|---|---|---|
| servo + USB bridge | Master — Raspberry Pi Pico 2 W | `Actuator_Console.ino` |
| pyro companion | Navigation — Seeed XIAO RP2350 | `../Pyro_Companion/Pyro_Companion.ino` |
| GUI | laptop, Python 3.10+ | `gui/actuator_gui.py` |

Both sketches need **Adafruit_NeoPixel**; nothing else. Like the bench tests, they
replace the flight firmware and are flashed back over afterwards.

### Install, run, update (Windows `cmd`)

```bat
:: install (once)
git clone https://github.com/Tomasraketak/Daidalos_Landing_Rocket_Code.git
cd Daidalos_Landing_Rocket_Code\Ariadna_V2\Examples\Actuator_Console\gui
python -m pip install -r requirements.txt

:: run
python actuator_gui.py
python actuator_gui.py --demo

:: update (from inside the gui folder)
git pull
python -m pip install -r requirements.txt
```

`--demo` runs against a simulated board, no hardware needed. The servo map is saved
to `Documents/Daidalos/actuator_config.json` (or `$DAIDALOS_DATA`) — outside the code
folder, so an update can never take it with it. An `actuator_config.json` from an older
version (in `gui/`, or in a `Daidalos code (stara kopie …)` folder left by the Windows
setup) is copied there automatically on the first start. On macOS / Linux the commands are the same, with `/` in the path and
`python3` instead of `python`.

## What is on the screen

| card | controls |
|---|---|
| **Přehlídka serv** | TEST only: every flight servo eases from end to end (fins ±`fin.max_deg`, flaps open–closed, cover and legs optional), the nozzle circles at 4°; period 3–10 s |
| **TVC X / Y** | 2-D pad (drag, double-click = centre, arrow keys), a slider and direct µs entry per axis, centre, cross and circle test patterns |
| **Křidélka** | four sliders with direct entry and centre; *Společně* moves all four by the same share of their travel; a motion test (centre → +50 % → −50 % → centre) |
| **Clamp** | slider, direct entry, *closed / centre / open*, a slow motion test; a switch between the new flaps and the original geared ones (bench only), with end points you can store from the slider |
| **Aerokryt** | *Zajistit* / *Odjistit* drive the two stored positions; the fine slider plus *uložit jako zajištěno / odjištěno* store the current position as either |
| **Pyro kanály** | continuity (ADC counts and threshold), fired flag, pulse length, *Aktivovat* with a confirmation, *hold-to-fire* buttons, *Deaktivovat* (also **Esc**) |
| **Nastavení** | per servo: PCA9685 channel, min / centre / max µs, reverse, µs per degree, and the two aerocover positions; saved to `Documents/Daidalos/actuator_config.json` (**Ctrl+S**) |
| **Záznam** | everything the board says except telemetry, and a line to type raw commands |

Every servo widget also shows **what the board is actually putting out**
(`deska: 1560 µs`, `· spí` when idled off, `vyp.`), taken from the telemetry, not
from the GUI's own idea.

The top bar shows, next to the board status, the **current draw** from the ACS712
(mean over the last 100 ms) and the **peak over the last 10 s**, and has the
**uspat po … ms** setting (below).

## Safety

**Servos.** The board starts with every channel **off** (no pulse), so nothing moves
at power-up or when the GUI connects; a servo starts when you move it or press
*Vše na střed*. The GUI sends each servo's min/max to the board (`LIM`) and the
**board** clamps every pulse to that window, itself inside 500–2500 µs, so a GUI bug
cannot drive a linkage into its end stop. Two servos mapped to one channel are
flagged in red, and the board gets the intersection of their windows. The defaults
are: TVC 900–2100 µs, but the pad, sliders and `LIM` are further limited to the
**real nozzle travel** (`gui/tvc_geom.py`, mirror of `dg_tvc_limit()` and the
linkages: Y −5.25…+4.5°, X about ±7.75° and narrower at high Y, around the centre
pulse at the set µs/°); clamp 1150–1900 µs
(`CLAMP_US_CLOSED` / `CLAMP_US_OPEN`), fins 1200–1800 µs, aerocover 1000–2000 µs with
1200 / 1800 µs as locked / unlocked. **Measure your linkages and set the real limits
before the first move.** If the GUI goes away, servos hold their last pulse (until
the idle-off below stops it).

**Idle off.** A servo whose commanded position has not changed for 500 ms
(*uspat po … ms* in the top bar, saved in the config, 0 = never) gets its pulse
stopped, so it does not buzz or draw holding current. Only that channel stops;
the next move turns it back on. A servo under load will be pushed back while
it sleeps, so set 0 when something has to be held.

**Wide-range servos.** Pulses go up to **3500 µs** (min/max in the table accept
500–3500). A pulse cannot be longer than the PWM period, so the board keeps it at
least 200 µs shorter: at 50 Hz the full 3500 µs is available, at 333/339 Hz the
limit is about 2800/2750 µs and the GUI says which servos it cuts.

PWM is 50 Hz by default (any servo). 333 / 339 Hz is for digital servos only and is
global to all sixteen channels.

**Pyros.** The pyro outputs and continuity inputs are on the Navigation MCU; the
Master forwards commands to it over UART1 with two console-only packet types
(`common/actcon_pyro.h`, framed like every Ariadna packet). The rules, enforced on the
Navigation MCU and tested on a workstation (`cd ../../../test && make actcon`):

- outputs LOW at power-up and whenever not firing;
- FIRE is refused unless ARMED; ARMED expires by itself after **60 s**;
- the Master's heartbeat lost for **0.5 s** → disarmed, a pulse in progress is cut;
- one channel at a time, pulse 20–1000 ms; **every pulse ends disarmed**;
- each command is sent three times with one sequence number, so one click is at
  most one pulse.

On top of that the Master refuses ARM / FIRE while the **RBF pin is in** or the
Navigation MCU is silent, and disarms when the GUI has been silent for 1.5 s. The GUI
asks for confirmation before arming and fires only after the button is **held for
1.2 s**. While armed the Master chirps the buzzer once a second and both boards' LEDs
flash amber.

> Bench this with LEDs or resistors on the pyro outputs first. With an igniter or a
> motor connected, follow the static-fire procedure: people clear, motor restrained,
> line of sight from the laptop. Set `CONT_ACTIVE_HIGH` / `CONT_THRESHOLD` in
> `Pyro_Companion.ino` from your own harness (the Navigation bench test prints the
> counts), exactly as for the flight firmware.

## LEDs

| Master (SK6812) | Navigation (on-board) | meaning |
|---|---|---|
| blue blink | blue blink | no GUI / no Master heartbeat |
| dim green | dim green | connected, pyros safe |
| red/blue alternating | — | PCA9685 not answering |
| amber flashing + buzzer chirp | amber flashing | pyros ARMED |
| red | red | a pyro channel is firing |

## Serial protocol (Master USB, 115200, one command per line)

| command | effect |
|---|---|
| `HELLO` | → `I ACTCON 1 16` |
| `PWM <hz>` | PCA9685 frequency, 40–400 |
| `LIM <ch> <min> <max>` | pulse window of channel 0–15, µs |
| `SET <ch> <us>` | pulse, clamped to the window (no reply, the GUI streams these) |
| `OFF <ch>` / `OFF ALL` | no pulse |
| `IDLE <ms>` | idle-off time, 0 = never (default 500) |
| `ARM` / `DISARM` | pyro arming on the Navigation MCU |
| `FIRE <ch> <ms>` | pyro channel 1–3 |
| `HB` | heartbeat (any line counts) |
| `STATUS` | telemetry now |

Every 100 ms the board prints `T {json}` with `pca`, `hz`, `rbf`, `vbat`, `i` and
`imax` (A), `idle`, `maxus`, `on` (bitmask of channels actually pulsing), `us[16]`,
`nav`, `arm`, `arm_left`, `cont[3]`, `thr`, `cmask`, `fired`, `firing`, `rej`.
Replies are `OK …` / `ERR …`; log lines start with `#`. Any serial terminal works
too, so the GUI is optional.
