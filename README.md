# Raspberry Pi ESC Library

Drive up to eight ESCs from a Raspberry Pi with DShot or the analog PWM
protocols, through one C interface. The SoC's **Secondary Memory Interface
(SMI)** shapes the frames, so edges sit on a grid of a few nanoseconds and
every motor's frame starts at the same instant.

| Protocol | `esc_proto_set()` value | Needs |
|---|---|---|
| DShot150, 300, 600, 1200 | 0 = stop, 48-2047 | root |
| DShot, bidirectional (eRPM, EDT) | 0 = stop, 48-2047 | root, `/dev/dma_buffer`, a free DMA channel |
| PWM | 0 = stop, 1000000-2000000 ns | root, `/dev/dma_buffer`, a free DMA channel |
| OneShot125 | 0 = stop, 125000-250000 ns | root, `/dev/dma_buffer`, a free DMA channel |
| OneShot42 | 0 = stop, 41667-83333 ns | root, `/dev/dma_buffer`, a free DMA channel |
| MultiShot | 0 = stop, 5000-25000 ns | root, `/dev/dma_buffer`, a free DMA channel |

Analog stop is the shortest pulse. `/dev/dma_buffer` comes from the kernel
module of [pi-dma-buffer](https://github.com/jks0212/pi-dma-buffer).

## Quick start

```c
/* spin.c: four ESCs on DShot600. 3 s of stop to arm, 2 s at 5 %, stop.
 * Take the propellers off. */
#include <time.h>
#include "esc.h"

#define HZ 4000                                 /* frames a second */

static const int GPIO[] = { 17, 12, 23, 13 };   /* motors 0-3: any of GPIO 8-25 */

static void tick(struct timespec *t)            /* sleep until the next 1/HZ */
{
    t->tv_nsec += 1000000000L / HZ;
    if (t->tv_nsec >= 1000000000L) { t->tv_nsec -= 1000000000L; t->tv_sec++; }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, t, NULL);
}

int main(void)
{
    EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, GPIO, 4);
    if (!esc) return 1;                         /* init printed why */

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);

    for (int i = 0; i < 3 * HZ; i++) {          /* ESCs arm on a stream of stop frames */
        esc_proto_arm(esc);
        tick(&t);
    }

    esc_proto_set_all(esc, 150);                /* buffered: throttle 48-2047 */
    for (int i = 0; i < 2 * HZ; i++) {
        esc_proto_apply(esc);                   /* one frame per call: nothing repeats */
        tick(&t);                               /* by itself, so call every tick */
    }

    esc_proto_deinit(esc);                      /* 50 ms of stop, then the pins low */
    return 0;
}
```

```sh
gcc -O2 -Wall -o spin spin.c esc.c dshot.c dshot_telem.c analog.c smi_hw.c
sudo ./spin
```

No other library is linked in. A flight controller does the same from a
thread with its memory locked (`mlockall`) at real-time priority
(`SCHED_FIFO`).

## Requirements

- **Board**: BCM2835, BCM2836, BCM2837 or BCM2711 (Pi 1/Zero, 2, 3/Zero 2 W,
  4). Not the Pi 5: it has no SMI.
- **Root**, for `/dev/mem`.
- **`dtoverlay=smi` off**: with it the kernel driver owns the SMI, and init
  refuses.
- **Analog and bidirectional DShot**: `/dev/dma_buffer` at its default 1 MB
  (the library takes the last 64 KB, `0x0F0000`-`0x100000`, and leaves the
  rest to others) and a DMA channel nothing else drives (default 10).

| Tested on | |
|---|---|
| Pi 4 | pins on a scope; every protocol read back from the pins (DShot1200 is too fast to read); analog timing under memory load |
| Pi Zero 2 W | pins on a scope; BLHeli_S ESCs armed and spun on every protocol but DShot1200; Bluejay ESCs on DShot300 and DShot600, plain and bidirectional, with eRPM and EDT |

The Pi 1, 2 and 3 are untested.

## Files

| File | |
|---|---|
| `esc.c/h` | the interface (`esc_proto_*`), one for every protocol |
| `dshot.c/h` | DShot frames; the DMA chain of bidirectional DShot |
| `analog.c/h` | analog pulses, fed to the SMI by a DMA chain |
| `smi_hw.c/h` | registers, SMI clock, pins and DMA channel |
| `dshot_telem.c/h` | bidirectional DShot: inverted frames, reply decoding |
| `esc_test.c` | [bench tool](#bench-tool) |
| `dshot_telem_test.c` | host test of the reply decoder, no hardware |
| `examples/*.c` | [one short program](#examples) per protocol and DShot feature |

## API at a glance

```c
/* Settings: before init, all optional. The values here are the defaults. */
esc_proto_set_bidir(false);         /* DShot, true: eRPM (and EDT) replies */
esc_proto_set_wait_us(0);           /* bidirectional: µs to wait for the cycle before, not skip */
esc_proto_set_frame_period_ns(0);   /* analog: least time between frame starts, 0 = longest pulse */
esc_proto_set_over_range(0);        /* analog: 0.02 = pulses up to 2 % of the range past max (PWM 2020 us) */
esc_proto_set_sample_ns(0);         /* analog: pulse-width step to aim for, 0 = the protocol's */
esc_proto_set_dma_channel(0);       /* 0 = 10 */
esc_proto_set_dry_run(false);       /* true: the SMI runs, the pins are left alone */

static const int gpios[] = { 17, 12 };              /* motor 0 = GPIO 17, motor 1 = GPIO 12 */
EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, gpios, 2);    /* NULL on failure */

/* Buffer values; no frame yet. */
esc_proto_set(esc, 12, 300);        /* by GPIO number: motor 1 */
esc_proto_set_all(esc, 300);

/* Each sends one frame at most and returns 0 (sent), 1 (skipped: the frame
 * before is still going out), 2 (held back by keep_edt) or -1 (error). */
esc_proto_apply(esc);               /* the buffered values */
esc_proto_arm(esc);                 /* set every motor to 0 and send that */
esc_proto_stop(esc);                /* stop, keeping the buffered values */
esc_proto_command(esc, 0, 1);       /* DShot command 1-47 to motor 0 (-1 = all) */

EscTelemetry tl;
esc_proto_telemetry(esc, 0, &tl);   /* bidirectional, by motor index: tl.erpm ... */
EscProtoStats st;
esc_proto_stats(esc, &st);          /* st.sent, st.skipped, st.clamped, st.errors ... */

esc_proto_edt(esc, true);           /* bidirectional: EDT on in every ESC; sleeps */
esc_proto_keep_edt(esc, true);      /* or EDT kept on from the apply calls */

esc_proto_deinit(esc);              /* 50 ms of stop, then the pins low */
```

Lookups: `esc_proto_min_value()`, `max_value()`, `motor_count()`,
`current_value(esc, motor)`, `frame_ns()`, `cycle_ns()`, `step_ps()`,
`skipped()`, `is_digital()`, `is_bidir()`, `name(proto)`,
`from_name("dshot600")` and `dump()`. `esc.h` documents each.

### Rules

- **One frame per call; nothing repeats by itself.** Call `apply` at your
  control rate, idle or not: an ESC that stops getting frames stops its
  motor.
- **Too soon is skipped, not queued.** `apply` returns 1 while the frame
  before is still going out (analog: or began less than a
  [frame period](#frame-period) ago). The values stay buffered.
- **`esc_proto_set()` takes a GPIO number.** `command`, `telemetry` and
  `current_value` take the motor index, the order of `gpios[]`.
- **Out of range is clamped.** `set` and `set_all` take 0 or min..max; any
  other value goes in as the nearer end, returns 1 and counts in
  `stats.clamped`. DShot 1-47 are [commands](#dshot-commands).
- **Settings go before init.**
- **One context, one thread, one program.** DShot and analog share the one
  SMI. Init holds `/run/pi-smi.lock` until deinit or exit (a crash too);
  another program's init fails meanwhile and names the holder's PID.
- **Real-time safe**: `set`, `set_all`, `apply`, `arm`, `stop`, `command`,
  `keep_edt`, `telemetry` and `stats` make no syscalls. `init`, `deinit` and
  `edt` do, and `deinit` and `edt` sleep.

## Bidirectional DShot

```c
esc_proto_set_bidir(true);                          /* before init */
EscProtoCtx *esc = esc_proto_init(ESC_PROTO_DSHOT600, GPIO, 4);

/* every tick */
esc_proto_apply(esc);                               /* sends, and reads the replies to the frame before */

EscTelemetry tl;
esc_proto_telemetry(esc, 0, &tl);                   /* motor 0 */
if (tl.valid)
    printf("%u rpm\n", tl.erpm / 7);                /* eRPM / pole pairs (a 14-pole motor) */
```

- Every frame goes out inverted, and the ESC answers on the same wire about
  30 µs after it. An ESC with bidirectional DShot does this by itself when it
  sees inverted frames: no command turns it on.
- One cycle, from the send to the end of the reply window, takes about
  100 µs at DShot600 (`esc_proto_cycle_ns()`). A send sooner skips its frame,
  or waits up to `esc_proto_set_wait_us()`.
- ESCs answer reliably at DShot300 and DShot600; at DShot150 and DShot1200
  it depends on the firmware.
- `tl.age_frames` counts the frames since the last reply, `tl.replies`,
  `tl.missing` and `tl.bad` the answers.
- `esc_proto_take_replies(esc)` decodes the replies once the cycle is over,
  before the next send: the telemetry is that much newer, and the send does
  less. A reply not in yet is left for the send.

## DShot commands

```c
/* Motors stopped. An ESC takes most commands only after several in a row,
 * which Betaflight sends 1 ms apart. */
for (int i = 0; i < 10; i++) {
    esc_proto_command(esc, 0, 1);   /* command 1 (a beep) to motor 0, stop to the others */
    usleep(1000);
}
```

It returns like `apply`, and -1 for a bad argument or while the last frame
out had throttle in it: send stop first. What a command does is the
firmware's; in Bluejay and AM32:

| Command | Effect |
|---|---|
| 1-5 | beep |
| 7, 8 | spin direction normal, reversed |
| 9, 10 | 3D mode off, on: the motor spins both ways. Bluejay and AM32 call this "bidirectional"; it is not bidirectional DShot |
| 12 | save the settings |
| 13, 14 | [EDT](#extended-dshot-telemetry-edt) on, off |
| 20, 21 | spin direction as programmed, reversed (turtle mode) |

7-10, 20 and 21 change how the motor turns, and 12 saves such a change: send
them only on purpose.

## Extended DShot Telemetry (EDT)

With EDT on, some of the bidirectional replies carry temperature, voltage,
current, stress or status in place of eRPM. Two ways to turn it on:

```c
/* Once, from a thread that may sleep (up to about 110 ms): command 13 ten
 * times, 1 ms apart, then stop frames until every ESC has answered. */
int answered = esc_proto_edt(esc, true);

/* Or kept on by the real-time loop's own apply calls: no sleeping. */
esc_proto_keep_edt(esc, true);                      /* once, after init */
if (esc_proto_apply(esc) == 2) {
    /* command 13 is going out in place of your frame (about 10 ms in all) */
}
```

`esc_proto_edt()` wants the motors stopped and the ESCs armed on stop frames
(Betaflight streams them for 3 s first). ESCs drop EDT at power-off and at a
signal loss, and Bluejay also whenever its motor stops, so `keep_edt` sends
the same run of command 13, in place of stop frames, to an ESC once

- the frames asked for have been stop only for 1 s,
- the ESC has answered for 1 s with its motor stopped, and
- it has sent no EDT frame for 2 s.

A frame with throttle ends a run and goes out at once. An ESC that does not
answer gets another run 1, 2, 4 and 8 s later, then none until it has been
silent for 0.5 s (a power cycle). `stats.edt_runs` and `stats.edt_held` count
the runs and the frames held back. Turn keeping off before
`esc_proto_edt(esc, false)`, or the next run turns EDT back on.

The values in `EscTelemetry` are -1 until the ESC has sent one:

| Field | |
|---|---|
| `temperature_c` | °C |
| `voltage_cv` | 0.01 V (0.25 V steps) |
| `current_a` | A |
| `stress` | 0-255; Bluejay: its demag metric, 120 when running clean |
| `status` | bits `ESC_EDT_STATUS_ALERT` (0x80), `_WARNING` (0x40), `_ERROR` (0x20), and the highest stress (0x0F) |
| `status_alerts`, `status_warnings`, `status_errors` | status frames with that bit, since init |
| `debug1`, `debug2` | the firmware's own |
| `edt_age_frames` | frames since the last EDT frame: an ESC drops EDT without a word |

Which values come is the firmware's: Bluejay sends temperature, stress,
status and its debug values, AM32 temperature, voltage and current. In
Bluejay an alert is a demag, a warning a demag strong enough to cut the drive
until the next commutation (Bluejay calls it a desync, but the motor keeps
sync), and an error a stall. Alerts and warnings are common under load.

## Analog protocols

```c
EscProtoCtx *esc = esc_proto_init(ESC_PROTO_ONESHOT125, GPIO, 4);
esc_proto_set_all(esc, 187500);     /* the pulse width in ns: 125000-250000 */
esc_proto_apply(esc);
```

| | Pulse | Default step | Steps | Fastest (default period) |
|---|---|---|---|---|
| PWM | 1000-2000 µs | 250 ns | 4000 | 500 Hz |
| OneShot125 | 125-250 µs | 64 ns | 1953 | 4 kHz |
| OneShot42 | 41.7-83.3 µs | 20 ns | 2083 | 12 kHz |
| MultiShot | 5-25 µs | 20 ns | 1000 | 40 kHz |

A width is a whole number of SMI samples, and a sample a whole number of
PLLD clocks, so the step can land slightly off (Pi 4 PWM: 250.667 ns, 3989
steps). `esc_proto_set_sample_ns()` aims for another, `esc_proto_step_ps()`
gives what init got, and init prints it:

```
esc: OneShot125 125000-250000 ns in 64.000 ns steps (1953 steps), frames 250.00 us apart or more
```

The highest pin sets the SMI width, and a FIFO word is never shorter than
80 ns (what the DMA kept up with under memory load), so higher pins get
coarser steps:

| Highest pin | Finest step | OneShot42 | MultiShot |
|---|---|---|---|
| GPIO 8-15 | 20 ns | 2083 steps | 1000 steps |
| GPIO 16-23 | 40 ns | 1042 steps | 500 steps |
| GPIO 24-25 | 80 ns | 521 steps | 250 steps |

### Frame period

Frames start at least a frame period apart. An `apply` sooner returns 1 and
the line stays low. The default is the longest pulse, so frames never come
faster than the table above. An ESC that wants a slower rate or a longer low
gets a longer period:

```c
esc_proto_set_frame_period_ns(19900000);    /* before init */
EscProtoCtx *esc = esc_proto_init(ESC_PROTO_PWM, GPIO, 4);
/* A 1 kHz loop calls apply on every pass: one in 20 sends (50 Hz), the rest return 1. */
```

The period counts from a frame's start, a few µs after its `apply`, so set it
below the spacing you want by the loop's worst lateness plus about 5 µs: at
20 ms exactly, the loop above would send on every 21st pass. On a Pi 4 core
of its own with `SCHED_FIFO`, 25 µs under was enough at 2 kHz and 50 µs at
400 Hz.

Betaflight's limits, for ESCs that need a low time at the longest pulse:

| | Period | Low at the longest pulse |
|---|---|---|
| PWM | 2083333 ns (480 Hz) | 83 µs |
| OneShot125 | 500000 ns | 250 µs |
| OneShot42 | 100000 ns | 16.7 µs |
| MultiShot | 31250 ns | 6.25 µs |

At the default period, frames at the longest pulse sent back to back leave
3.2 to 4.2 µs low (Pi 4, on a scope).

## DShot timing

7 SMI samples per bit (T0H 28.6 %, T1H 71.4 %), or 3 when the highest pin is
GPIO 24 or 25. A frame of 16 bits lasts about 107 µs at DShot150, 53 µs at
DShot300, 27 µs at DShot600 and 13 µs at DShot1200. The SMI clock rounds the
bit slightly; init prints the exact length, and `esc_proto_frame_ns()`
returns it:

```
dshot: init OK  DShot600  7 samples/bit  width 16 (2/word)
  sample 237.333 ns  bit 1661 ns (T0H 475, T1H 1187)  frame 26581 ns  (PLLD 750 MHz / 2, setup 22 strobe 45 hold 22)
```

## Examples

`examples/` has one short program per protocol and per DShot feature. Each
drives four motors on GPIO 17, 12, 23 and 13 and arms the ESCs on 3 s of
stop; where the motors turn, they run at 5 % for a few seconds. Take the
propellers off.

| File | What it shows |
|---|---|
| `pwm.c` | PWM: 1000-2000 µs, 400 frames a second |
| `pwm_50hz.c` | 50 Hz PWM from a 1 kHz loop: `esc_proto_set_frame_period_ns()` |
| `oneshot125.c` | OneShot125: 125-250 µs, 2000 frames a second |
| `oneshot42.c` | OneShot42: 41.7-83.3 µs, 4000 frames a second |
| `multishot.c` | MultiShot: 5-25 µs, 4000 frames a second |
| `dshot150.c` | DShot150: throttle 48-2047, 2000 frames a second |
| `dshot300.c` | DShot300: throttle 48-2047, 4000 frames a second |
| `dshot600.c` | DShot600: throttle 48-2047, 4000 frames a second |
| `dshot1200.c` | DShot1200: throttle 48-2047, 4000 frames a second |
| `dshot_bidir.c` | bidirectional DShot: each motor's rpm |
| `dshot_command.c` | DShot commands: the motors beep one after another, to tell which is which |
| `dshot_edt.c` | EDT turned on once (`esc_proto_edt()`) |
| `dshot_keep_edt.c` | EDT kept on from a control loop (`esc_proto_keep_edt()`) |

```sh
make examples
sudo ./examples/bin/dshot600
```

## Bench tool

```sh
make
sudo ./esc_test -p all -y 12 13             # dry run, every protocol: pins untouched, safe on any board
sudo ./esc_test -p all -l 12 13             # nothing on GPIO 12/13: every protocol read back from the pins
sudo ./esc_test -p all -k 12 13             # analog pulses timed on the SMI itself, pins untouched
sudo ./esc_test -p oneshot125 -t 150 12     # ESC on GPIO 12, propellers off: 150 µs after 3 s of stop
sudo ./esc_test -p dshot600 -b -e 12        # ESC on GPIO 12: eRPM and EDT once a second
sudo ./esc_test -p dshot600 -b -E 12        # the same, EDT kept on from the apply calls
```

`-l` on a Pi 4:

```
==== summary ====
  DShot150    PASS  loopback
  DShot300    PASS  loopback
  DShot600    PASS  loopback
  DShot1200   -     loopback (reads too slow for this speed)
  PWM         PASS  loopback
  OneShot125  PASS  loopback
  OneShot42   PASS  loopback
  MultiShot   PASS  loopback
```

A pin read takes about 190 ns, too slow for DShot1200's 240 ns shortest high
or low. The analog widths read back within 0.25 µs.

| Option | Meaning | Default |
|---|---|---|
| `-p <protocol\|all>` | `dshot150` ... `dshot1200`, `pwm`, `oneshot125`, `oneshot42`, `multishot`, or all in turn | `dshot300` |
| `-r <hz>` | frames a second | DShot 4000, PWM 400, OneShot125 2000, OneShot42 8000, MultiShot 16000 |
| `-t <value>` | after arming: DShot 0 or 48-2047, analog a width in µs | 0 |
| `-a <sec>` | stop time before `-t` | 3 |
| `-d <sec>` | run time | until Ctrl-C (`-p all`: 2 s each) |
| `-y` | dry run: the SMI runs, the pins are not switched | off |
| `-s <ns>` | analog step to aim for | per protocol |
| `-c <ch>` | DMA channel | 10 |
| `-b` | bidirectional DShot: eRPM and answer rate once a second | off |
| `-e` | with `-b`: EDT on after the stop time, its values once a second | off |
| `-E` | with `-b`: EDT kept on from the apply calls, its values once a second | off |
| `-w <us>` | with `-b`: wait for the cycle before rather than skip | 0 |
| `-l` | loopback check, then exit | off |
| `-k` | analog timing check, then exit (implies `-y`) | off |
| `-n <frames>` | frames for `-k` | 2000 |

`-p all` takes no `-b`, `-t` or `-r`; `-l` no `-b` or `-y`; `-k` only an
analog protocol or `all`.

| Exit status | |
|---|---|
| 0 | every check passed |
| 1 | bad option, or init failed |
| 2 | a check failed (with `-p all`, an init too) |

`-k` sends random widths over the whole range and times each frame on the
SMI's ACTIVE flag. With two other cores writing memory flat out
(`dd if=/dev/zero of=/dev/null`), no frame it could time (a quarter to a half
of them) came out more than 1 µs long: 264 000 frames on a Pi 4, 744 000 on a
Zero 2 W.

### NO_DRIVE

```sh
make NO_DRIVE=1             # the bench tool
make NO_DRIVE=1 examples    # the examples
```

For a board whose SMI pins drive motors: every program built this way runs
dry (the SMI runs, the pins are not switched), and the bench tool has no
`-l`. A build with other flags than the last builds every program again.

## How it works

**Why SMI.** DMA writing the GPIO set and clear registers places edges on a
1 µs grid. The SMI is a parallel bus master that shifts FIFO words onto its
data lines SD0-SD17 (GPIO 8-25, ALT1) at a rate set by its own clock, in
steps of a few nanoseconds. Each motor gets one data line, so a run of bus
words is every motor's waveform at once.

**DShot.** The whole frame goes into the FIFO before `START`, so nothing has
to keep up with the bus and no other traffic can stretch a sample.
Bidirectional DShot adds a DMA chain that turns the pins around for the
reply window.

**Analog.** Every pin goes high at sample 0 and falls after its own width;
the frame ends one FIFO word after the longest pulse, so the lines rest low.
That is a few runs of identical words, at most two per pin and one more. The
CPU puts the first words (up to 60) into the FIFO; a DMA chain then writes
`START` and feeds each run from a 16-byte block, paced by the SMI's DMA
request. A FIFO the DMA lets run dry only holds the pins where they are, so a
pulse can come out longer but never shorter; `-k` measures by how much. The
frame period is kept on the CPU: a send compares the clock with the one read
right after the frame before started.

**Checks at init.** The pins go to the SMI only once every check passes:

- the SoC is a BCM2835/2836/2837/2711, and neither the kernel driver nor
  another program has the SMI: one holding `/run/pi-smi.lock`, or one
  without the lock whose transfers are seen running within 50 ms;
- no other GPIO 0-27 is in ALT1, where the frames would reach it;
- analog and bidirectional DShot: the DMA channel is idle (and 1-10 on a
  BCM2711, whose 11-14 are DMA4 engines), and the DMA buffer lies below 1 GB;
- the SMI clock starts and takes the settings;
- the FIFO depth is measured, and words loaded without `START` stay in it;
- a self-test frame (analog: fed by the DMA) ends in the time the clock
  gives.

**Pins.** Until then, and after deinit, the pins are plain outputs driven
low. Bidirectional DShot pulls them up while it runs, and deinit puts back
the pulls they had; the chips before the BCM2711 cannot read pulls, so there
it puts back their power-on pulls.
