# flowtrack

Extension of Particle Tracker Edge v23 for material flow analysis on industrial
vehicles. On top of the standard `loc` events, the tracker sends one record per
second while the vehicle is active: vibration, tilt, rotation from the gyroscope,
the state of an optical sensor (load present or not) and, outdoors, the GNSS fix.

## Changes to Tracker Edge

| File | Change |
|---|---|
| `src/flowtrack.h`, `src/flowtrack.cpp` | New module: sampling thread (50 Hz), per-second records, packets, outbox |
| `src/main.cpp` | Calls `flowtrack::Flowtrack::instance().init()` and `.loop()` |
| `lib/bmi160/src/*` | Gyroscope support and a continuous mode that keeps accelerometer and gyroscope in normal power mode |

The standard Tracker Edge behaviour (location publishes, configuration from the
console, motion and high-g triggers) is unchanged.

## Hardware

| M8 pin | Signal | Use |
|---|---|---|
| 2 | VIN | 6–30 V supply |
| 3 | D3 | AO038 OUT1 (light switching) through voltage divider |
| 4 | D9 | AO038 OUT2 (dark switching) through voltage divider, optional |
| 8 | GND | |

Pins 3–5 pass through an analog switch that needs IO/CAN power; flowtrack
switches it on at start. Without OUT2, build with `FLOWTRACK_USE_OUT2=0`
(see `src/flowtrack.h`).

## Event `loc-data`

One event of at most 1000 bytes (one Data Operation) holds up to about 25
seconds. The name starts with `loc`, so a webhook that triggers on the prefix
`loc` receives it as well. Field description: header comment in
`src/flowtrack.h`. Example:

```
{"v":1,"t":1765360107,"s":107,"m":1,"b":87,"p":1,"gb":[12,-5,3],"sm":50,"lq":0,"lp":0,"ir":0,
 "r":"0,1,0,3,-12,30,998,1,-2,0;1,1,0,45,-12,30,998,1,-2,120,4737689,854169,23,3;..."}
```

Record: `dt,L,c,vib,ax,ay,az,rx,ry,rz[,lat,lon,v,acc]`

## Modes

Cloud function `ftmode` with argument `auto`, `always` or `off` (empty argument:
return the current mode). Each call costs one Data Operation.

- `auto` (default): send from 3 s before until 30 s after activity. Activity is
  vibration ≥ 20 mg, rotation ≥ 3° within one second, or a change of the
  optical sensor.
- `always`: send every second (about 3500 packets per day and tracker).
- `off`: send nothing extra.

The mode is kept in RAM only; after a restart it is `auto` again.

## Offline

Up to 20 packets are kept while there is no cloud connection and sent
afterwards, oldest first. Lost data shows up in `lq` and `lp`.

## Build and flash

```
particle compile tracker . --target 6.4.1 --saveTo flowtrack.bin
particle flash --local flowtrack.bin      # USB
particle flash <device> flowtrack.bin     # over the air
```

Mark the device as development device in the console, otherwise the product
firmware replaces it.

## Serial log

`particle serial monitor` shows a status line every minute
(`[app.flowtrack] seq … load … vib … samples …`) and every packet sent
(`cloud sent: …`).
