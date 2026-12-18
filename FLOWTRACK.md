# flowtrack

Extension of Particle Tracker Edge v23 for material flow analysis on industrial
vehicles. On top of the standard `loc` events, the tracker sends one record per
second while the vehicle is active: vibration, tilt, rotation from the gyroscope,
the state of an optical sensor (load present or not), the strongest BLE beacon
and, outdoors, the GNSS fix.

## Changes to Tracker Edge

| File | Change |
|---|---|
| `src/flowtrack.h`, `src/flowtrack.cpp` | New module: sampling thread (IMU FIFO, optical sensor every 20 ms), BLE scan thread, per-second records, packets, outbox |
| `src/main.cpp` | Calls `flowtrack::Flowtrack::instance().init()` and `.loop()` |
| `src/tracker_location.cpp` | Fix: the first location publish after a restart no longer waits forever for a GNSS lock (indoors), which also blocked all later publishes |
| `lib/bmi160/src/*` | Gyroscope support; a continuous mode that keeps accelerometer and gyroscope in normal power mode at the same rate (50 Hz) and fills the FIFO |

The standard Tracker Edge behaviour (location publishes, configuration from the
console, motion and high-g triggers) is unchanged, except that the accelerometer
runs at 50 Hz instead of 100 Hz.

## IMU samples and the FIFO

IMU, GNSS receiver and Wi-Fi module share one SPI bus. While a location publish
scans Wi-Fi or reads GNSS, the sampling thread can be held up for up to about a
second. Up to version 2303 these samples were lost (2–30 instead of 50 per
second). Since 2304 the IMU writes every sample into its FIFO (1024 bytes, 13
bytes per sample: about 1.5 s at 50 Hz); the thread empties it every 20 ms and
puts each sample into the second it was taken in. Samples are lost only when
the thread is held up longer than the FIFO lasts; `is` in the header counts them.

The angle is integrated with the IMU sample period, measured against the system
clock over 60 s (the IMU clock may deviate by a few percent). The serial log
shows it as `imu period`.

With the accelerometer at 50 Hz, its filter passes up to about 20 Hz instead of
40 Hz, so `vib` reads somewhat lower than with 2303 when the vehicle shakes fast.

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
{"v":3,"t":1765360107,"s":107,"m":1,"b":87,"p":1,"gb":[12,-5,3],"sm":47,"lq":0,"lp":0,"ir":0,"bl":412,"is":0,
 "r":"0,1,0,3,-12,30,998,1,-2,0,,123456,-67,2;1,1,0,45,-12,30,998,1,-2,120,47,,,,4737689,854169,23,3;..."}
```

Record (format 3, since 2304): `dt,L,c,vib,ax,ay,az,rx,ry,rz,n,bid,brssi,bn[,lat,lon,v,acc]`
(14 fields, 18 with GNSS). `n` is the number of IMU samples in that second and
empty if complete (50). `bid,brssi,bn` are empty if no beacon was received in
that second.

Format 2 (2302–2303) has no `n`: `dt,L,c,vib,ax,ay,az,rx,ry,rz,bid,brssi,bn[,lat,lon,v,acc]`;
there only `sm` in the header tells the lowest sample count of the packet.

## Modes

Cloud function `ftmode` with argument `auto`, `always` or `off` (empty argument:
return the current mode). Each call costs one Data Operation.

- `auto` (default): send from 3 s before until 30 s after activity. Activity is
  vibration ≥ 20 mg, rotation ≥ 3° within one second, or a change of the
  optical sensor.
- `always`: send every second (about 3500 packets per day and tracker).
- `off`: send nothing extra.

The mode is kept in RAM only; after a restart it is `auto` again.

## BLE beacons

A separate thread scans continuously (100 % scan duty, passive) and accepts
Eddystone, iBeacon and Teltonika EYE packets; phones and other devices are
ignored. Each record carries the beacon with the strongest signal in that
second: the last 3 bytes of its BLE address (as printed by the EYE app, e.g.
`C0:FF:EE:12:34:56` → `123456`), its strongest RSSI and the number of packets.
`bl` in the header counts all beacon packets since boot; the serial log shows
beacon packets per minute.

- Teltonika EYE beacons advertise every 3 s by default. For one value per
  second, set the advertising interval to 1 s or less in the EYE app.
- Continuous scanning adds roughly 10–20 mW (estimate).
- Build with `FLOWTRACK_USE_BLE=0` to switch scanning off.

## Offline

Up to 20 packets are kept while there is no cloud connection and sent
afterwards, oldest first. Lost data shows up in `lq` and `lp`.

## Build and flash

Compile in the Particle cloud (no local toolchain needed):

```
particle compile tracker . --target 6.4.1 --saveTo flowtrack.bin
```

**Normal way: over the air.** The device must be online and part of the
product; it does not need an owner (unclaimed product device). Costs about
0.14 MB of cellular data per update, no Data Operations.

```
particle cloud flash <device-id> flowtrack.bin --product <product-id>
```

"Flash success!" only means the cloud accepted the firmware; the device then
downloads it (LED blinking magenta) and restarts. The console shows the new
version a minute later. The command also marks the device as development
device, so the product firmware does not replace it.

**USB** is needed for the first Device OS update of a new device and as a fallback
(see below).

### Version

The console shows the firmware version from `TRACKER_PRODUCT_VERSION` in
`src/tracker_config.h`: 2305 = Tracker Edge v23 + flowtrack revision 05.
Increase it with every release (2306, …). On a new Tracker Edge base, e.g. v24,
continue with 2401. Maximum 65535.

### Setting up a new tracker

Tested with a Tracker One from the factory (old Device OS, did not connect to
the cloud before the update).

1. **Console:** product → Devices → Add Devices → Add One Device, enter the
   serial number from the label. Then ⋯ → Mark as development device, and give
   it a name. Do this before switching it on.
2. **Wake up:** connect USB-C. The tracker leaves shipping mode.
3. **Device OS over USB** (see the next section for the container issue):
   ```
   particle update --target 6.4.1         # writes the normal-mode parts, then usually stops
   particle usb list                      # ", DFU" at the end = DFU mode
   particle usb dfu                       # only if not yet in DFU mode; a timeout error is normal
   particle update --target 6.4.1         # writes the DFU parts; "Unable to reconnect" at the end is fine
   ```
   `lsusb | grep 2b04` on the host should then show `2b04:c01a` (normal mode),
   and the LED should end in breathing cyan (connected; can take a few minutes).
4. **Application over the air:** `particle cloud flash …` as above.
5. **Check:** console shows the version; the serial log shows
   `[app.flowtrack] started, …, BLE on` and a status line every minute.
6. **Location settings:** development devices do not get the fleet
   configuration; set the location intervals on the device's Gateway settings
   tab.

Device OS over the air should also work (the cloud sends missing Device OS
parts when an application needs them), but it requires the device to connect
with its factory firmware first; not tested.

### Flashing over USB from a rootless container

A CLI command running in a rootless container does not see the device again
after it reconnects to USB in another mode (normal ↔ DFU). Commands then fail
with "Unable to reconnect" or a timeout, although the step itself often worked.
Run the steps one by one and check the mode in between:

```
particle usb list                      # ", DFU" at the end = DFU mode
particle usb dfu                       # to DFU mode; a timeout error is normal
particle update --target 6.4.1         # Device OS
particle flash --local flowtrack.bin   # application (only in DFU mode, see below)
particle usb reset                     # leave DFU mode if it stays there
```

- In DFU mode, `particle flash --local` cannot read the installed Device OS
  version and writes the application only. Update Device OS with
  `particle update --target 6.4.1` first.
- While the tracker runs flowtrack, `particle usb dfu` may time out without
  switching. Use flashing over the air for the application instead.
- On the host, `lsusb | grep 2b04` shows the mode: `2b04:c01a` normal,
  `2b04:d01a` DFU.

## Serial log

`particle serial monitor` shows a status line every minute
(`[app.flowtrack] seq … load … vib … samples … imu period … us lost …`) and every packet sent
(`cloud sent: …`).
