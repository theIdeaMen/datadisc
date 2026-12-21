# datadisc
 DataDisc v2 Based on Zephyr OS and running on nRF5340

![DataDisc v2](/hardware/3d_view.jpg)

## Building the firmware

The firmware builds with [nRF Connect SDK](https://www.nordicsemi.com/Products/Development-software/nRF-Connect-SDK)
**v3.4.3** (Zephyr 4.4). Install the SDK and its toolchain with nRF Connect for
VS Code, or with `nrfutil sdk-manager install v3.4.3`.

The board is `datadisc_nrf5340` (in `boards/datadisc/`). Build for the
application core; sysbuild builds the other images with it: MCUboot, the
network core bootloader (b0n) and the Bluetooth controller (`ipc_radio`).
From a shell with the toolchain set up (for example `nrfutil sdk-manager
toolchain launch --ncs-version v3.4.3 --shell`), in this folder:

```bash
export ZEPHYR_BASE=<ncs>/zephyr
west build -b datadisc_nrf5340/nrf5340/cpuapp -d build . -- -DBOARD_ROOT=$PWD
```

On Windows, run it from the drive the project is on (west fails on paths
across drives), and pass the board root with forward slashes, for example
`-DBOARD_ROOT=D:/Projects/datadisc`.

Files in `build/`:

| File | What it is |
| --- | --- |
| `merged_datadisc_nrf5340_nrf5340_cpuapp.hex` | Application core: MCUboot and the signed app |
| `merged_datadisc_nrf5340_nrf5340_cpunet.hex` | Network core: b0n, its key data and the Bluetooth controller |
| `datadisc/zephyr/zephyr.signed.bin` | App update, for USB or Bluetooth |
| `dfu_application.zip` | The app update as a package, for the nRF Connect Device Manager app |

The network core (Bluetooth controller) is updated with a programmer only:
see "Flashing with a programmer". The SDK also builds
`signed_by_mcuboot_and_b0_ipc_radio.bin`, a network core update file: don't
send it over USB or Bluetooth. MCUboot only recognises a network core update
when the network core has its own update slot, which this layout doesn't
have. It refuses the file as an app: sent over USB, MCUboot waits in the
updater for an app; sent over Bluetooth, it erases the file and keeps the
current app.

Flash memory layout (set in the board devicetree, the same as in firmware
built with NCS v2.1.0): MCUboot `0x0`–`0x14000`, the app `0x14000`–`0x88000`,
the update slot `0x88000`–`0xFC000`, and the Bluetooth settings (bonds and
the pairing passkey) `0xFC000`–`0xFE000`. The 4 MB external flash holds the
USB drive.

### Flashing with a programmer

Close VS Code (nRF Connect holds the J-Link) and flash both cores. To keep the
pairing passkey and bonds, erase only up to `0xFC000` on the application core
instead of erasing the whole chip:

```bash
nrfjprog --coprocessor CP_APPLICATION --erasepage 0x0-0xFC000
nrfjprog --coprocessor CP_APPLICATION --program build/merged_datadisc_nrf5340_nrf5340_cpuapp.hex --verify
nrfjprog --coprocessor CP_NETWORK --program build/merged_datadisc_nrf5340_nrf5340_cpunet.hex --chiperase --verify
nrfjprog --reset
```

A DataDisc running firmware built with NCS v2.1.0 needs this once: the
bootloaders and the link between the cores changed, so update both cores
with a programmer rather than over USB or Bluetooth.

## Reading log files

DataDisc saves each logging session to `latest.ddl` on its USB drive, and the
previous one to `oldest.ddl`. To turn one into a CSV (Python 3.9+, no extra
packages needed):

```bash
python3 tools/ddl_decode.py latest.ddl -o latest.csv
```

- `--split` writes one CSV per sensor (`latest_accel_alpha.csv`, ...).
- `--summary` prints sample counts, duration and rates instead.
- `--calibration cal.json` corrects the accelerometers and magnetometer (see
  below).

Accelerometers are in m/s², the magnetometer in µT, and the CH201 range in mm.

### Calibrating the sensors

Each board's accelerometers are off by a few percent, and the magnetometer
picks up fields from the board itself. To calibrate, record one log:

1. Copy any logs you want to keep off the drive, then delete `latest.ddl`
   and `oldest.ddl`. The log chip holds 4 MB, and the previous log stays on
   it as `oldest.ddl`, leaving the new log only what's left. A calibration
   takes about 3 MB (2 minutes); if the drive fills, the log stops early.
2. Double-tap to start logging.
3. Hold the disc still for 3–5 s in each of at least 7 orientations: face up,
   face down, on its edge four ways (a quarter turn between each, so every
   part of the rim takes a turn at the bottom), and one or two tilted. Holding
   it by hand is fine; keep its angle steady. Move it between holds. Don't
   stay still for more than about 7 s, or the log ends. If gravity never
   pointed both ways along an axis, the tool fits only the biases and warns.
4. Away from metal, slowly turn it through every direction for 20–30 s.
5. Put it down and let the log end.
6. Copy `latest.ddl` off the drive, then delete it. Otherwise it becomes
   `oldest.ddl` and leaves the next log only about 1 MB (about 40 s).

Then:

```bash
python3 tools/ddl_calibrate.py latest.ddl -o datadisc-cal.json
python3 tools/ddl_decode.py throw.ddl --calibration datadisc-cal.json -o throw.csv
```

The calibration file also holds the rotations from accel beta's and the
magnetometer's axes to accel alpha's, and the local field inclination.

The file format is documented at the top of `tools/ddl_decode.py`. Run the
decoder's tests with `python3 -m unittest discover tools`.

## Bluetooth pairing

Firmware updates over Bluetooth only work from a phone that has paired with
the DataDisc. Each DataDisc makes its own random 6-digit passkey on first boot
and puts it in `PAIRING.TXT` on its USB drive, so you need the device and a
USB cable to pair. When your phone asks for a PIN or passkey, enter that
number. The battery level can still be read without pairing.

The passkey stays the same across reboots and is rewritten to `PAIRING.TXT`
on every boot and after an erase. The DataDisc remembers its two most recent
phones; pairing a third replaces the oldest.

A paired Windows PC reconnects to the DataDisc by itself (to show its battery
level). While it is connected, the DataDisc doesn't advertise, so other
devices can't find it: remove the DataDisc in Windows' Bluetooth settings when
you no longer need it there.

### Firmware update over Bluetooth

Use the nRF Connect Device Manager app with `dfu_application.zip`, or a PC
tool such as [smpmgr](https://github.com/intercreate/smpmgr) with
`zephyr.signed.bin`:

```bash
smpmgr --ble <DataDisc address> upgrade build/datadisc/zephyr/zephyr.signed.bin
```

The new app goes into the update slot; after the reset MCUboot swaps it in
and the app confirms itself once it starts. If it never gets that far,
MCUboot goes back to the old one at the next reset.

Updates are refused while the DataDisc is logging, while it is still closing
the last log, and while the storage is being erased: image uploads (every
chunk), marking an image for test or confirming it, image erases and resets
all get rc 10 (busy). Retry once the log has ended. Reading the image list
and the other read-only commands still work. A log can start in the middle of
an upload; the next chunk then gets rc 10 and the log is recorded normally.
Running the upload again after the log restarts it (a client that carries on
from the offset it stopped at resumes instead); the partial image in the update
slot is harmless until then.

### Downloading logs over Bluetooth

A paired phone or PC can download `latest.ddl` and `oldest.ddl` with
mcumgr's file system commands, over the same Bluetooth service as firmware
updates. The DUI web app does this. From a PC:

```bash
smpmgr --ble <DataDisc address> file download /NAND:/latest.ddl latest.ddl
```

Bluetooth access is read-only and limited to those two files
(`src/log_download.c`):

| Request | Answer |
| --- | --- |
| Download `/NAND:/latest.ddl` or `/NAND:/oldest.ddl` | The file, 2 KB per request; the first answer also has its length |
| A log file that doesn't exist yet | Not found: `{"err": {"group": 8, "rc": 3}}` (fs group error 3); SMP v1 clients get rc 5 |
| Any other file, such as `PAIRING.TXT` | rc 11 (access denied) |
| Upload, or any other change to the files | rc 11 (access denied) |
| Anything, while a log is being written or the storage erased | rc 10 (busy) |

Clients using SMP v2, such as smpmgr, get the fs group's own error for a missing
file; mcumgr only turns it into rc 5 for the older SMP v1. The other answers are
plain rc values in both versions.

A download that gets rc 10 partway through must start again at offset 0: the
log that started has replaced the file. Requests can keep getting rc 10 for up to
1.5 s after the log closes, until the old file is closed.

## Firmware signing key

MCUboot only installs firmware signed with your key, for both the app core and
the network core. Without one, the build warns and uses the SDK's public
default keys, which anyone could use to sign firmware your DataDisc accepts.

Create a key once (ECDSA P-256), using `imgtool` from the SDK:

```bash
python3 <ncs>/bootloader/mcuboot/scripts/imgtool.py keygen -t ecdsa-p256 -k keys/datadisc-signing.pem
```

The build uses `keys/datadisc-signing.pem` automatically, or the file named by
the `DATADISC_SIGNING_KEY` environment variable (or `-DDATADISC_SIGNING_KEY=`
on the `west build` command line). `sysbuild/CMakeLists.txt` passes it to
MCUboot and to the network core bootloader. `keys/` and `*.pem` are
git-ignored: **never commit the key, and keep a backup**. If you lose it you
can no longer update DataDiscs over Bluetooth, only by reflashing them with a
programmer.

Devices only learn the key when their bootloaders are flashed, so after
creating or changing the key, flash both merged hex files once with a
programmer (see "Flashing with a programmer"). After that, updates over
Bluetooth must be signed with the same key.

## Firmware update over USB

MCUboot appears as a USB firmware-update device ("DataDisc Updater",
`2fe3:0101`) for 5 seconds after every reset, then starts the app. When you
plug USB into an idle DataDisc, the app reboots so that window opens; while
logging it doesn't, so plug in again after the log ends. The log drive appears
about 5 seconds later than before.

Updates must be signed with your key (see above), so this needs a board whose
bootloader was flashed with this setup at least once, using a programmer.

1. Install [dfu-util](https://dfu-util.sourceforge.net/). On Windows, the
   updater also needs the WinUSB driver once: in
   [Zadig](https://zadig.akeo.ie/), choose *Device → Create New Device*, enter
   USB ID `2FE3` `0101`, select *WinUSB* and click *Install Driver*. (The
   log drive uses `2FE3` `0100`: leave its driver alone.)
2. Start the update, then plug in the DataDisc. `-w` waits for it to appear
   (use `-w`: the Windows build of dfu-util 0.11 rejects `--wait` before `-d`).
   `-E 1` reopens the updater 1 second after it switches to update mode,
   instead of the default 5 seconds, which is too late for MCUboot's window:

   ```bash
   dfu-util -w -E 1 -d 2fe3:0101 -a 1 -D build/datadisc/zephyr/zephyr.signed.bin
   ```

3. The DataDisc restarts, MCUboot checks the signature and starts the new
   app.

The USB updater writes straight over the app; there is no copy of the old
app to go back to. If the update is cut short, or the file isn't a signed
DataDisc app, MCUboot doesn't start it: it stays in the updater (`2fe3:0101`)
until you send a good app with the same command. Only app updates work
over USB; for the network core, see "Flashing with a programmer".
