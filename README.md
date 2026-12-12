# datadisc
 DataDisc v2 Based on Zephyr OS and running on nRF5340

![DataDisc v2](/hardware/3d_view.jpg)
## Reading log files

DataDisc saves each logging session to `latest.ddl` on its USB drive, and the
previous one to `oldest.ddl`. To turn one into a CSV (Python 3.9+, no extra
packages needed):

```bash
python3 tools/ddl_decode.py latest.ddl -o latest.csv
```

- `--split` writes one CSV per sensor (`latest_accel_alpha.csv`, ...).
- `--summary` prints sample counts, duration and rates instead.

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

## Firmware signing key

MCUboot only installs firmware signed with your key, for both the app core and
the network core. Without one, the build warns and uses the SDK's public
default keys, which anyone could use to sign firmware your DataDisc accepts.

Create a key once (ECDSA P-256), using `imgtool` from the SDK:

```bash
python3 <ncs>/bootloader/mcuboot/scripts/imgtool.py keygen -t ecdsa-p256 -k keys/datadisc-signing.pem
```

The build uses `keys/datadisc-signing.pem` automatically, or the file named by
the `DATADISC_SIGNING_KEY` environment variable. `keys/` and `*.pem` are
git-ignored: **never commit the key, and keep a backup**. If you lose it you
can no longer update DataDiscs over Bluetooth, only by reflashing them with a
programmer.

Devices only learn the key when their bootloaders are flashed, so after
creating or changing the key, flash `merged_domains.hex` once with a
programmer. After that, updates over Bluetooth must be signed with the same
key.

## Firmware update over USB

MCUboot appears as a USB firmware-update device ("DataDisc Updater",
`2fe3:0100`) for 5 seconds after every reset, then starts the app. When you
plug USB into an idle DataDisc, the app reboots so that window opens; while
logging it doesn't, so plug in again after the log ends. The log drive appears
about 5 seconds later than before.

Updates must be signed with your key (see above), so this needs a board whose
bootloader was flashed with this setup at least once, using a programmer.

1. Install [dfu-util](https://dfu-util.sourceforge.net/). On Windows, the
   updater also needs the WinUSB driver once: in
   [Zadig](https://zadig.akeo.ie/), choose *Device → Create New Device*, enter
   USB ID `2FE3` `0100`, select *WinUSB* and click *Install Driver*.
2. Start the update, then plug in the DataDisc. `--wait` waits for it to appear:

   ```bash
   dfu-util --wait -d 2fe3:0100 -a 1 -D build/zephyr/app_update.bin
   ```

3. MCUboot checks the signature, installs the update and starts the new app,
   which marks itself as good once it has started.

For the network core (Bluetooth controller), use
`build/zephyr/net_core_app_update.bin` the same way. Update one image per
plug-in.
