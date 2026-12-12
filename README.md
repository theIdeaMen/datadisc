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
