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
