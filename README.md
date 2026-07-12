# gps-imu-map-matching

Small pipeline I built while preparing for mapping/systems roles. It takes a GPS trace, cleans noisy points, matches the path to nearby OpenStreetMap roads, and compares the result against shortest-path routing in C++.

**Repo:** https://github.com/gitika123/gps-imu-map-matching

## What it does

1. Load a Geolife `.plt` trajectory (or the small sample CSV in `data/`)
2. Drop bad GPS points using simple speed / distance / time-gap checks
3. Pull a drive network from OpenStreetMap for the trace bounding box (OSMnx)
4. Snap each point to the nearest road node
5. Run Dijkstra and A* in C++ on the exported graph and compare with Python

Outputs land in `outputs/` (JSON report, matched CSV/GeoJSON) and `docs/screenshots/`.

## Setup

```bash
git clone https://github.com/gitika123/gps-imu-map-matching.git
cd gps-imu-map-matching
python3 -m pip install -r requirements.txt
make -C cpp
```

Download [Microsoft Geolife GPS Trajectories 1.3](https://www.microsoft.com/en-us/download/details.aspx?id=52367) and extract into this folder:

```
Geolife Trajectories 1.3/
```

Run on the Beijing trace I used (user 000):

```bash
python3 python/pipeline.py --mode geolife
```

Sample mode (no Geolife download):

```bash
python3 python/pipeline.py --mode sample
```

## Data I used

| Item | Detail |
|---|---|
| GPS | Geolife 1.3, user `000`, file `20081023025304.plt` (Beijing) |
| Roads | OpenStreetMap drive network via OSMnx |

Last run on my machine: 454 input points → 234 after cleaning, ~67% map-match coverage, ~26.8 m median snap error. See `outputs/benchmark_report.json`.

More notes in `DATASETS.md`.

## Layout

```
cpp/           route_search (Dijkstra + A*)
python/        loaders, cleaning, matching, pipeline
data/          tiny sample inputs
outputs/       reports from the last run
docs/          map screenshot
```

## Author

Gitika Rath — https://github.com/gitika123
