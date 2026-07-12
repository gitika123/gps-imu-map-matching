# Data sources

Quick reference for what this repo expects and what I ran locally.

## GPS — Microsoft Geolife 1.3

- Download: https://www.microsoft.com/en-us/download/details.aspx?id=52367
- Extract to `Geolife Trajectories 1.3/` in the repo root
- Trajectory I used: `Data/000/Trajectory/20081023025304.plt` (Beijing)

## Roads — OpenStreetMap

- Fetched at runtime with OSMnx for the trajectory bounding box
- Network type: `drive`

## Sample CSV mode

The files in `data/` are tiny stand-ins if you do not want to download Geolife yet.
