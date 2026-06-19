# Open Bus Route Finder

A C++17 open-source project to find bus route options using source and destination latitude/longitude.

## Features

- Finds nearby boarding stops from source coordinates
- Finds nearby destination stops from destination coordinates
- Supports direct routes
- Supports one or more bus changes
- Ranks route plans by:
  1. minimum bus changes
  2. shortest walking distance
  3. shortest bus route distance

## Build

```bash
mkdir build
cd build
cmake ..
cmake --build .
```

## Run

```bash
./open_bus_route_finder <source_lat> <source_lon> <dest_lat> <dest_lon> <search_radius_meters>
```

Example:

```bash
./open_bus_route_finder 10.817720 78.670644 10.862400 78.689600 1500
```

## Routing priority

Version 3 uses a practical public-transport ranking:

1. Prefer fewer bus changes.
2. Prefer less walking.
3. Use bus route distance as a tie-breaker.

This avoids bad results where the algorithm asks the user to walk far just to reduce the in-bus distance slightly.

## Data files

Place these files inside the `data/` folder:

- `stops.csv`
- `routes.csv`
- `route_stops.csv`
