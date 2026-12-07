# Sensing, calibration and 360° mapping

## Ultrasonic distance (HC-SR04)

The sensor emits a 40 kHz burst and measures the round-trip time `t`:

```
d = c * t / 2,    c ≈ 343 m/s = 34300 cm/s
```

(`t` in microseconds / 58 gives centimetres.) Real sensors show systematic error from manufacturing spread, stray reflections, temperature and the imperfect radiation cone.

## Linear calibration

The robot was placed at known distances (5, 10, ..., 60 cm, tape-measured), 10 readings were averaged per point and a least-squares line was fitted:

```
true_distance = 1.073 * raw - 1.807        (cm)
```

The slope shows the raw sensor under-reads by about 7 %; the intercept removes the offset at short range. Raw values below 1.68 cm clamp to zero. See `applyLinearCalibration()` in `src/main.cpp`.

## Spike rejection: "Olympic" median

Echoes occasionally spike (multiple reflections, absorbent materials, late echo detection). The firmware takes **5 consecutive pings, sorts them and returns the middle one** (`getDistanceMedian()`); a ping with no echo counts as the maximum distance. Compare `[25, 26, 27, 28, 200]`: median = 27, mean = 61.2.

The AI modes use a calibrated mean of 5 pings (`getDistanceMeanCalibrated()`); the maze solver and reactive mode use the median.

## Acoustic crosstalk between the two sensors

With two 40 kHz sensors close together, one sensor can receive the other's burst and report a false (usually very small) distance. A **60 ms pause** is inserted between reading the front and the rear sensor in every function that uses both (`scanAndSendSimple`, `runCalibration`, `handleScanMapData`, `senseCell`, `reactiveStep`): sound travels `34300 cm/s x 0.06 s ≈ 20.6 m` in that time, far beyond any room, so the first echo has died out.

## 360° scan with one servo

The front sonar sits on a servo turret; the rear sonar is fixed and looks backwards. Sweeping the turret from 0° to 180° in 10° steps (`/scan_map_data`) therefore measures direction `θ` with the front sensor and `θ + 180°` with the rear sensor at the same time, covering the full circle with half a rotation. Angle convention: 0° = right, 90° = front, 180° = left.

## Polar → Cartesian and snap-to-wall (web UI)

The browser converts every `(angle, distance)` pair to map coordinates (90° = forward = up):

```
x_local = d * cos(θ - 90°)        y_local = d * sin(θ - 90°)
x_global = x_local + robot_offset.x,   y_global = y_local + robot_offset.y
```

Because of measurement noise, points on a straight wall appear slightly scattered. A snap step cleans the map for a maze of known outer size (62 x 68 cm in the default page: walls at `x = ±31`, `y = ±34`): the point's distance to each of the four walls is computed and, if the minimum is ≤ 12 cm, the point is moved exactly onto that wall. A reading that is very far (> 80 cm) or lands outside the box by more than the threshold is marked as an **exit** (drawn red). The five selectable start positions (centre and four corners) let you merge several scans into one map.

Edit `leftLimit/rightLimit/topLimit/bottomLimit`, `snapThreshold` and `robotPositions` in `renderMappingPage()` for a different arena.
