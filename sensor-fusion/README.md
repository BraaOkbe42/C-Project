# Sensor Fusion and Forward Collision Warning

A simulated camera and radar observe traffic ahead of the ego vehicle. Their detections are fused by a multi-object tracker built on Kalman filters, and a forward-collision-warning function raises CAUTION and CRITICAL alerts from the fused tracks.

```
 CameraSensor thread (30 Hz) ──┐
                               ├──> ConcurrentQueue ──> reorder buffer ──> Tracker ──> CollisionWarning
 RadarSensor thread  (20 Hz) ──┘                         (by timestamp)    (Kalman)     (time to collision)
```

## Example

```
$ ./simulate lead_braking
scenario: lead_braking
  Lead car 40 m ahead brakes hard at t=2 s; a car in the left lane is overtaking.

t= 3.90 s  CAUTION  track 1, time to collision 2.65 s
t= 4.43 s  CRITICAL track 1, time to collision 1.60 s
```

The gap would close at t = 5.72 s, so the critical warning comes about 1.3 s before impact. Run `./simulate --list` for all scenarios, and `--csv out.csv` to export every track next to the ground truth.

## How it works

**Sensors** (`sensor.hpp`). `Sensor` is an abstract base class; `CameraSensor` and `RadarSensor` override `measure()` with their own field of view, noise and detection probability. The camera is accurate laterally but its range error grows with distance and it cannot measure speed. The radar measures range and Doppler speed accurately, is weak laterally, and reports random clutter.

**Kalman filter** (`kalman_filter.hpp`). The state is `[x, y, vx, vy]` with a constant-velocity motion model; process noise models unknown acceleration. `update<M>()` is a template on the measurement dimension, so the same code handles the camera (2 values: position) and the radar (3 values: position and speed). The covariance update uses the Joseph form so it stays symmetric despite rounding.

**Matrices** (`matrix.hpp`). `Matrix<R, C>` has its dimensions as template parameters: multiplying matrices of the wrong shape is a compile error, the storage is on the stack, and the filter never allocates. Inversion is Gauss-Jordan with partial pivoting.

**Tracker** (`tracker.hpp`). For each sensor scan:

1. delete tracks that have not been updated for too long,
2. predict every track to the scan time,
3. gate and associate: pairs within the 99% Mahalanobis gate (and, for radar, a Doppler speed gate) are assigned greedily, closest first, and confirmed tracks pick before tentative ones,
4. start tentative tracks for detections that match nothing and are not just outliers of an existing track,
5. merge duplicate tracks that converged on the same object.

A track is confirmed after 3 hits and only once its speed estimate has converged, which filters out radar clutter.

**Threading** (`fusion_pipeline.hpp`). Each sensor runs in its own `std::jthread` and pushes scans into a `ConcurrentQueue` (mutex and condition variable). Scans from different sensors arrive out of order, so the fusion thread keeps them in a min-heap and releases a scan only when every running sensor has reported a later one (a watermark). This makes the output depend only on the random seed, not on thread timing, which the tests verify.

**Collision warning** (`collision_warning.hpp`). A confirmed track is in the ego path if it is in the lane now, or will be once its lateral speed is projected ahead (this catches cut-ins early). Time to collision is range divided by closing speed: under 2.7 s gives CAUTION and under 1.6 s gives CRITICAL.

## Results over 200 random seeds

| Scenario | First CAUTION | First CRITICAL | False alarms |
| --- | --- | --- | --- |
| lead_braking (true TTC crosses 2.7 s at 3.84 s, 1.6 s at 4.39 s) | 3.85 – 4.33 s | 4.13 – 4.73 s | 0 |
| cut_in | 4.30 – 4.80 s | 5.50 – 5.90 s | 0 |
| clear_road | none | none | 0 |

Fused position error for the lead car in `clear_road` (20 seeds, after the first second) is 0.085 m RMS, against about 1 m of camera range noise at that distance.

## Tests

`tests/` covers the matrix and filter math, tracker behavior (confirmation, fusion into one track, deletion, out-of-order input), the warning logic, and the full pipeline: determinism under threading, warnings for every seed, no false alarms, one track per object, and accuracy compared with a single sensor.
