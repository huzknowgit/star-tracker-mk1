# Mk1 Align: phone app plan

A phone app built for Tracker Mk1 Lite and the W1 wedge. The phone sits in the cradle on the RA output, as in `cad/phone_mount.py`.

- **Main mode (camera):** the app shoots the sky while the phone turns about the RA axis. It finds the axis and the true pole from the stars, then coaches you through the W1 knob turns live.
- **Fallback (sensors):** when it can't see enough stars (clouds, twilight, daytime, trees), it aligns from the phone's motion sensors, as accurately as they allow.

## 1. Goals and targets

| | Target | Why that's enough |
|---|---|---|
| Camera mode, after live refine | ≤ 2′ total error | Worm periodic error, not alignment, then limits 200 mm subs |
| Sensor mode, heading taken from the Sun/Moon/planet/star | ≈ 0.2–0.5° | Multi-minute subs at 24–50 mm |
| Sensor mode, compass only | ≈ 1–3° | Wide-angle only; the app shows it as "rough" |
| Time to align | < 3 min camera, < 2 min sensors | Faster than the straw |

What the app won't do: replace the straw for a first rough pointing in total darkness. It will instead show an "aim north" arrow from the sensors.

## 2. What we already know works

The web tool (`web-phone/`) already proves the camera-mode maths on synthetic photos: it recovers a 51′ error exactly and reads 0.1′ after the correction.

| Piece | Status in `web-phone/` | In the app |
|---|---|---|
| Axis from rotation (Polaris circle → plane-normal fit) | done | Port, and use every identified star with sidereal motion removed |
| Lens focal length from a known star pair | done | Port, then add lens distortion (k1, k2) |
| Pole from 2 stars (TRIAD) + IAU 1976 precession | done | Add nutation, aberration, and refraction (option) |
| Alt/east split from LST, W1 knob/thumbscrew turns | done | Port as is |
| Tap-to-mark stars | done | Replaced by automatic detection and identification |
| EXIF orientation handling | done | Not needed: the app controls the camera |

## 3. How it works

### Camera mode (main)
1. **Aim:** an AR arrow from the sensors guides the phone (already in the cradle) to within about 5° of the pole. The straw gets you there too.
2. **Capture:** the app controls the camera directly:
   - manual exposure (0.5–2 s, or a stack of short frames), high ISO, focus locked at infinity;
   - RAW/YUV so the phone's night-mode processing can't smear the stars;
   - hot pixels removed with a dark frame taken with a covered lens.
3. **Detect:** background subtraction, threshold, connected blobs, then sub-pixel centroids. Polaris (mag 2) and Kochab show in well under a second.
4. **Identify:**
   - **With a hint:** predict where catalogue stars should be from the sensor attitude (±5°), then match by nearest neighbour plus triangle checks.
   - **Lost-in-space fallback:** a small solver like tetra3/Cedar over a bundled polar-cap catalogue, so Polaris itself isn't needed. Any 4+ stars round the pole will do.
5. **Calibrate the axis:**
   - Shoot 3–4 frames at different RA angles. The app auto-shoots once the gyro says the phone has turned 60° or more and is still.
   - Each frame gives a full sky-to-camera rotation. Taking out the known sidereal motion between frames, the rotation from one frame to the next is about the RA axis, expressed in the camera frame.
   - This generalises the Polaris-circle fit, so any identified stars work.
6. **Live refine:**
   - With the axis fixed in the camera frame, every new frame (about 1 per second) gives the current error.
   - The screen shows a big dial, the error in arcminutes, and "turn the altitude knob ¼ turn down", updating as you turn.
   - Done when under 2′.
7. **Swap** the phone for the camera. Tracking can start.

### Sensor mode (fallback)
The app switches automatically when it can't identify at least 3 stars, and says so.

- **Altitude, from the gravity cone:**
  - Record gravity in the phone's frame at several RA angles. The vectors lie on a cone around the RA axis.
  - The same plane-normal fit as the Polaris circle gives the axis, and the fit cancels accelerometer bias.
  - Altitude is 90° minus the axis's angle from vertical.
  - Expected about ±0.1–0.2°.
- **Azimuth, in order of preference:**
  1. **Gyro carry-over from a bright object:**
     - Photograph the Sun (warning screen, minimum exposure), Moon, a planet or a bright star. The app knows that object's az/alt for your time and GPS position, so the photo fixes the phone's true heading.
     - The gyro carries that heading while the phone goes into the cradle and turns. Gyro drift is about 0.1–0.2° over a 2-minute session.
     - Expected about ±0.3°.
  2. **Landmark:** tap a distant landmark on a map and photograph it. Same carry-over.
  3. **Compass:** magnetometer plus magnetic declination from the World Magnetic Model at your GPS position.
     - The stepper motor's magnet and the steel parts are fixed while the phone turns, so calibration can't remove their effect.
     - The app checks the field strength against the expected value and labels the result "rough".
     - A taller cradle stem helps (see section 7).
- The result is shown with an accuracy badge and the same knob-turn coaching.

### Tracker link (optional, recommended)
The ESP32 adds a BLE service:
- **Commands:** `slew(deg, speed)`, `stop`, `track(rate)`, `rewind`, `state`.
- **During calibration** the app turns RA itself (90° in a few seconds at slew speed, clutch tight), instead of you loosening the clutch. That's more repeatable and hands-free.
- **Afterwards** the app can start sidereal tracking.

## 4. Architecture

```
┌────────────── native app shell ───────────────┐
│ UI (Compose / SwiftUI): Setup · Aim · Capture  │
│ coach · Result · Live refine · Sensor mode     │
│ Camera (Camera2 / AVFoundation)  Sensors       │
│ (SensorManager / CoreMotion)  GPS  BLE         │
└───────────────┬───────────────────────────────┘
                │ FFI
┌───────────────┴────────── shared core (C++ or Rust) ──────────────┐
│ detect: background, blobs, centroids, hot-pixel map               │
│ solve: hinted match · lost-in-space polar-cap matcher             │
│ astro: catalogue (Dec > +35°, mag ≤ 6.5, ~3k stars), precession,  │
│        nutation, aberration, refraction, LST, Sun/Moon/planets    │
│ align: axis-from-rotation, gravity cone, TRIAD/attitude, error    │
│        split, W1 / ball-head coaching, lens model (f, k1, k2)     │
└───────────────────────────────────────────────────────────────────┘
```

- **Shared core:** written once and unit-tested on a laptop against the web tool's numbers and the Python sample generator. Both apps call the same code.
- **Native shells:** needed because manual long exposures, RAW, and full sensor and BLE access aren't available on the web, especially on iOS.
- **Storage:**
  - per phone: lens model and dark frame;
  - per site: last latitude/longitude;
  - per session: the camera-frame axis, which becomes stale if the phone is re-seated in the cradle.

## 5. Screens

1. **Setup:**
   - site from GPS;
   - mount: W1 or ball head;
   - phone check: camera permissions, a one-off lens calibration from a star field, and a dark frame.
2. **Aim:** AR arrow and live preview with detected stars. Turns green when the pole region is in view.
3. **Calibrate:** "Turn the phone about a quarter turn (or let the tracker do it)", with a progress ring 1/4 → 4/4 and auto-capture when still.
4. **Result / live refine:**
   - error dial with the pole, the axis and arrows;
   - W1 cards: knob turns with direction ("walk down toward the base") and thumbscrew turns ("back off west, tighten east");
   - ball head: degrees.
5. **Sensor mode:** the same dial, plus an accuracy badge and the heading source (Sun / landmark / compass).
6. **Done:** an exposure table for your lenses from the final error, like the explorer's, and a "Start tracking" button over BLE.

## 6. Milestones

Effort is rough, for one developer part-time.

| # | Milestone | Content | Done when |
|---|---|---|---|
| M0 | Core + test bench | Port `web-phone` maths to the shared core; port the synthetic sky generator; golden tests | Core reproduces the web tool's results to 0.1′ |
| M1 | First platform, camera capture | Manual exposure, focus ∞, RAW/YUV, stacking, dark frame; detection + centroiding; hinted identification | Detects and identifies Polaris + Kochab in real frames from your yard |
| M2 | Calibrate + result | Guided 4-shot capture with gyro auto-trigger; axis from rotation; result screen with W1 turns | Agrees with the web tool on the same photos |
| M3 | Live refine | Continuous solve at ~1 Hz, live dial and turn coaching | Repeatable to ≤ 2′ in the field |
| M4 | Lost-in-space + no-Polaris | Polar-cap pattern solver; works with Polaris hidden | Solves with Polaris masked out |
| M5 | Sensor mode | Gravity cone; gyro carry-over from Sun/Moon/planet/star and from a landmark; WMM compass with interference check | Matches camera mode to ≤ 0.3° (carry-over) |
| M6 | Tracker link | ESP32 BLE service + firmware commands; app-driven RA steps; start tracking | Hands-free calibration |
| M7 | Second platform | Port the shell; reuse the core | Same results on both phones |
| M8 | Field validation | Record a dataset (frames + sensors); check against drift alignment and against a plate-solved camera | Published accuracy per mode |

Suggested order: M0 → M1 → M2 → M3 gives a working camera aligner early. M5 (sensors) can start in parallel with M1, since it needs no star code.

## 7. Hardware changes that help

- **Taller cradle stem** (about +150 mm, aluminium): cuts the stepper magnet's field at the phone by roughly 9×. This matters for compass fallback only.
- **Non-magnetic RA shaft:** 303 stainless or 6061, not 416.
- **ESP32:** stays a classic ESP32 or the C3. Both have BLE, so the tracker link needs firmware only.

## 8. Risks

| Risk | Mitigation |
|---|---|
| iPhones cap single exposures near 1 s | Stack short frames; Polaris/Kochab are bright, but faint-star solving needs stacking |
| Phone night processing moves or smears stars | RAW/manual pipeline only; never use the night-mode output |
| Lens distortion at the frame edges | One-off per-phone lens calibration from a star field (k1, k2); keep the pole near the centre |
| Phone shifts in the cradle mid-session | Detect it: the live solve's axis residual jumps, and the app asks for a quick recalibration |
| Clouds or partial obstruction | Lost-in-space solver with any 4+ stars; else sensor mode |
| Magnetic interference | Prefer gyro carry-over; field-strength check; taller stem |
| Gyro drift in sensor mode | Keep the carry-over under 2 min; re-fix heading if longer |
| Refraction near low latitudes | Option to align to the refracted pole (1–3′ at 20–60° altitude) |

## 9. Decisions needed before building

1. **First platform:** Android (Kotlin, Camera2: longest manual exposures) or iPhone (Swift, AVFoundation). Pick the phone you'll use at the tracker.
2. **Core language:** C++ (easiest to reuse astronomy code) or Rust (safer, good mobile tooling).
3. **Tracker link in v1** or later: it needs ESP32 firmware work.
4. **Personal sideload or store release:** this affects code signing, privacy text and the Sun-imaging warning flow.
