# Motion Logger

On-device motion logger for iPhone, installed as a Home Screen web app. It records accelerometer, gyroscope, orientation, and GPS in the browser, fuses them into a local East / North / Up path, and keeps the last few sessions on the phone. There is no server and no build step. GitHub Pages serves this repository from the root of `main`:

https://cdkramer29.github.io/motion-logger/

Paths are relative, so the same files work at that project URL and from a local static server.

## Install on iPhone

1. Open the Pages URL in Safari (not an in-app browser).
2. Tap Share → **Add to Home Screen**.
3. Open **Motion** from the icon so it runs full screen.
4. Tap **Start** and allow Motion & Orientation and Location.
5. After you allow motion access, the app waits about a second and throws those samples away, so the tap itself is not part of the bias estimate. Set the phone down. The next screen is **Calibrating — hold still** (about 1.5 s) with a countdown. If the phone moves, calibration starts over, up to three times, and then logs anyway with a warning that the start was not still.
6. Keep the app in front and the screen on. iOS suspends a web page as soon as you leave it or the screen locks, and the sensors stop. The Screen Wake Lock API is requested while logging. If this iOS version does not grant it, set Auto-Lock to Never for the session (Settings → Display & Brightness → Auto-Lock).
7. Tap **Stop** when you are done. There is no extra hold-still step.

Motion permission is only granted from a user gesture. iOS shows that prompt reliably when the page was launched from the Home Screen icon. If it is denied: Settings → Safari → Motion & Orientation Access, and Settings → Privacy & Security → Motion & Fitness.

Offline use needs a service worker, which Home Screen web apps support on iOS 16.4 and later. The page still works online on older systems. Wake Lock also needs a recent iOS.

## What is recorded

Each motion sample stores:

- Linear acceleration and acceleration including gravity (m/s² after a g-vs-m/s² check)
- Gyroscope rotation rate (alpha, beta, gamma, deg/s)
- Orientation (W3C alpha, beta, gamma). On iOS, `webkitCompassHeading` (degrees clockwise from magnetic north) is converted to W3C alpha with `(360 - heading) mod 360`
- GPS latitude, longitude, altitude, speed, heading, and horizontal / vertical accuracy, when the browser provides them

Timestamps are seconds from the start of the log. CSV and JSON downloads are SI (metres, m/s, m/s², degrees) even if the screen is showing imperial units. Share uses the iOS share sheet when the browser allows sharing a file; otherwise the buttons download.

The unit toggle (metric or imperial) and the acceleration toggle (m/s² or ft/s², or g) are saved in `localStorage`. The gear on the start screen saves the sensor mode, whether to calibrate at the start, and whether zero-velocity correction is on. The next recording uses those choices, and the session stores them so the results screen can say which mode it was. The last 8 sessions are kept in IndexedDB on this phone. Open one to recompute the path, or delete it.

Sensor modes:

- **Fused (GPS + motion sensors)** is the default. Motion permission and high-accuracy GPS are both requested.
- **GPS only** does not request motion permission. Position and velocity come from GPS. Acceleration is the change in GPS velocity and is labeled that way.
- **Motion sensors only** does not start geolocation. Zero-velocity correction still runs, using the accelerometer and gyro only.

**Calibrate at start** is on by default. Turn it off to skip the settle pause and the still window, start logging immediately, and leave the opening accelerometer bias at zero. The results note that calibration was skipped. GPS-only recordings do not calibrate, because they do not use the accelerometer.

**Zero-velocity correction** is on by default, in fused and motion-only modes. GPS-only recordings do not use it. Turn it off and the results say so. The results also say what fraction of the recording was detected as still.

## Simulate without a phone

**Simulate a walk** plays a rounded-rectangle lap through the same recorder, including the settle pause and the calibration countdown, then speeds up the rest of the lap. These URLs skip the tap:

- `?demo=logging` — live logging screen, sped up
- `?demo=results` — results immediately

## How the path is estimated

Device axes follow the web platform: +x to the right of the screen, +y toward the top, +z out of the screen. Those axes are rotated into East / North / Up with the standard alpha / beta / gamma matrix (flat on its back, top toward north, is identity).

iOS `DeviceMotionEvent` acceleration is in m/s², but both `acceleration` and `accelerationIncludingGravity` have the opposite sign from the W3C / Android device frame. Flat and screen-up, Android's including-gravity z is about +9.8 (specific force). iOS reports about −9.8, and a push toward the top of the phone is negative y. The still window compares including-gravity with Up from orientation. When that dot product is negative, both channels are multiplied by −1 into the W3C frame and gravity is then removed as a specific force. Integrating the iOS `acceleration` value without that flip mirrors East, North, and Up together, so position, velocity, acceleration, and the 3D path all run backwards and disagree with a northbound GPS track. If the magnitude of including-gravity is near 1 instead of near 9.8, the samples are scaled from g to m/s². The rotation into East / North / Up and the GPS local-frame conversion were already the standard ones; they were not the reversal.

The filter is a Kalman filter on each axis (position and velocity). World acceleration, after the startup bias is removed, is the control input. GPS position is the measurement, with noise at least the reported accuracy and never tighter than 4 m, because browser GPS is optimistic. Speed and heading update velocity when the fix is better than about 20 m. A reported speed near zero is a zero-velocity update. A fix that jumps farther than the phone could have moved is dropped.

That split is intentional. For a motion of a few metres, GPS noise is larger than the motion, so the IMU carries the shape. Over hundreds of metres, GPS measurements pull the drifting IMU back. If GPS never arrives, or only one fix arrives, the track is marked **IMU only**.

Drift handling:

- The first second after Start is discarded. Bias is the mean kinematic acceleration over the next 1.5 s, the same window the calibration screen shows. A per-axis spread of 0.4 m/s², a gyro above 18 °/s, or a mean acceleration above 0.8 m/s² counts as movement: that window is dropped and calibration restarts, up to three times. A large mean is treated as real motion, not bias, so the estimate is not taken if you are already moving.
- Bias stays in the device frame, so it still applies after the phone yaws. That opening estimate is the starting bias. It is not rewritten at the end of the log.
- While logging, a sliding window of about half a second looks at acceleration spread and gyro magnitude. Once that window has been still for the whole interval, the filter takes a zero-velocity measurement (it does not hard-set velocity) and a slow average follows the accelerometer bias. The moment the window shows motion, both updates stop and the uncommitted tail is integrated, so the first step is not absorbed into the bias. In fused mode a GPS speed above about 0.5 m/s, or a position jump well beyond the reported accuracy, vetoes the update. When the IMU and GPS both say the phone is still, GPS position updates are ignored so an indoor fix cannot wander the track.
- There is no end-of-run correction and no hold-still step after Stop.
- A smooth coast with the accelerometer near zero and the gyro quiet is indistinguishable from sitting still. With GPS speed available, the veto keeps the coast. In motion-only mode that coast is held. That is a known limit, not something the stop button fixes.
- Gaps longer than 0.25 s (the page was backgrounded, or a sample was missed) are not integrated.

The gyroscope is logged and used as a quality signal (fast rotation widens the process noise). Attitude comes from the platform orientation events. iOS has already fused gyro, accelerometer, and magnetometer into those angles; integrating the gyro again would be worse.

## Accuracy, plainly

This is not a survey instrument.

- A leftover accelerometer bias of 0.02 m/s², which is a small error for a phone, integrates to about 0.6 m/s of velocity and about 10 m of position in 30 seconds. One degree of attitude error leaks about 0.17 m/s² of gravity into the “linear” acceleration.
- Indoors or in a city canyon, phone GPS is often 5–30 m, and altitude is worse. The fused path should not be read more finely than that.
- Turning the phone does not by itself create translation. With the gravity-removed acceleration channel, a stationary yaw, pitch, roll, face-down flip, or a turn while walking integrates to the real path (numerical error is a couple of centimetres without sensor noise). What does hurt is a wrong attitude while the phone is also accelerating: a 1° tilt bias moves the end of a 16 m walk by about 0.3 m, and 5° of heading error by about 1.4 m. Swaying during the walk does not amplify that. A fast flip during the opening calibration is rejected as "not still", but the iOS sign is still recovered from each sample's gravity alignment rather than from the average direction, which would cancel.
- Magnetometer heading swings near metal and inside a car. The East/North frame rotates with it.
- The filter’s σ is the model’s variance. It is not a tested position error.
- There is no barometer fusion and no step detector. Vertical motion is the weakest channel.
- Results appear after Stop. There is no live map, because the useful product is the saved log.

The results screen repeats the caveats that apply to that particular session (no GPS, coarse GPS, gaps, spikes, how much of the run was still, and a note when zero-velocity correction was off).

## Develop

```bash
python3 -m http.server 8080
# open http://localhost:8080/?demo=results
npm test
```

`npm test` runs the fusion checks in Node: analytic east runs, iOS versus specific-force gravity sign, g-unit scaling, bias removal across a yaw change, a smooth coast that GPS must not freeze and that motion-only mode does hold, a still phone with a trending bias, a stepping walk, indoor GPS wander, a small motion that poor GPS must not drag, a long biased walk that GPS must correct, gaps, outliers, and the simulated lap.

To replay an exported session JSON on this pipeline:

```bash
node --input-type=module -e '
import { readFileSync } from "node:fs";
import { replaySession } from "./js/replay.js";
const session = JSON.parse(readFileSync("session.json", "utf8"));
const track = replaySession(session, { sensorMode: "motion" });
console.log(track.summary, track.stillFraction, track.zuptEnabled, track.caveats);
'
```

`replaySession` reads the motion array from a JSON download (`lin`, `raw`, `gyroDps`, `orientationDeg`) or the columnar session stored on the phone. Settings in the file are used unless the second argument overrides them. Pass `sensorMode: "motion"` for an IMU-only recording whose export has no settings. `track.summary.distanceGround` is the path length in metres and `track.summary.displacementGround` is the straight-line displacement.

`scripts/smoke.mjs` loads the page in headless mobile Chrome (system Chrome plus `puppeteer-core`), plays the simulated walk, and checks the logging and results screens.

## Layout

| File | Role |
| --- | --- |
| `index.html`, `css/app.css`, `js/app.js` | UI |
| `js/fusion.js` | Rotation, Kalman fusion, zero-velocity updates |
| `js/replay.js` | Recompute a track from an exported session |
| `js/demo.js` | Synthetic lap |
| `js/charts.js`, `js/plot3d.js` | Time series and the touch-orbit 3D path |
| `js/storage.js`, `js/export.js` | IndexedDB, CSV, JSON |
| `sw.js`, `manifest.json`, `apple-touch-icon.png` | Home Screen install and offline shell |

The 3D view is a small canvas camera (drag to rotate, pinch or scroll to zoom) so the app does not depend on a CDN. Libraries are not loaded from the network.
