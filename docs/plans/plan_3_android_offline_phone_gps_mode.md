# Plan 3: RTK-Rover-Mobile Standalone Offline Mode (Built-In Phone GPS & Compass)

> [!NOTE]
> **Status:** Implemented & Deployed (`v0.5.22`, December 11, 2026 -- Automated Gates PASS; Physical Gates O1-O4 Ready for Field Sign-Off)  
> **Document Version:** `1.1.0`  
> **Shipped Releases:** `RTK-Rover-Mobile v0.5.19` (`c16c56a` Phase 3.1) -> `v0.5.20` (`fe43171` Phase 3.2) -> `v0.5.21` (`6e23cf0` Phase 3.3) -> `v0.5.22` (`69939e1` Phase 3.4)  
> **Baselines:** `RTK-Rover-Mobile v0.5.22` (`versionCode 31`, `minSdk 26`, `compileSdk 36`, `targetSdk 36`, zero Google Play Services) | `RTK_Rover v0.14.15` | `Field_Instrument_Core v1.2.11`  
> **Related Plan:** [`plan_2_rover_enhancements_and_android_companion.md`](plan_2_rover_enhancements_and_android_companion.md)

---

## 1. Executive Summary & Locked Design Decisions

### 1.1 Problem Statement
In `RTK-Rover-Mobile v0.5.18`, live position and heading are driven solely by BLE 5.0 FICP `0x81` telemetry frames from the ESP32-S3 Rover:
* **GIS (`MapParcelScreen.kt`):** Renders the Rover ground-tip position as a bright green dot (`#00E676`, labeled `"R"`) with a translucent green `hAcc` accuracy ring, white dual-antenna crossbar, yellow forward heading arrow (`#FFEA00`), and cyan-mint breadcrumbs (`#40FFD8`).
* **NAV (`GuidanceScreen.kt`):** Renders the Rover as a yellow dot (`#FFEA00`, black outline, labeled `"R"`) with a forward heading arrow on both Bullseye and Log-Scale Triangle views.
* **Offline Gap:** Whenever BLE is disconnected, `RoverSessionRepository._telemetry` remains `null` or stale. As a result, GIS shows no live user position dot, NAV (`Guide`) cannot compute distance/bearing/cross-track offset, `A: HERE` and `CTR R` cannot track the user, and `CMP` (`Level`) is inactive.

This plan enables `RTK-Rover-Mobile` to operate as a **100% standalone offline reconnaissance and navigation tool** using the Android phone's built-in GNSS receiver and orientation sensors whenever the Rover hardware is not connected, while preserving strict data-integrity separation between meter-grade phone GPS and cm-grade RTK Rover surveying.

### 1.2 Locked Requirements
1. **Pure Android SDK, 100% Offline (Zero Google Play Services):** Implement GNSS and compass fusion using built-in Android `LocationManager`, `GnssStatus.Callback`, `SensorManager`, and `GeomagneticField` (`minSdk 26`..`targetSdk 36`) so the app stays dependency-free and functions identically in Airplane Mode with GPS enabled and offline basemaps (`DARK_CAD`, cached `SAT`/`OSM`, or `.mbtiles`).
2. **Unmistakable Visual Distinction (Dodger Blue `"P"` Marker):** When driven by Phone GPS & Compass, render the live position on GIS and NAV as a **Dodger Blue (`#38BDF8`) dot labeled `"P"`** with a translucent blue accuracy halo and forward heading arrow (omitting the Rover's white dual-antenna crossbar). Header status badges switch to Dodger Blue (`PHONE GPS`, `PHN CMP` / `PHN COG`, `PHN POS`).
3. **Auto-Activate, Battery-Safe Background Pause & Instant BLE Handover:**
   * Automatically activate Phone GPS & Compass whenever Rover BLE is disconnected (controlled by a persisted ON/OFF toggle in `Setup`, default `ON`).
   * Automatically pause Phone GPS & Compass when the app is backgrounded to avoid battery drain -- **unless NAV Audio Guidance (`TTS` / `Geiger`) is active**, in which case `RoverCompanionService` keeps running with `FOREGROUND_SERVICE_TYPE_LOCATION`.
   * Yield instantaneously to `ROVER_RTK` on the very first BLE `0x81` telemetry frame (stopping phone sensors immediately).
4. **Expanded Offline Scope with Hard QC Survey Lock:**
   * **Supported Offline:** **GIS (`Map`)**, **NAV (`Guide`)**, **NAV Audio (`TTS` + `Geiger`)**, **Compass/Level (`CMP`)**, and **Draft Waypoint Capture (`WP`, explicitly tagged `posFix = "PHONE_GPS"`)**.
   * **Strictly BLE Rover-Only:** **QC Monument Survey (`PIN` / `survey_logged_pins.csv`)** remains locked to `FicConnectionPhase.CONNECTED` so meter-grade phone GPS can never contaminate cm-grade survey records.

---

## 2. System Architecture & Dual-Source State Model

### 2.1 High-Level Data Flow

```mermaid
flowchart TD
    BLE["BLE 5.0 FICP 0x81 Telemetry (Priority 1: ROVER_RTK)"] --> REPO["RoverSessionRepository (Dual-Source Arbiter)"]
    PHN["PhoneLocationCompassProvider (LocationManager + SensorManager + GeomagneticField) (Priority 2: PHONE_GPS)"] --> REPO
    LIFE["App Lifecycle (ON_START/ON_STOP) + Audio Toggle + Setup Toggle"] --> REPO
    REPO --> FLOW["Unified StateFlows: telemetry + positionSource + breadcrumbs"]
    FLOW --> HDR["RoverStatusHeader (PHONE GPS / PHN CMP / PHN POS)"]
    FLOW --> GIS["MapParcelScreen (Dodger Blue 'P' + Halo + Blue Breadcrumbs)"]
    FLOW --> NAV["GuidanceScreen + SharedNavMapActionBar (Blue 'P' + A:HERE + CTR P)"]
    FLOW --> AUD["StakeoutAudioEngine (TTS + Geiger + FGS Location when backgrounded)"]
    FLOW --> CMP["CompassLevelScreen (Phone True North + Pitch/Roll Bubble)"]
    FLOW --> WP["WaypointFilesScreen (Draft WP Capture tagged PHONE_GPS)"]
    BLE -. "Strict BLE-Only Gate (FicConnectionPhase.CONNECTED)" .-> PIN["PinSurveyScreen (survey_logged_pins.csv QC Lock)"]
```

### 2.2 `PositionSource` Enum & `RoverTelemetry` Model Extension (`RoverProtocol.kt`)
Keep binary wire compatibility with FICP `0x81` (`83`/`89`-byte frames) 100% untouched by using default-valued fields on `RoverTelemetry`:

```kotlin
enum class PositionSource {
  NONE,
  ROVER_RTK,
  PHONE_GPS
}
```

Add three default-valued properties to `RoverTelemetry` (`decodeTelemetry()` continues to omit them so all BLE Rover frames default to `isPhoneSource = false`):
* `val isPhoneSource: Boolean = false`
* `val phoneMagAccuracy: Int = 3` (maps `SensorManager.SENSOR_STATUS_UNRELIABLE = 0` .. `SENSOR_STATUS_ACCURACY_HIGH = 3`)
* `val phoneDeclinationDeg: Float = 0f`

Update computed display properties on `RoverTelemetry` when `isPhoneSource == true`:
* `fixLabel`: `if (fixType == 1) "PHONE GPS" else "PHONE NO FIX"`
* `hdgSrcTag`: `when (hdgSrc) { 7 -> "P-CMP"; 5 -> "P-COG"; else -> "---" }`
* `headingStatusLabel`: `if (!hdgValid) "PHN HDG ---" else when (hdgSrc) { 7 -> "PHN CMP"; 5 -> "PHN COG"; else -> "PHN HDG ---" }`

### 2.3 Source-Aware Breadcrumb Model (`RoverCompanionService.kt`)
Upgrade `_breadcrumbs` from `List<Pair<Double, Double>>` to a lightweight structured list (max `1500` points):

```kotlin
data class BreadcrumbPoint(
  val lat: Double,
  val lon: Double,
  val isPhoneSource: Boolean,
  val segmentBreak: Boolean = false
)
```

This prevents visual jump spikes when transitioning between meter-grade phone GPS and cm-grade RTK Rover telemetry and allows GIS to style phone tracks distinctly from RTK tracks.

---

## 3. Phased Implementation Roadmap

### Phase 3.1 -- Manifest, Runtime Permissions & Android 14+ FGS Compliance (COMPLETE -- `v0.5.19`)
**Files:** `app/src/main/AndroidManifest.xml`, `service/RoverCompanionService.kt`, `ui/SettingsScreen.kt`, `ui/MapParcelScreen.kt`, `ui/GuidanceScreen.kt`

1. **Manifest Permissions (`AndroidManifest.xml`):**
   * Remove `android:maxSdkVersion="30"` from `<uses-permission android:name="android.permission.ACCESS_FINE_LOCATION" />` so Android 12-16 devices (including Galaxy S23 Ultra) can request fine GNSS location.
   * Add `<uses-permission android:name="android.permission.ACCESS_COARSE_LOCATION" />` (required alongside fine location on Android 12+).
   * Add `<uses-permission android:name="android.permission.FOREGROUND_SERVICE_LOCATION" />` for pocketed offline Audio Guidance.
   * Update `<service android:name=".service.RoverCompanionService" ...>` `android:foregroundServiceType` from `connectedDevice|dataSync` to `connectedDevice|dataSync|location`.
2. **Android 14+ (`targetSdk 36`) Safe `startForeground()` Guard (`RoverCompanionService.kt`):**
   * On API 34+ (`UPSIDE_DOWN_CAKE`), passing `ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION` without runtime location permission throws `SecurityException`.
   * Define a helper `hasLocationPermission(context): Boolean` checking `ACCESS_FINE_LOCATION` or `ACCESS_COARSE_LOCATION`.
   * In `RoverCompanionService.onCreate()` and new actions `ACTION_START_OFFLINE_AUDIO` / `ACTION_STOP_OFFLINE_AUDIO`, OR `ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION` into the `fgsType` bitmask **only** when `hasLocationPermission(this)` is `true` and offline location audio is requested (or BLE + location are active).
   * When starting BLE-only without location permission granted, keep `FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE or FOREGROUND_SERVICE_TYPE_DATA_SYNC` so existing BLE/NTRIP workflows never fail.
3. **Runtime Permission Flow:**
   * Add `locationRequiredPerms(): Array<String>` (`ACCESS_FINE_LOCATION`, `ACCESS_COARSE_LOCATION`) in `SettingsScreen.kt` with a dedicated `Grant Location Permission` button and live permission status readout.
   * Add a compact, non-blocking `"Enable Phone GPS"` chip/banner on `MapParcelScreen.kt` and `GuidanceScreen.kt` when disconnected, `offlinePhoneGpsEnabled == true`, and location permission is not yet granted.

---

### Phase 3.2 -- Pure-SDK `PhoneLocationCompassProvider` (COMPLETE -- `v0.5.20`)
**New File:** `app/src/main/kotlin/com/rtkrover/mobile/location/PhoneLocationCompassProvider.kt`

Implement a self-contained sensor fusion provider using strictly AOSP Android APIs (zero Google Play Services):

1. **GNSS Location Engine (`LocationManager`):**
   * Request updates from `LocationManager.GPS_PROVIDER` at `minTimeMs = 1000L`, `minDistanceM = 0f` on the main looper.
   * On API 31+ (`Build.VERSION_CODES.S`), optionally register `LocationManager.FUSED_PROVIDER` (or `NETWORK_PROVIDER` on API 26-30) purely for fast initial coarse fix; always prefer `GPS_PROVIDER` whenever the last GPS fix is `< 5000 ms` old and `accuracy <= 25f m`.
   * Register `GnssStatus.Callback` (API 24+, always available on `minSdk 26`) to count `usedInFix` satellites -> `sv1` (`sv2 = 0`).
   * Populate `tipLat = location.latitude`, `tipLon = location.longitude`, `tipHeightM = if (location.hasAltitude()) location.altitude else 0.0`, `hAccM = location.accuracy`, and `vAccM = if (location.hasVerticalAccuracy()) location.verticalAccuracyMeters else 0f`.
   * Reject zero/invalid coordinates (`abs(lat) < 0.0001 && abs(lon) < 0.0001`) and ignore coarse outliers (`accuracy > 100f`) if a better recent fix exists.
   * Seed `android.hardware.GeomagneticField(lat.toFloat(), lon.toFloat(), alt.toFloat(), nowMs)` on first valid fix and refresh whenever displaced `> 10 km` or after `1 hour` so compass heading reports **True North (`TN`)** matching Rover conventions (`magTrueNorthValid = true` once seeded, `false` / `MN` before first fix).
2. **Compass & Tilt Sensor Engine (`SensorManager`):**
   * Primary sensor: `Sensor.TYPE_ROTATION_VECTOR` at `SensorManager.SENSOR_DELAY_UI` (`~15-20 Hz`), throttled to `5-10 Hz` telemetry emission (`100-200 ms` cadence) to match BLE Rover update rates without excessive Compose recompositions.
   * Fallback (if `TYPE_ROTATION_VECTOR` is absent): `Sensor.TYPE_ACCELEROMETER` + `Sensor.TYPE_MAGNETIC_FIELD` via `SensorManager.getRotationMatrix()`.
   * **Display Rotation & Gimbal-Safe Heading Projection:**
     * Query current display rotation (`ROTATION_0`, `ROTATION_90`, `ROTATION_180`, `ROTATION_270`) and remap coordinates cleanly.
     * Avoid the classic `SensorManager.getOrientation()` azimuth gimbal flip when holding the phone upright (`70-85 deg` pitch while looking at the screen): project the horizontal forward vector (selecting device `+Y` when flat and transitioning smoothly to device `-Z` camera-forward axis when tilted upright `> 45 deg`) onto the East-North horizontal plane via `atan2(east, north)`.
     * Apply circular EMA low-pass smoothing (`sin`/`cos` vector filter, `alpha = 0.25f`) across the `359 deg <-> 1 deg` wrap boundary to prevent stationary arrow jitter.
     * Extract device `beamPitchDeg` and `beamRollDeg` from the gravity vector / rotation matrix so `CompassLevelScreen` displays a responsive bubble level offline.
   * **Walking-Speed `P-COG` Blending / Fallback:**
     * When `location.hasSpeed() && location.speed >= 0.8f` (m/s) and `location.hasBearing()` (with `bearingAccuracyDegrees < 25f` on API 26+ if available) AND magnetometer status is `UNRELIABLE` / `ACCURACY_LOW` (or sustained walking `>= 1.2 m/s`), emit `trueHdgDeg = location.bearing` with `hdgSrc = 5` (`P-COG`).
     * Return smoothly to `hdgSrc = 7` (`P-CMP`) when speed drops below `0.5 m/s` (hysteresis prevents chattering at slow walking pace).
   * **Magnetometer Calibration Health:**
     * Track `onAccuracyChanged()` for the active sensor; when `accuracy <= SensorManager.SENSOR_STATUS_ACCURACY_LOW`, set `flags bit 0` (`magAnomaly = true`) so the existing `MAG!` amber badge alerts the user to calibrate with a figure-8 motion.
3. **Clean Synthesized `RoverTelemetry` Snapshot:**
   * Emit `RoverTelemetry` with `isPhoneSource = true`, `fixType = if (hasValidFix) 1 else 0`, `hdgSrc = 7` (`P-CMP`) or `5` (`P-COG`) or `0`, `hdgValid`, `extFlags = if (declinationSeeded) (1 shl 0) else 0` (`magTrueNorthValid`), `rtcmActiveSrc = 0`, `blLenM = 0f`, `battPct = 0`, `vbatMv = 0`, `phoneMagAccuracy`, and `phoneDeclinationDeg`.
   * Even indoors before first GPS fix (`fixType = 0`, `PHONE NO FIX`), continue emitting live compass heading and tilt so `CompassLevelScreen` (`CMP`) works immediately.

---

### Phase 3.3 -- `RoverSessionRepository` Dual-Source Arbitration, Lifecycle & Breadcrumb Integrity (COMPLETE -- `v0.5.21`)
**Files:** `service/RoverCompanionService.kt`, `ui/RoverAppShell.kt`, `MainActivity.kt`

1. **Repository State & Persistence (`RoverSessionRepository`):**
   * Add persisted preference `offline_phone_gps_enabled` (default `true`) exposed via `offlinePhoneGpsEnabled: StateFlow<Boolean>` and `setOfflinePhoneGpsEnabled(Boolean)`.
   * Add `positionSource: StateFlow<PositionSource>` (`NONE`, `ROVER_RTK`, `PHONE_GPS`) and internal `_roverTelemetry` / `_phoneTelemetry` flows combined into public `telemetry: StateFlow<RoverTelemetry?>`.
   * Add `appInForeground: MutableStateFlow<Boolean>` updated via `setAppInForeground(Boolean)` from a `LifecycleEventObserver` (`ON_START` -> `true`, `ON_STOP` -> `false`) hosted in `MainActivity` or `RoverAppShell`.
2. **Deterministic Arbitration & Handover Rules:**
   * **Priority 1 (`ROVER_RTK`):** Whenever BLE is `CONNECTED` and delivers a `0x81` telemetry frame:
     * Immediately stop `PhoneLocationCompassProvider`.
     * If previous source was `PHONE_GPS`, mark `pendingBreadcrumbBreak = true`, call `bullseyeHysteresis.reset()`, and log `"POS: Handover PHONE_GPS -> ROVER_RTK"`.
     * Set `_positionSource.value = PositionSource.ROVER_RTK` and publish `_roverTelemetry`.
   * **BLE Disconnect Fallback (`ROVER_RTK -> PHONE_GPS`):**
     * When `bleClient.connectionState` transitions away from `CONNECTED` (`DISCONNECTED` / `SCANNING` / `CONNECTING`):
       * Clear `_roverTelemetry.value = null` so stale cm-grade Rover coordinates are never frozen on screen.
       * Mark `pendingBreadcrumbBreak = true` and call `bullseyeHysteresis.reset()`.
       * Re-evaluate `syncPhoneSensorState()`.
   * **`syncPhoneSensorState()` Decision Table:**
     * Should Phone GPS & Compass run?
       `blePhase != CONNECTED && offlinePhoneGpsEnabled && hasLocationPermission && (appInForeground || phoneAudioEnabled)`
     * If `true`: start `PhoneLocationCompassProvider` and set `_positionSource.value = PositionSource.PHONE_GPS`.
     * If `false`: stop `PhoneLocationCompassProvider`, clear `_phoneTelemetry.value = null`, and if `blePhase != CONNECTED`, set `_positionSource.value = PositionSource.NONE` and `_telemetry.value = null`.
   * **Pocketed Offline Audio Foreground Service (`RoverCompanionService`):**
     * When `!appInForeground && blePhase != CONNECTED && phoneAudioEnabled && offlinePhoneGpsEnabled && hasLocationPermission`, dispatch `ACTION_START_OFFLINE_AUDIO` so `RoverCompanionService` runs with `FOREGROUND_SERVICE_TYPE_LOCATION` and notification `"RTK-Rover Offline Nav (Phone GPS)"`.
     * When `phoneAudioEnabled` turns `false` while BLE is not connected, dispatch `ACTION_STOP_OFFLINE_AUDIO` to stop the foreground service cleanly and release all sensor/location listeners.
3. **Breadcrumb Step Filter & Segment Break (`recordBreadcrumb()`):**
   * Use minimum step threshold `0.25 m` when `!tel.isPhoneSource` (`ROVER_RTK`) and `1.5 m` when `tel.isPhoneSource` (`PHONE_GPS`) to prevent stationary meter-level GPS drift from painting dense hairballs.
   * Consume `pendingBreadcrumbBreak` on the next recorded `BreadcrumbPoint` (`segmentBreak = true`) so `MapParcelScreen` breaks the polyline cleanly across source handovers.

---

### Phase 3.4 -- Visual Distinction & Screen Integrations (COMPLETE -- `v0.5.22`)
**Files:** `ui/RoverStatusHeader.kt`, `ui/MapParcelScreen.kt`, `ui/GuidanceScreen.kt`, `ui/CompassLevelScreen.kt`, `ui/WaypointFilesScreen.kt`, `ui/PinSurveyScreen.kt`, `ui/SettingsScreen.kt`

1. **`RoverStatusHeader.kt` (Persistent 3-Row Telemetry Bar):**
   * **Row 1:** When `t?.isPhoneSource == true`:
     * Master badge: `"PHONE GPS"` in Dodger Blue (`#0284C7`) when `fixType == 1`, or `"PHONE NO FIX"` in Slate (`#475569`) when `fixType == 0`.
     * Telemetry line: `"MSV:${t.sv1} $hAccStr OFFLINE"` (or `"Acquiring Phone GNSS..."` when `fixType == 0`).
     * Right badge: Replace `Rover:xx%` battery badge with a compact `"PHONE"` badge (`#1E3A5F`) so the operator never mistakes phone mode for Rover power telemetry.
   * **Row 2:** When `t?.isPhoneSource == true`:
     * Heading pill: `t.headingStatusLabel` (`"PHN CMP"` / `"PHN COG"` / `"PHN HDG ---"`) in Steel Cyan (`#0369A1` when valid, `#374151` when invalid).
     * Telemetry line: `"HDG:$hdgStr[${t.hdgSrcTag}] ${t.northReferenceLabel}"` (no fake `SSV`/`BL`/`Diff Age` fields). Keep existing `MAG!` amber badge when `t.magAnomaly == true`.
   * **Row 3:**
     * Keep `"NO BLE"` badge (`#374151`), switch `"POS"` pill to `"PHN POS"` in Dodger Blue (`#0284C7`), show live phone lat/lon and `"H:<alt>"` (or `"H:--"` when altitude unavailable).
2. **`MapParcelScreen.kt` (`GIS` Tab):**
   * When `t.isPhoneSource == true`:
     * **Accuracy Halo:** Translucent Dodger Blue circle (`Color(0x3338BDF8)` fill, `Color(0xFF38BDF8)` stroke, clamped `8f..160f` px radius scaled from `t.hAccM`).
     * **Position Marker:** Solid **Dodger Blue (`Color(0xFF38BDF8)`)** circle (`radius = 10f`, dark navy/white border) labeled **`"P"`** (replacing Rover's green `#00E676` `"R"`).
     * **No Dual-Antenna Crossbar:** Skip drawing the white dual-antenna crossbar when `t.isPhoneSource`.
     * **Heading Arrow:** Draw sky-blue (`Color(0xFF7DD3FC)`) forward heading arrow when `t.hdgValid`.
     * **Breadcrumbs:** Iterate `List<BreadcrumbPoint>` honoring `segmentBreak`; draw `isPhoneSource == true` segments in muted steel blue (`Color(0xFF60A5FA)`) and `ROVER_RTK` segments in cyan-mint (`Color(0xFF40FFD8)`).
     * **Center Button:** Display `"CTR P"` when `t.isPhoneSource`, `"CTR R"` when Rover RTK or offline.
     * **Permission Prompt Chip:** When disconnected, `offlinePhoneGpsEnabled == true`, and location permission is missing, show a compact `"Grant Phone GPS"` button in the top overlay bar.
3. **`GuidanceScreen.kt` (`NAV` Tab):**
   * Both Bullseye canvas and Log-Scale Triangle canvas: when `t.isPhoneSource == true`, render the live dot in **Dodger Blue (`Color(0xFF38BDF8)`)** with dark outline labeled **`"P"`** and matching forward heading arrow (replacing Rover's yellow `#FFEA00` `"R"`).
   * Add a subtle `"PHONE GPS (+/-Xm)"` pill in the top guidance summary strip whenever `t.isPhoneSource` so operator awareness of meter-level accuracy is constant.
   * Confirm existing `GeodesicNavEngine` line stakeout (`A -> B`, `A: HERE`, `A: DEED`, `SET A`, `SWAP A<->B`, `NEXT`/`PREV`) and `StakeoutAudioEngine` (`TTS` + `Geiger`) work seamlessly without duplicating nav math.
4. **`CompassLevelScreen.kt` (`CMP` Tab):**
   * When `t?.isPhoneSource == true`:
     * Feed the existing course-up compass bezel and 2D bubble level directly from `t.trueHdgDeg`, `t.beamPitchDeg`, and `t.beamRollDeg`.
     * Replace Rover dual-antenna baseline readout text with `"Phone Rotation Vector | Decl: +/-X.X deg | Mag Cal: HIGH/MED/LOW"`.
     * Keep BLE Rover calibration buttons (`TARE LEVEL`, `RESET TARE`, `CAL MAG`, `CANCEL CAL`) strictly disabled (`enabled = isConnected`).
5. **`WaypointFilesScreen.kt` (`WP`) & `PinSurveyScreen.kt` (`PIN`):**
   * **`WP` (`addDraftPointFromLiveTip()`):**
     * When `t.isPhoneSource`, record `posFix = "PHONE_GPS"` (explicitly distinguishing reconnaissance points from Rover `"SINGLE"` / `"RTK FIX"` points).
     * If operator note is blank, populate `"Phone GPS +/-X.Xm"` (unit-aware or meters) so exported CSV/GeoJSON/KML files preserve accuracy provenance.
     * Style the live capture button `"Add Phone GPS Pt"` in Dodger Blue when `isPhoneSource`.
   * **`PIN` (`PinSurveyScreen.kt`):**
     * **Hard Safety Lock:** Keep `START SURVEY` strictly gated on `isConnected` (`FicConnectionPhase.CONNECTED`). Never allow Phone GPS to insert records into `survey_logged_pins.csv` or the high-precision QC SQLite field book.
6. **`SettingsScreen.kt` (`Setup` Tab):**
   * Add a collapsible `"Offline Standalone Mode (Phone GPS & Compass)"` card containing:
     * Toggle: `Auto-Use Phone GPS When Offline` (`ON` default).
     * Runtime button: `Grant Location Permission` (shown when missing) + status indicator (`GRANTED` / `NOT GRANTED`).
     * Live diagnostics readout when active: `Source`, `Provider`, `Used SVs`, `hAcc`, `Heading Source (P-CMP / P-COG)`, `Declination (deg)`, and `Mag Accuracy`.

---

### Phase 3.5 -- Verification, Unit Tests & Physical Field Acceptance Gates (AUTOMATED GATES PASS -- `v0.5.22`)

#### 3.5.1 Automated JVM Unit Tests (`app/src/test/kotlin/com/rtkrover/mobile/` & `:fic-ble-sdk`)
Verified `44/44` passing (`0` failures, `0` errors, `0` skipped) via `./gradlew.bat :app:testDebugUnitTest :fic-ble-sdk:testDebugUnitTest --rerun-tasks`:
* **`DualSourceArbitrationTest`** (`3/3`): `shouldRunPhoneSensors()`, `shouldRunOfflineAudioForegroundService()`, `1.5 m` / `0.25 m` breadcrumb step filter, and `segmentBreak` across handovers.
* **`OfflinePermissionAndFgsTest`** (`4/4`): `locationRequiredPermissions()` and API-safe `resolveForegroundServiceTypeMask()`.
* **`PhoneHeadingMathTest`** (`6/6`): circular `sin`/`cos` EMA wrap across `359 <-> 1 deg`, flat-to-90 deg upright gimbal-safe projection, display-rotation remapping (`ROTATION_0/90/180/270`), declination wrap, `P-COG` hysteresis, and GPS-over-Fused/Network fix filtering.
* **`PhoneTelemetryMappingTest`** (`3/3`): `PHONE GPS` / `PHONE NO FIX` / `P-CMP` / `P-COG` labels, binary `0x81` decode preservation, and `buildDraftWaypointFromTelemetry()` (`PHONE_GPS` tagging).
* **Existing Regression Suites** (`28/28`): `FieldBookAndPhase28Test` (`4/4`), `GeodesicAndGisTest` (`13/13`), `RoverProtocolAndRtcmTest` (`4/4`), `MainScreenViewModelTest` (`2/2`), and `FicFrameCodecTest` (`5/5`).

#### 3.5.2 Build, Deployment & Security Gates (PASS)
* **`assembleDebug` + `testDebugUnitTest`:** `BUILD SUCCESSFUL` with `0` Kotlin errors and `0` compiler warnings (`versionCode = 31`, `versionName = "0.5.22"`).
* **USB APK Deployment:** `adb install -r` succeeded on Android hardware; `am start -W -n com.rtkrover.mobile/.MainActivity` launched cleanly (`Status: ok`, `0` `AndroidRuntime:E` crashes).
* **Security Gate (`RTK_Rover`):** Run `python scripts/check_secrets.py` confirming `[PASS] 100% CLEAN`.

#### 3.5.3 Physical Device Acceptance Gates (Samsung Galaxy S23 Ultra, Android 14+)
* **Gate O1 -- Cold Offline Launch (Airplane Mode + GPS ON):** Launch app with Rover powered OFF -> grant location permission -> verify Dodger Blue `PHONE GPS` header badge, Dodger Blue `"P"` dot + accuracy halo on GIS (no crossbar), blue `"P"` marker + live distance/bearing/offset on NAV, `A: HERE` and `CTR P` working, `CMP` live compass & bubble level working, `WP` draft capture tagged `PHONE_GPS`, and `PIN` `START SURVEY` locked disabled.
* **Gate O2 -- Background Battery & Pocketed Audio Policy:** With Audio OFF, background app -> verify Android status-bar location icon disappears immediately (listeners unregistered). Toggle Audio ON -> background and lock screen -> verify persistent `"RTK-Rover Offline Nav (Phone GPS)"` notification and continuous TTS/Geiger updates while walking -> toggle Audio OFF -> verify foreground service and location icon stop cleanly.
* **Gate O3 -- Seamless Bidirectional BLE Handover:** While walking in `PHONE_GPS` mode with blue breadcrumbs, power on Rover and connect BLE -> verify instant switch to green/yellow `"R"` (`RTK FIX`/`SINGLE`), phone GPS stops, and cyan-mint RTK breadcrumbs begin cleanly with zero jump line. Disconnect BLE -> verify immediate clean fallback to blue `"P"` with a fresh blue breadcrumb segment.
* **Gate O4 -- Android 14+ Location-Permission-Denied Safety:** Revoke/deny location permission -> connect to Rover over BLE and start NTRIP -> verify `RoverCompanionService` starts with zero `SecurityException` and BLE/NTRIP operate identically to `v0.5.18`.

---

## 4. Key Engineering Risks & Guardrails

| Risk / Edge Case | Impact if Unhandled | Plan 3 Guardrail |
| :--- | :--- | :--- |
| **QC Survey Data Contamination** | Meter-grade phone GPS mixed into cm-grade `survey_logged_pins.csv` | `PinSurveyScreen` (`PIN`) strictly locked to `FicConnectionPhase.CONNECTED`; `WP` draft captures explicitly tagged `posFix = "PHONE_GPS"` + `hAcc` note. |
| **Android 14+ FGS `SecurityException`** | App crash when starting `RoverCompanionService` without location permission | Conditionally OR `FOREGROUND_SERVICE_TYPE_LOCATION` in `startForeground()` only when `hasLocationPermission(context)` is `true` and offline audio location service is active. |
| **Upright-Phone Compass Gimbal Flip** | `180 deg` heading jump when operator tilts phone vertically while reading NAV/GIS | Use horizontal forward-vector projection (blending `+Y` flat to `-Z` upright) with display-rotation remapping and circular `sin`/`cos` EMA smoothing. |
| **Indoor / Cold-Start GNSS Delay** | Blank compass or frozen stale coordinates before first GPS lock | Emit `PHONE NO FIX` with live `P-CMP` heading & tilt immediately so `CMP` works indoors; clear stale `_roverTelemetry` on BLE disconnect. |
| **RTK <-> Phone Breadcrumb Spikes** | False `3-8 m` straight jump line drawn across GIS parcel map | Track `BreadcrumbPoint(isPhoneSource, segmentBreak)`, apply `1.5 m` phone step filter (`0.25 m` RTK), and emit `segmentBreak = true` + `bullseyeHysteresis.reset()` on every handover. |
| **Cellular / Offline Map Independence** | Blank GIS map in remote woodlots with no cell coverage | Zero Google Play Services dependency; phone GPS renders directly over `DARK_CAD`, cached `SAT`/`OSM` tiles, and local `.mbtiles` files. |
