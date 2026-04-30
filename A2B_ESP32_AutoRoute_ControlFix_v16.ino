/*
  ESP32 Agricultural A2B Multi-Waypoint Navigation Machine

  Libraries used exactly as requested:
  - WiFi
  - WebServer
  - Wire
  - SPI
  - SD
  - TinyGPSPlus
  - mcp_can
  - DFRobot_BMM150
  - math

  Hardware wiring:
  GPS UART2: RX=16, TX=17
  I2C: SDA=21, SCL=22
  SPI shared: SCK=18, MISO=19, MOSI=23
  MCP2515: CS=15, INT=4
  SD card: CS=5

  CAN TX:
  Left wheel  = 0x0CF1041E extended 29-bit
  Rotor       = 0x0CF1051E extended 29-bit
  Right wheel = 0x0CF1061E extended 29-bit

  Rotor logic:
  OFF     => 00 00 00 00 00 00 00 00
  ON FWD  => 28 0A 01 01 00 00 00 00
  ON REV  => 28 0A 01 02 00 00 00 00

  Important:
  - Feedback CAN IDs are placeholders. Update when your controller feedback frame is finalized.
  - Leaflet/Mapbox map tiles need internet on phone/laptop. If ESP32 is only AP without internet, map may not load.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <TinyGPSPlus.h>
#include <mcp_can.h>
#include <DFRobot_BMM150.h>
#include <math.h>

/* ===================== WIFI CONFIG ===================== */

const char *WIFI_AP_SSID = "A2B_MACHINE";
const char *WIFI_AP_PASS = "12345678";

/* Mobile hotspot / router WiFi. ESP32 will still keep its own AP ON as fallback. */
const char *WIFI_STA_SSID = "realme";
const char *WIFI_STA_PASS = "88555522";

const char *WIFI_HOSTNAME = "A2B_MACHINE";
static const uint32_t WIFI_STA_CONNECT_TIMEOUT_MS = 15000;

/* Put your Mapbox token here if you want satellite map. Keep blank for OpenStreetMap. */
const char *MAPBOX_TOKEN = "";

/* ===================== PIN CONFIG ===================== */

static const uint8_t PIN_SPI_SCK  = 18;
static const uint8_t PIN_SPI_MISO = 19;
static const uint8_t PIN_SPI_MOSI = 23;
static const uint8_t PIN_CAN_CS   = 15;
static const uint8_t PIN_CAN_INT  = 4;
static const uint8_t PIN_SD_CS    = 5;
static const uint8_t PIN_I2C_SDA  = 21;
static const uint8_t PIN_I2C_SCL  = 22;
static const uint8_t PIN_GPS_RX   = 16;
static const uint8_t PIN_GPS_TX   = 17;

static const uint32_t GPS_BAUD = 9600;
static const uint32_t GPS_RX_BUFFER_SIZE = 4096;
static const uint32_t GPS_STALE_MS = 3500;
static const uint32_t GPS_UART_RESTART_MS = 6000;

/* ===================== CAN CONFIG ===================== */

static const uint32_t CAN_ID_LEFT_TX  = 0x0CF1041EUL;
static const uint32_t CAN_ID_ROTOR_TX = 0x0CF1051EUL;
static const uint32_t CAN_ID_RIGHT_TX = 0x0CF1061EUL;

/* PLACEHOLDER feedback IDs. Replace with real feedback IDs and set this true. */
static const bool ENABLE_PLACEHOLDER_FEEDBACK_DECODE = false;
static const uint32_t CAN_ID_LEFT_FB_PLACEHOLDER  = 0x18FF0401UL;
static const uint32_t CAN_ID_RIGHT_FB_PLACEHOLDER = 0x18FF0601UL;

/* ===================== MACHINE CONFIG ===================== */

static const uint16_t WHEEL_MAX_RPM = 1300;
static const uint16_t ROTOR_FIXED_RPM = 2600;

static const float WAYPOINT_REACHED_M = 1.5f;

/* Auto route control tuned from the earlier working A-to-B code.
   Important change: ALIGN does NOT pivot left/right. It moves both wheels
   forward with progressive inner-wheel reduction, so the machine does not
   hunt left-right around the target heading. */
static const float ALIGN_HEADING_OK_DEG = 2.0f;
static const float DRIVE_REALIGN_DEG = 10.0f;
static const float LARGE_HEADING_ERR_DEG = 20.0f;
static const float AUTO_XTRACK_GAIN = 3.5f;
static const float AUTO_MAX_XTRACK_CORR_DEG = 20.0f;
static const float AUTO_K_HEADING_DRIVE = 2.8f;
static const float AUTO_K_HEADING_ALIGN = 3.0f;
static const int AUTO_TURN_SENSE = 1;
static const int AUTO_MAX_RPM = 900;
static const int AUTO_DRIVE_BASE_RPM = 900;
static const int AUTO_DRIVE_MIN_RPM = 420;
static const int AUTO_ALIGN_BASE_RPM = 420;
static const int AUTO_ALIGN_MIN_INNER_RPM = 55;
static const int AUTO_ALIGN_MAX_DIFF_RPM = 100;
static const int AUTO_NEAR_TARGET_RPM_1 = 250;
static const int AUTO_NEAR_TARGET_RPM_2 = 200;

static const uint32_t REMOTE_TIMEOUT_MS = 700;
static const uint32_t CAN_TX_PERIOD_MS = 100;
static const uint32_t LOG_PERIOD_MS = 500;
static const uint32_t LOG_FLUSH_PERIOD_MS = 3000;
static const uint32_t DEBUG_PRINT_PERIOD_MS = 1000;

static const uint8_t MAX_WAYPOINTS = 24;
static const uint8_t MAX_TRAIL = 100;

/* ===================== ENUMS ===================== */

enum RunState : uint8_t {
  ST_IDLE = 0,
  ST_ALIGN,
  ST_DRIVE,
  ST_ROUTE_DONE,
  ST_STOPPED,
  ST_ESTOP,
  ST_FAULT
};

enum DirectionCmd : uint8_t {
  CMD_STOP = 0,
  CMD_FWD  = 1,
  CMD_REV  = 2
};

/* ===================== DATA STRUCTS ===================== */

struct GeoPoint {
  double lat;
  double lon;
};

struct MachineState {
  RunState runState;
  char lastEvent[64];

  GeoPoint selfPos;
  GeoPoint pointA;
  GeoPoint pointB;
  GeoPoint waypoints[MAX_WAYPOINTS];
  uint8_t waypointCount;
  uint8_t currentTargetIndex;
  bool routeArmed;
  bool routeCompleted;
  GeoPoint routeStartPos;
  bool routeStartCaptured;

  GeoPoint trail[MAX_TRAIL];
  uint8_t trailCount;

  float distanceToTargetM;
  float desiredTrackDeg;
  float bearingToTargetDeg;
  float targetHeadingDeg;
  float headingDeg;
  float magRawHeadingDeg;
  float headingOffsetDeg;
  bool magInvertX;
  bool magInvertY;
  bool magSwapXY;
  float headingErrorDeg;
  float crossTrackErrorM;
  float routeProgressPct;

  uint16_t cmdLeftRpm;
  uint16_t cmdRightRpm;
  uint8_t cmdLeftDir;
  uint8_t cmdRightDir;

  uint16_t fbLeftRpm;
  uint16_t fbRightRpm;

  bool rotorEnable;
  uint8_t rotorDirRequest;
  uint16_t cmdRotorRpm;
  uint8_t cmdRotorDir;

  bool remoteMode;
  int remoteThrottlePct;
  int remoteSteerPct;
  uint32_t lastRemoteMs;
  bool remoteTimeoutActive;

  bool remoteDriveEnabled;
  int remoteMaxRpmForward;
  int remoteMaxRpmReverse;
  float remoteMinInnerRatioForward;
  float remoteMinInnerRatioReverse;
  float remoteSteerExpoForward;
  float remoteSteerExpoReverse;
  int remoteThrottleDeadbandPct;
  int remoteSteerDeadbandPct;
  bool remoteAllowPivotAtZeroThrottle;
  int remotePivotTurnRpm;

  bool gpsFix;
  uint32_t gpsSats;
  double gpsAlt;
  double gpsSpeed;
  uint32_t gpsChars;
  uint32_t gpsGoodSentences;
  uint32_t lastGpsPointMs;
  uint32_t gpsLocationAgeMs;
  uint32_t lastGpsByteMs;
  uint32_t gpsRestartCounter;
  bool gpsStale;

  float imuRoll;
  float imuPitch;
  float imuYaw;

  uint32_t logCounter;
  uint32_t logFailCounter;
  uint32_t canTxCounter;
  uint32_t canTxFailCounter;
  uint32_t canOkTxCounter;
  int lastCanTxStatus;
  uint32_t lastCanTxId;
  uint8_t canInitClockMHz;
};

struct StateSnapshot {
  MachineState s;
  uint32_t millisNow;
};

/* ===================== GLOBAL OBJECTS ===================== */

SemaphoreHandle_t stateMutex;
SemaphoreHandle_t spiMutex;
MachineState gState;

WebServer server(80);
TinyGPSPlus gps;
HardwareSerial GPSSerial(2);
MCP_CAN CAN0(PIN_CAN_CS);
DFRobot_BMM150_I2C bmm(&Wire, 0x13);

bool bmmReady = false;
bool sdReady = false;
bool canReady = false;
File logFile;

/* ===================== BASIC HELPERS ===================== */

static void initState() {
  memset(&gState, 0, sizeof(gState));
  gState.runState = ST_IDLE;
  strncpy(gState.lastEvent, "BOOT", sizeof(gState.lastEvent) - 1);
  gState.rotorDirRequest = CMD_FWD;
  gState.cmdRotorDir = CMD_STOP;
  gState.remoteTimeoutActive = true;
  gState.gpsLocationAgeMs = 999999;
  gState.lastGpsByteMs = 0;
  gState.gpsRestartCounter = 0;
  gState.gpsStale = true;
  gState.routeStartCaptured = false;
  gState.headingOffsetDeg = 0.0f;
  gState.magInvertX = false;
  gState.magInvertY = false;
  gState.magSwapXY = false;
  gState.lastCanTxStatus = -999;
  gState.canInitClockMHz = 0;
}

static const char *stateName(RunState st) {
  switch (st) {
    case ST_IDLE: return "ST_IDLE";
    case ST_ALIGN: return "ST_ALIGN";
    case ST_DRIVE: return "ST_DRIVE";
    case ST_ROUTE_DONE: return "ST_ROUTE_DONE";
    case ST_STOPPED: return "ST_STOPPED";
    case ST_ESTOP: return "ST_ESTOP";
    case ST_FAULT: return "ST_FAULT";
    default: return "UNKNOWN";
  }
}

static float degToRad(float d) { return d * PI / 180.0f; }
static float radToDeg(float r) { return r * 180.0f / PI; }

static float wrap360(float deg) {
  while (deg < 0.0f) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

static float angleError(float targetDeg, float currentDeg) {
  float e = targetDeg - currentDeg;
  while (e > 180.0f) e -= 360.0f;
  while (e < -180.0f) e += 360.0f;
  return e;
}

static double distanceMeters(const GeoPoint &a, const GeoPoint &b) {
  const double R = 6371000.0;
  double lat1 = degToRad(a.lat);
  double lat2 = degToRad(b.lat);
  double dlat = degToRad(b.lat - a.lat);
  double dlon = degToRad(b.lon - a.lon);
  double h = sin(dlat / 2.0) * sin(dlat / 2.0) + cos(lat1) * cos(lat2) * sin(dlon / 2.0) * sin(dlon / 2.0);
  return R * 2.0 * atan2(sqrt(h), sqrt(1.0 - h));
}

static float bearingDeg(const GeoPoint &a, const GeoPoint &b) {
  double lat1 = degToRad(a.lat);
  double lat2 = degToRad(b.lat);
  double dlon = degToRad(b.lon - a.lon);
  double y = sin(dlon) * cos(lat2);
  double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dlon);
  return wrap360(radToDeg(atan2(y, x)));
}

static float crossTrackErrorMeters(const GeoPoint &a, const GeoPoint &b, const GeoPoint &p) {
  if ((a.lat == b.lat) && (a.lon == b.lon)) return 0.0f;
  const double R = 6371000.0;
  double d13 = distanceMeters(a, p) / R;
  double brg13 = degToRad(bearingDeg(a, p));
  double brg12 = degToRad(bearingDeg(a, b));
  return (float)(asin(sin(d13) * sin(brg13 - brg12)) * R);
}

static void setEventLocked(const char *msg) {
  strncpy(gState.lastEvent, msg, sizeof(gState.lastEvent) - 1);
  gState.lastEvent[sizeof(gState.lastEvent) - 1] = '\0';
}

static StateSnapshot getSnapshot() {
  StateSnapshot snap;
  snap.millisNow = millis();
  memset(&snap.s, 0, sizeof(snap.s));
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    snap.s = gState;
    xSemaphoreGive(stateMutex);
  }
  return snap;
}

static void stopWheelsLocked() {
  gState.cmdLeftRpm = 0;
  gState.cmdRightRpm = 0;
  gState.cmdLeftDir = CMD_STOP;
  gState.cmdRightDir = CMD_STOP;
}

static void stopAllLocked() {
  stopWheelsLocked();
  gState.rotorEnable = false;
  gState.cmdRotorRpm = 0;
  gState.cmdRotorDir = CMD_STOP;
}

static void sanitizeRotorLocked() {
  if (gState.rotorEnable && gState.rotorDirRequest == CMD_FWD) {
    gState.cmdRotorRpm = ROTOR_FIXED_RPM;
    gState.cmdRotorDir = CMD_FWD;
  } else if (gState.rotorEnable && gState.rotorDirRequest == CMD_REV) {
    gState.cmdRotorRpm = ROTOR_FIXED_RPM;
    gState.cmdRotorDir = CMD_REV;
  } else {
    gState.cmdRotorRpm = 0;
    gState.cmdRotorDir = CMD_STOP;
  }
}

/* ===================== SENSOR + NAV ===================== */

static void readIMUPlaceholder() {
  /* Add your exact IMU library/register read here. Kept compile-safe. */
}

static void updateHeadingFromBMM150Locked() {
  if (!bmmReady) return;

  sBmm150MagData_t magData = bmm.getGeomagneticData();
  float mx = (float)magData.x;
  float my = (float)magData.y;

  if (gState.magSwapXY) { float t = mx; mx = my; my = t; }
  if (gState.magInvertX) mx = -mx;
  if (gState.magInvertY) my = -my;

  float rawHeading = wrap360(radToDeg(atan2(my, mx)));
  float corrected = wrap360(rawHeading + gState.headingOffsetDeg);

  gState.magRawHeadingDeg = rawHeading;

  if (gState.headingDeg <= 0.01f) {
    gState.headingDeg = corrected;
  } else {
    float err = angleError(corrected, gState.headingDeg);
    gState.headingDeg = wrap360(gState.headingDeg + (err * 0.25f));
  }
}

static void updateGpsLocked() {
  gState.gpsChars = gps.charsProcessed();
  gState.gpsGoodSentences = gps.passedChecksum();
  gState.gpsLocationAgeMs = gps.location.isValid() ? gps.location.age() : 999999;

  uint32_t now = millis();
  bool locationFresh = gps.location.isValid() && gps.location.age() < GPS_STALE_MS;
  bool serialFresh = (gState.lastGpsByteMs != 0) && ((now - gState.lastGpsByteMs) < GPS_UART_RESTART_MS);

  gState.gpsFix = locationFresh;
  gState.gpsStale = (!locationFresh || !serialFresh);
  gState.gpsSats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  gState.gpsAlt = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
  gState.gpsSpeed = gps.speed.isValid() ? gps.speed.kmph() : 0.0;

  if (locationFresh) {
    double newLat = gps.location.lat();
    double newLon = gps.location.lng();

    bool changed = (fabs(newLat - gState.selfPos.lat) > 0.00000005) ||
                   (fabs(newLon - gState.selfPos.lon) > 0.00000005);

    gState.selfPos.lat = newLat;
    gState.selfPos.lon = newLon;

    if (changed || gState.lastGpsPointMs == 0) {
      gState.lastGpsPointMs = now;
    }

    if (gState.trailCount == 0) {
      gState.trail[gState.trailCount] = gState.selfPos;
      gState.trailCount++;
    } else {
      GeoPoint last = gState.trail[gState.trailCount - 1];
      if (distanceMeters(last, gState.selfPos) > 0.5) {
        if (gState.trailCount < MAX_TRAIL) {
          gState.trail[gState.trailCount] = gState.selfPos;
          gState.trailCount++;
        } else {
          memmove(&gState.trail[0], &gState.trail[1], sizeof(GeoPoint) * (MAX_TRAIL - 1));
          gState.trail[MAX_TRAIL - 1] = gState.selfPos;
        }
      }
    }
  }
}
static void updateNavValuesLocked() {
  if (gState.waypointCount == 0 || gState.currentTargetIndex >= gState.waypointCount) {
    gState.distanceToTargetM = 0.0f;
    gState.routeProgressPct = gState.routeCompleted ? 100.0f : 0.0f;
    return;
  }

  gState.pointB = gState.waypoints[gState.currentTargetIndex];
  if (gState.currentTargetIndex == 0) {
    gState.pointA = gState.routeStartCaptured ? gState.routeStartPos : gState.selfPos;
  } else {
    gState.pointA = gState.waypoints[gState.currentTargetIndex - 1];
  }

  gState.distanceToTargetM = distanceMeters(gState.selfPos, gState.pointB);
  gState.desiredTrackDeg = bearingDeg(gState.pointA, gState.pointB);
  gState.bearingToTargetDeg = bearingDeg(gState.selfPos, gState.pointB);
  gState.crossTrackErrorM = crossTrackErrorMeters(gState.pointA, gState.pointB, gState.selfPos);

  if (gState.runState == ST_ALIGN) {
    /* During alignment, face the target directly. Do not use cross-track correction here. */
    gState.targetHeadingDeg = gState.bearingToTargetDeg;
  } else {
    /* Working logic from earlier A-to-B code: track heading is AB bearing corrected by cross-track. */
    float xcorr = constrain(-gState.crossTrackErrorM * AUTO_XTRACK_GAIN,
                            -AUTO_MAX_XTRACK_CORR_DEG,
                            AUTO_MAX_XTRACK_CORR_DEG);
    gState.targetHeadingDeg = wrap360(gState.desiredTrackDeg + xcorr);
  }
  gState.headingErrorDeg = angleError(gState.targetHeadingDeg, gState.headingDeg);

  if (gState.waypointCount > 0) {
    gState.routeProgressPct = constrain(((float)gState.currentTargetIndex / (float)gState.waypointCount) * 100.0f, 0.0f, 100.0f);
  }
}

static int clampiLocal(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float clampfLocal(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float applyDeadbandPctLocal(int val, int deadband) {
  if (abs(val) <= deadband) return 0.0f;
  return (float)val;
}

static float signedExpoLocal(float x, float expo) {
  float ax = fabs(x);
  float y = pow(ax, expo);
  return (x < 0.0f) ? -y : y;
}

/* ===================== CONTROL ===================== */

static void computeRemoteWheelsLocked() {
  gState.remoteTimeoutActive = false;  // Timeout removed as requested.

  if (!gState.remoteMode || !gState.remoteDriveEnabled || gState.runState == ST_ESTOP || gState.runState == ST_FAULT) {
    stopWheelsLocked();
    return;
  }

  float thr = applyDeadbandPctLocal(constrain(gState.remoteThrottlePct, -100, 100), gState.remoteThrottleDeadbandPct);
  float str = applyDeadbandPctLocal(constrain(gState.remoteSteerPct, -100, 100), gState.remoteSteerDeadbandPct);

  if (thr == 0.0f && str == 0.0f) {
    stopWheelsLocked();
    return;
  }

  if (thr == 0.0f && gState.remoteAllowPivotAtZeroThrottle && str != 0.0f) {
    int rpm = clampiLocal(gState.remotePivotTurnRpm, 0, (int)WHEEL_MAX_RPM);

    if (str > 0.0f) {
      gState.cmdLeftRpm = rpm;
      gState.cmdLeftDir = CMD_FWD;
      gState.cmdRightRpm = rpm;
      gState.cmdRightDir = CMD_REV;
    } else {
      gState.cmdLeftRpm = rpm;
      gState.cmdLeftDir = CMD_REV;
      gState.cmdRightRpm = rpm;
      gState.cmdRightDir = CMD_FWD;
    }
    return;
  }

  bool forwardMode = (thr >= 0.0f);
  int baseMaxRpm = forwardMode ? gState.remoteMaxRpmForward : gState.remoteMaxRpmReverse;
  float minInnerRatio = forwardMode ? gState.remoteMinInnerRatioForward : gState.remoteMinInnerRatioReverse;
  float steerExpo = forwardMode ? gState.remoteSteerExpoForward : gState.remoteSteerExpoReverse;

  baseMaxRpm = clampiLocal(baseMaxRpm, 0, (int)WHEEL_MAX_RPM);
  minInnerRatio = clampfLocal(minInnerRatio, 0.10f, 1.00f);
  steerExpo = clampfLocal(steerExpo, 1.00f, 4.00f);

  float thrNorm = fabs(thr) / 100.0f;
  float strNorm = fabs(str) / 100.0f;

  int baseRpm = (int)round((float)baseMaxRpm * thrNorm);

  float shapedSteer = signedExpoLocal(strNorm, steerExpo);
  float steerMag = clampfLocal(fabs(shapedSteer), 0.0f, 1.0f);

  float innerRatio = 1.0f - steerMag * (1.0f - minInnerRatio);
  innerRatio = clampfLocal(innerRatio, minInnerRatio, 1.0f);

  int outerRpm = baseRpm;
  int innerRpm = (int)round((float)baseRpm * innerRatio);

  int leftSigned = 0;
  int rightSigned = 0;

  if (str > 0.0f) {
    leftSigned = forwardMode ? outerRpm : -outerRpm;
    rightSigned = forwardMode ? innerRpm : -innerRpm;
  } else if (str < 0.0f) {
    leftSigned = forwardMode ? innerRpm : -innerRpm;
    rightSigned = forwardMode ? outerRpm : -outerRpm;
  } else {
    leftSigned = forwardMode ? baseRpm : -baseRpm;
    rightSigned = forwardMode ? baseRpm : -baseRpm;
  }

  if (leftSigned > 0) {
    gState.cmdLeftRpm = leftSigned;
    gState.cmdLeftDir = CMD_FWD;
  } else if (leftSigned < 0) {
    gState.cmdLeftRpm = -leftSigned;
    gState.cmdLeftDir = CMD_REV;
  } else {
    gState.cmdLeftRpm = 0;
    gState.cmdLeftDir = CMD_STOP;
  }

  if (rightSigned > 0) {
    gState.cmdRightRpm = rightSigned;
    gState.cmdRightDir = CMD_FWD;
  } else if (rightSigned < 0) {
    gState.cmdRightRpm = -rightSigned;
    gState.cmdRightDir = CMD_REV;
  } else {
    gState.cmdRightRpm = 0;
    gState.cmdRightDir = CMD_STOP;
  }
}


static void applyAutoDriveSignedLocked(int leftSignedRpm, int rightSignedRpm) {
  leftSignedRpm = clampiLocal(leftSignedRpm, -AUTO_MAX_RPM, AUTO_MAX_RPM);
  rightSignedRpm = clampiLocal(rightSignedRpm, -AUTO_MAX_RPM, AUTO_MAX_RPM);

  if (leftSignedRpm > 0) {
    gState.cmdLeftRpm = leftSignedRpm;
    gState.cmdLeftDir = CMD_FWD;
  } else if (leftSignedRpm < 0) {
    gState.cmdLeftRpm = -leftSignedRpm;
    gState.cmdLeftDir = CMD_REV;
  } else {
    gState.cmdLeftRpm = 0;
    gState.cmdLeftDir = CMD_STOP;
  }

  if (rightSignedRpm > 0) {
    gState.cmdRightRpm = rightSignedRpm;
    gState.cmdRightDir = CMD_FWD;
  } else if (rightSignedRpm < 0) {
    gState.cmdRightRpm = -rightSignedRpm;
    gState.cmdRightDir = CMD_REV;
  } else {
    gState.cmdRightRpm = 0;
    gState.cmdRightDir = CMD_STOP;
  }
}

static void controlAutoAlignForwardLocked() {
  float err = angleError(gState.bearingToTargetDeg, gState.headingDeg);
  gState.targetHeadingDeg = gState.bearingToTargetDeg;
  gState.headingErrorDeg = err;

  if (fabs(err) <= ALIGN_HEADING_OK_DEG) {
    gState.runState = ST_DRIVE;
    setEventLocked("ALIGN_OK_DRIVE");
    stopWheelsLocked();
    return;
  }

  int base = AUTO_ALIGN_BASE_RPM;
  int diff = (int)(AUTO_K_HEADING_ALIGN * fabs(err));
  diff = clampiLocal(diff, 0, AUTO_ALIGN_MAX_DIFF_RPM);

  int outer = base + diff / 2;
  int inner = base - diff;

  outer = clampiLocal(outer, AUTO_ALIGN_MIN_INNER_RPM, AUTO_MAX_RPM);
  inner = clampiLocal(inner, AUTO_ALIGN_MIN_INNER_RPM, AUTO_MAX_RPM);

  int turnDir = (err > 0.0f) ? 1 : -1;
  turnDir *= AUTO_TURN_SENSE;

  /* Forward differential alignment. No left/right reverse pivot. */
  if (turnDir > 0) {
    applyAutoDriveSignedLocked(inner, outer);
  } else {
    applyAutoDriveSignedLocked(outer, inner);
  }
}

static void controlAutoDriveLocked() {
  float err = gState.headingErrorDeg;

  if (fabs(err) > DRIVE_REALIGN_DEG) {
    gState.runState = ST_ALIGN;
    setEventLocked("AUTO_REALIGN");
    controlAutoAlignForwardLocked();
    return;
  }

  int base = AUTO_DRIVE_BASE_RPM;
  if (gState.distanceToTargetM < 8.0f) base = AUTO_NEAR_TARGET_RPM_1;
  if (gState.distanceToTargetM < 5.0f) base = AUTO_NEAR_TARGET_RPM_2;
  if (fabs(err) > LARGE_HEADING_ERR_DEG) base = AUTO_DRIVE_MIN_RPM;

  int diff = (int)(AUTO_K_HEADING_DRIVE * err);
  diff *= AUTO_TURN_SENSE;

  int left = base - diff;
  int right = base + diff;

  left = clampiLocal(left, AUTO_DRIVE_MIN_RPM, AUTO_MAX_RPM);
  right = clampiLocal(right, AUTO_DRIVE_MIN_RPM, AUTO_MAX_RPM);

  applyAutoDriveSignedLocked(left, right);
}


static void computeAutoWheelsLocked() {
  if (!gState.routeArmed || gState.waypointCount == 0 || !gState.gpsFix || gState.gpsStale) {
    stopWheelsLocked();
    return;
  }

  if (gState.currentTargetIndex >= gState.waypointCount) {
    stopWheelsLocked();
    gState.routeCompleted = true;
    gState.routeArmed = false;
    gState.runState = ST_ROUTE_DONE;
    return;
  }

  if (gState.distanceToTargetM <= WAYPOINT_REACHED_M) {
    gState.currentTargetIndex++;

    if (gState.currentTargetIndex >= gState.waypointCount) {
      stopWheelsLocked();
      gState.routeCompleted = true;
      gState.routeArmed = false;
      gState.runState = ST_ROUTE_DONE;
      gState.routeProgressPct = 100.0f;
      setEventLocked("ROUTE_DONE");
      return;
    }

    gState.runState = ST_ALIGN;
    setEventLocked("WAYPOINT_REACHED_NEXT_TARGET");
    stopWheelsLocked();
    return;
  }

  switch (gState.runState) {
    case ST_IDLE:
    case ST_STOPPED:
      stopWheelsLocked();
      break;

    case ST_ALIGN:
      controlAutoAlignForwardLocked();
      break;

    case ST_DRIVE:
      controlAutoDriveLocked();
      break;

    case ST_ROUTE_DONE:
    case ST_ESTOP:
    case ST_FAULT:
    default:
      stopWheelsLocked();
      break;
  }
}

/* ===================== CAN ===================== */

static bool canSendCommand(uint32_t canId, uint16_t rpm, uint8_t enable, uint8_t dir) {
  if (!canReady) {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
      gState.lastCanTxStatus = -1001;   // CAN not initialized
      gState.lastCanTxId = canId;
      gState.canTxFailCounter++;
      xSemaphoreGive(stateMutex);
    }
    return false;
  }

  uint8_t data[8];
  memset(data, 0, sizeof(data));

  data[0] = (uint8_t)(rpm & 0xFF);
  data[1] = (uint8_t)((rpm >> 8) & 0xFF);
  data[2] = enable ? 1 : 0;
  data[3] = dir & 0x03;

  byte rc = CAN_FAIL;

  if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    digitalWrite(PIN_SD_CS, HIGH);
    delayMicroseconds(5);

    for (uint8_t attempt = 0; attempt < 3; attempt++) {
      rc = CAN0.sendMsgBuf(canId, 1, 8, data);   // ext=1 for 29-bit CAN ID
      if (rc == CAN_OK) break;
      delayMicroseconds(700);
    }

    digitalWrite(PIN_CAN_CS, HIGH);
    xSemaphoreGive(spiMutex);
  } else {
    rc = CAN_FAILTX;
  }

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    gState.lastCanTxStatus = (int)rc;
    gState.lastCanTxId = canId;
    if (rc == CAN_OK) gState.canOkTxCounter++;
    else gState.canTxFailCounter++;
    xSemaphoreGive(stateMutex);
  }

  return (rc == CAN_OK);
}

static void decodeCanFeedback(uint32_t rxId, uint8_t len, uint8_t *buf) {
  if (!ENABLE_PLACEHOLDER_FEEDBACK_DECODE) return;
  if (len < 2) return;

  uint16_t rpm = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    if (rxId == CAN_ID_LEFT_FB_PLACEHOLDER) gState.fbLeftRpm = rpm;
    else if (rxId == CAN_ID_RIGHT_FB_PLACEHOLDER) gState.fbRightRpm = rpm;
    xSemaphoreGive(stateMutex);
  }
}

static void readCanFeedback() {
  if (!canReady) return;

  if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;

  digitalWrite(PIN_SD_CS, HIGH);
  delayMicroseconds(5);

  uint8_t guard = 0;
  while (CAN0.checkReceive() == CAN_MSGAVAIL && guard < 20) {
    long unsigned int rxId = 0;
    byte len = 0;
    byte buf[8];
    CAN0.readMsgBuf(&rxId, &len, buf);
    decodeCanFeedback((uint32_t)rxId, len, buf);
    guard++;
  }

  digitalWrite(PIN_CAN_CS, HIGH);
  xSemaphoreGive(spiMutex);
}

static bool initCAN() {
  pinMode(PIN_CAN_INT, INPUT_PULLUP);

  bool ok = false;
  uint8_t clockMHz = 0;

  if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    digitalWrite(PIN_SD_CS, HIGH);
    digitalWrite(PIN_CAN_CS, HIGH);
    delay(20);

    for (uint8_t i = 0; i < 3 && !ok; i++) {
      if (CAN0.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) == CAN_OK) {
        CAN0.setMode(MCP_NORMAL);
        ok = true;
        clockMHz = 8;
        Serial.println("CAN OK: MCP2515 8 MHz");
        break;
      }
      delay(50);
    }

    for (uint8_t i = 0; i < 3 && !ok; i++) {
      if (CAN0.begin(MCP_ANY, CAN_500KBPS, MCP_16MHZ) == CAN_OK) {
        CAN0.setMode(MCP_NORMAL);
        ok = true;
        clockMHz = 16;
        Serial.println("CAN OK: MCP2515 16 MHz");
        break;
      }
      delay(50);
    }

    digitalWrite(PIN_CAN_CS, HIGH);
    xSemaphoreGive(spiMutex);
  }

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    gState.canInitClockMHz = clockMHz;
    if (!ok) gState.lastCanTxStatus = -2001;
    xSemaphoreGive(stateMutex);
  }

  if (!ok) Serial.println("CAN FAIL: MCP2515 not initialized");
  return ok;
}

/* ===================== SD LOGGING ===================== */

static void openLogFile() {
  if (!sdReady) return;

  if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(200)) != pdTRUE) return;
  digitalWrite(PIN_CAN_CS, HIGH);
  delayMicroseconds(5);

  char filename[32];
  for (uint16_t i = 0; i < 1000; i++) {
    snprintf(filename, sizeof(filename), "/a2b_%03u.csv", i);
    if (!SD.exists(filename)) {
      logFile = SD.open(filename, FILE_WRITE);
      break;
    }
  }

  if (logFile) {
    logFile.println("seq,millis,state,event,self_lat,self_lon,target_index,target_lat,target_lon,distance_to_target,target_heading,current_heading,heading_error,cross_track_error,left_cmd_rpm,left_cmd_dir,right_cmd_rpm,right_cmd_dir,rotor_cmd_rpm,rotor_cmd_dir,left_fb_rpm,right_fb_rpm,gps_fix,sats,gps_speed,remote_mode,remote_timeout,remote_throttle,remote_steer");
    logFile.flush();
  }

  digitalWrite(PIN_SD_CS, HIGH);
  xSemaphoreGive(spiMutex);
}

static void logSnapshotCsv(const StateSnapshot &snap) {
  if (!sdReady || !logFile) return;

  String line;
  line.reserve(380);

  line += String(snap.s.logCounter + 1); line += ',';
  line += String(snap.millisNow); line += ',';
  line += stateName(snap.s.runState); line += ',';
  line += snap.s.lastEvent; line += ',';
  line += String(snap.s.selfPos.lat, 7); line += ',';
  line += String(snap.s.selfPos.lon, 7); line += ',';
  line += String(snap.s.currentTargetIndex); line += ',';
  line += String(snap.s.pointB.lat, 7); line += ',';
  line += String(snap.s.pointB.lon, 7); line += ',';
  line += String(snap.s.distanceToTargetM, 2); line += ',';
  line += String(snap.s.targetHeadingDeg, 2); line += ',';
  line += String(snap.s.headingDeg, 2); line += ',';
  line += String(snap.s.headingErrorDeg, 2); line += ',';
  line += String(snap.s.crossTrackErrorM, 2); line += ',';
  line += String(snap.s.cmdLeftRpm); line += ',';
  line += String(snap.s.cmdLeftDir); line += ',';
  line += String(snap.s.cmdRightRpm); line += ',';
  line += String(snap.s.cmdRightDir); line += ',';
  line += String(snap.s.cmdRotorRpm); line += ',';
  line += String(snap.s.cmdRotorDir); line += ',';
  line += String(snap.s.fbLeftRpm); line += ',';
  line += String(snap.s.fbRightRpm); line += ',';
  line += String(snap.s.gpsFix ? 1 : 0); line += ',';
  line += String(snap.s.gpsSats); line += ',';
  line += String(snap.s.gpsSpeed, 2); line += ',';
  line += String(snap.s.remoteMode ? 1 : 0); line += ',';
  line += String(snap.s.remoteTimeoutActive ? 1 : 0); line += ',';
  line += String(snap.s.remoteThrottlePct); line += ',';
  line += String(snap.s.remoteSteerPct);

  size_t written = 0;

  if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    digitalWrite(PIN_CAN_CS, HIGH);
    delayMicroseconds(5);
    written = logFile.println(line);
    digitalWrite(PIN_SD_CS, HIGH);
    xSemaphoreGive(spiMutex);
  }

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    if (written > 0) gState.logCounter++;
    else gState.logFailCounter++;
    xSemaphoreGive(stateMutex);
  }
}

/* ===================== WEB HTML ===================== */

static const char COMMON_HEAD[] PROGMEM = R"HTML(
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{font-family:Arial;margin:0;background:#101418;color:#e8eef5}header{padding:10px 14px;background:#18212b;display:flex;gap:12px;align-items:center;flex-wrap:wrap}a{color:#8dd3ff;text-decoration:none}.wrap{padding:12px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px}.card{background:#18212b;border:1px solid #2b3a4b;border-radius:12px;padding:12px}.btn{border:0;border-radius:10px;padding:12px 15px;margin:3px;background:#2d6cdf;color:white;font-weight:800;box-shadow:0 4px 0 rgba(0,0,0,.35),0 8px 16px rgba(0,0,0,.25);transition:transform .08s ease,filter .08s ease,box-shadow .08s ease;touch-action:manipulation;-webkit-tap-highlight-color:transparent}.btn:active,.btn.pressed{transform:translateY(3px) scale(.98);filter:brightness(1.25);box-shadow:0 1px 0 rgba(0,0,0,.4),0 0 0 3px rgba(141,211,255,.22)}.cmd-toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%);z-index:5000;background:rgba(16,24,32,.96);border:1px solid #5fb7ff;color:#e8f6ff;border-radius:999px;padding:10px 16px;font-weight:900;box-shadow:0 6px 24px rgba(0,0,0,.45);opacity:0;pointer-events:none;transition:opacity .12s ease}.cmd-toast.show{opacity:1}.danger{background:#d63d3d}.ok{background:#159957}.warn{background:#cc8b00}.dark{background:#364150}#map,#tmap{height:440px;border-radius:12px}.kv{display:grid;grid-template-columns:140px 1fr;gap:5px;font-size:14px}.mono{font-family:Consolas,monospace}.slider{width:100%}
</style>
<script>
(function(){
  function shortLabel(t){return (t||'Command').replace(/\s+/g,' ').trim().slice(0,28);}
  function showToast(txt){
    var el=document.getElementById('cmdToast');
    if(!el){el=document.createElement('div');el.id='cmdToast';el.className='cmd-toast';document.body.appendChild(el);}
    el.textContent=txt;
    el.classList.add('show');
    clearTimeout(window.__cmdToastTimer);
    window.__cmdToastTimer=setTimeout(function(){el.classList.remove('show');},650);
  }
  window.buttonFeel=function(btn,label){
    try{if(navigator.vibrate) navigator.vibrate(35);}catch(e){}
    if(btn){
      btn.classList.add('pressed');
      setTimeout(function(){btn.classList.remove('pressed');},140);
      showToast('✓ '+shortLabel(label||btn.textContent));
    }
  };
  document.addEventListener('click',function(e){
    var b=e.target.closest&&e.target.closest('button');
    if(b) window.buttonFeel(b,b.textContent);
  },true);
  document.addEventListener('touchstart',function(e){
    var b=e.target.closest&&e.target.closest('button');
    if(b){b.classList.add('pressed');}
  },{passive:true});
  document.addEventListener('touchend',function(e){
    var b=e.target.closest&&e.target.closest('button');
    if(b){setTimeout(function(){b.classList.remove('pressed');},120);}
  },{passive:true});
})();
</script>
)HTML";

static const char HOME_PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head><title>A2B Machine</title><meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{font-family:Arial;margin:0;background:#101418;color:#e8eef5}header{padding:10px 14px;background:#18212b;display:flex;gap:12px;align-items:center;flex-wrap:wrap}a{color:#8dd3ff;text-decoration:none}.home{padding:14px;display:grid;gap:12px}.home-card{background:#18212b;border:1px solid #2b3a4b;border-radius:14px;padding:16px}.biglink{display:block;background:#2d6cdf;color:#fff;text-align:center;padding:16px;border-radius:12px;margin:8px 0;font-weight:900}.smallnote{color:#aab7c4;line-height:1.5}.ipbox{font-family:Consolas,monospace;background:#0b141d;border-radius:10px;padding:10px;margin-top:8px;white-space:pre-wrap}
</style></head><body>
<header><b>A2B Machine</b><a href="/planner">Planner</a><a href="/remote">Remote</a><a href="/telemetry">Telemetry</a><a href="/api/status">Status JSON</a></header>
<div class="home">
  <div class="home-card">
    <h2>Web UI is running</h2>
    <div class="smallnote">Use this page first to confirm that the ESP32 web server is reachable. Planner and Telemetry maps need internet for online map tiles.</div>
    <a class="biglink" href="/planner">Open Planner</a>
    <a class="biglink" href="/remote">Open Remote Control</a>
    <a class="biglink" href="/telemetry">Open Telemetry</a>
  </div>
  <div class="home-card">
    <h3>Connection Help</h3>
    <div class="smallnote">
      If connected to ESP32 WiFi <b>A2B_MACHINE</b>, open: <b>http://192.168.4.1</b><br>
      If ESP32 is connected to your mobile hotspot, open the <b>STA IP</b> printed in Serial Monitor.
    </div>
    <div class="ipbox" id="ipbox">Loading...</div>
  </div>
</div>
<script>
async function load(){try{let s=await (await fetch('/api/status',{cache:'no-store'})).json();document.getElementById('ipbox').textContent='AP IP: '+s.apIp+'\nSTA IP: '+s.staIp+'\nSTA Connected: '+s.wifiStaConnected+'\nHostname: '+s.wifiHostname+'\nState: '+s.state+'\nEvent: '+s.event;}catch(e){document.getElementById('ipbox').textContent='Status fetch failed';}}
setInterval(load,1000);load();
</script></body></html>
)HTML";

static const char PLANNER_PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head><title>A2B Planner</title>%HEAD%<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" /><script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script></head><body>
<header><b>A2B Planner</b><a href="/planner">Planner</a><a href="/remote">Remote</a><a href="/telemetry">Telemetry</a><a href="/download">Download CSV</a></header>
<div class="wrap grid">
  <div class="card" style="grid-column:span 2"><div id="map"></div></div>
  <div class="card">
    <h3>Main Controls</h3>
    <button class="btn ok" onclick="api('/api/start')">Start Route</button>
    <button class="btn warn" onclick="api('/api/stop')">Stop</button>
    <button class="btn" onclick="api('/api/mode?m=remote')">Remote Mode</button>
    <button class="btn" onclick="api('/api/mode?m=auto')">Auto Mode</button>
    <button class="btn danger" onclick="api('/api/estop')">E-Stop</button>
    <button class="btn dark" onclick="api('/api/reset')">Reset</button>
    <h3>Heading Calibration</h3>
    <button class="btn dark" onclick="api('/api/heading/zero_to_target')">Set Heading = Target</button>
    <button class="btn dark" onclick="api('/api/heading/toggle?axis=x')">Invert Mag X</button>
    <button class="btn dark" onclick="api('/api/heading/toggle?axis=y')">Invert Mag Y</button>
    <button class="btn dark" onclick="api('/api/heading/toggle?axis=swap')">Swap X/Y</button>
    <h3>Route Builder</h3>
    <button class="btn dark" onclick="api('/api/route/clear')">Clear Route</button>
    <button class="btn dark" onclick="api('/api/trail/clear')">Clear Trail</button>
    <h3>Rotor Controls</h3>
    <p>Rotor fixed RPM: <b>2600</b></p>
    <button class="btn ok" onclick="api('/api/rotor/on')">Rotor ON</button>
    <button class="btn warn" onclick="api('/api/rotor/off')">Rotor OFF</button>
    <button class="btn" onclick="api('/api/rotor/dir?d=fwd')">FWD</button>
    <button class="btn" onclick="api('/api/rotor/dir?d=rev')">REV</button>
  </div>
  <div class="card"><h3>Safety / Status</h3><div id="safe" class="kv mono"></div></div>
  <div class="card"><h3>Debug Status</h3><div id="dbg" class="kv mono"></div></div>
</div>
<script>
let map=L.map('map').setView([18.52,73.85],18);
let token='%MAPBOX_TOKEN%';
if(token.length>10){L.tileLayer('https://api.mapbox.com/styles/v1/mapbox/satellite-streets-v12/tiles/256/{z}/{x}/{y}@2x?access_token='+token,{maxZoom:22}).addTo(map);}else{L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',{maxZoom:22}).addTo(map);}
let wpLayer=L.polyline([], {weight:4,color:'#ffffff'}).addTo(map), doneLayer=L.polyline([], {weight:5,color:'#21c45d'}).addTo(map), activeLayer=L.polyline([], {weight:5,color:'#ffd43b'}).addTo(map), trailLayer=L.polyline([], {weight:3,color:'#00d4ff'}).addTo(map), marker=L.marker([18.52,73.85]).addTo(map);
let wpMarkers=[];
function wpName(i){let s='';i++;while(i>0){let r=(i-1)%26;s=String.fromCharCode(65+r)+s;i=Math.floor((i-1)/26);}return s;}
function clearWpMarkers(){wpMarkers.forEach(m=>map.removeLayer(m));wpMarkers=[];}
function drawWaypoints(s){clearWpMarkers();let pts=s.waypoints.map(p=>[p.lat,p.lon]);wpLayer.setLatLngs(pts);let done=pts.slice(0,Math.min(s.currentTargetIndex+1,pts.length));doneLayer.setLatLngs(done);if(pts.length&&s.currentTargetIndex<pts.length){let activeStart=s.currentTargetIndex>0?pts[s.currentTargetIndex-1]:(s.self.lat&&s.self.lon?[s.self.lat,s.self.lon]:pts[0]);activeLayer.setLatLngs([activeStart,pts[s.currentTargetIndex]]);}else activeLayer.setLatLngs([]);s.waypoints.forEach((p,i)=>{let isTarget=i===s.currentTargetIndex&&!s.routeCompleted;let cls=isTarget?'background:#ffd43b;color:#000;border:2px solid #fff;':'background:#2d6cdf;color:#fff;border:2px solid #fff;';let icon=L.divIcon({className:'',html:`<div style="${cls}border-radius:50%;width:28px;height:28px;line-height:24px;text-align:center;font-weight:800;box-shadow:0 2px 8px #000">${wpName(i)}</div>`,iconSize:[28,28],iconAnchor:[14,14]});wpMarkers.push(L.marker([p.lat,p.lon],{icon}).addTo(map).bindTooltip(`${wpName(i)}${isTarget?' - Current Target':''}`));});}
map.on('click',e=>api(`/api/waypoint/add?lat=${e.latlng.lat}&lon=${e.latlng.lng}`));
async function api(u){await fetch(u);refresh();}
function kv(id,arr){document.getElementById(id).innerHTML=arr.map(x=>`<div>${x[0]}</div><div>${x[1]}</div>`).join('');}
async function refresh(){let s=await (await fetch('/api/status')).json();if(s.self.lat&&s.self.lon){marker.setLatLng([s.self.lat,s.self.lon]);map.panTo([s.self.lat,s.self.lon],{animate:false});}drawWaypoints(s);trailLayer.setLatLngs(s.trail.map(p=>[p.lat,p.lon]));kv('safe',[['State',s.state],['Event',s.event],['GPS',s.gpsFix?'FIX':'NO FIX'],['Sats',s.gpsSats],['GPS age',s.gpsLocationAgeMs],['Last GPS byte age',s.lastGpsByteAgeMs],['Last GPS point age',s.lastGpsPointAgeMs],['GPS stale',s.gpsStale],['GPS restarts',s.gpsRestartCounter],['Remote',s.remoteMode],['Timeout',s.remoteTimeoutActive],['Route armed',s.routeArmed],['Route done',s.routeCompleted],['Current Target',s.waypoints[s.currentTargetIndex]?wpName(s.currentTargetIndex):'-']]);kv('dbg',[['State',s.state],['Event',s.event],['Self',`${s.self.lat.toFixed(7)}, ${s.self.lon.toFixed(7)}`],['A',`${s.pointA.lat.toFixed(7)}, ${s.pointA.lon.toFixed(7)}`],['B',`${s.pointB.lat.toFixed(7)}, ${s.pointB.lon.toFixed(7)}`],['Dist->B',s.distanceToTargetM.toFixed(2)],['AB track',s.desiredTrackDeg.toFixed(2)],['Bearing->B',s.bearingToTargetDeg.toFixed(2)],['Target heading',s.targetHeadingDeg.toFixed(2)],['Heading',s.headingDeg.toFixed(2)],['Heading err',s.headingErrorDeg.toFixed(2)],['Xtrack',s.crossTrackErrorM.toFixed(2)],['CmdL',`${s.cmdLeftRpm} / ${s.cmdLeftDir}`],['CmdR',`${s.cmdRightRpm} / ${s.cmdRightDir}`],['FbL',s.fbLeftRpm],['FbR',s.fbRightRpm],['Log rows',s.logCounter],['Log fails',s.logFailCounter],['Rotor',`${s.cmdRotorRpm} / ${s.cmdRotorDir}`],['Rotor Enable',s.rotorEnable],['GPS chars',s.gpsChars],['GPS sentences',s.gpsGoodSentences],['Mag raw',s.magRawHeadingDeg.toFixed(2)],['Head offset',s.headingOffsetDeg.toFixed(2)],['Mag flags',`${s.magInvertX?'Xinv ':''}${s.magInvertY?'Yinv ':''}${s.magSwapXY?'Swap':''}`]]);}
setInterval(refresh,500);refresh();
</script></body></html>
)HTML";

static const char REMOTE_PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head><title>A2B Remote</title>%HEAD%
<style>
.joy-row{display:flex;justify-content:space-around;align-items:center;gap:14px;padding:10px 0;flex-wrap:wrap}
.joy-wrap{display:flex;flex-direction:column;align-items:center;gap:6px}
.joy-label{font-size:13px;color:#c8d4df;font-weight:700}
.joy-val{font-size:14px;color:#4fc3f7;font-weight:800;min-width:90px;text-align:center}
canvas.joystick{border-radius:50%;touch-action:none;cursor:grab;display:block;background:#0d1b2a;box-shadow:0 4px 18px rgba(0,0,0,.35)}
.remote-help{font-size:13px;color:#aab7c4;line-height:1.45}
@media(max-width:520px){canvas.joystick{width:130px;height:130px}.joy-row{gap:8px}}
</style>
</head><body>
<header><b>A2B Remote</b><a href="/planner">Planner</a><a href="/remote">Remote</a><a href="/telemetry">Telemetry</a></header>
<div class="wrap grid">
  <div class="card">
    <h3>Remote Drive</h3>
    <div class="remote-help">Dedicated remote page for wheels only. Rotor is controlled from the Planner page.</div>
    <button class="btn ok" onclick="setMode(1)">Enable Remote</button>
    <button class="btn" onclick="setMode(0)">Back to Auto</button>
    <button class="btn warn" onclick="remoteStop()">Remote Stop</button>
  </div>

  <div class="card" style="grid-column:span 2">
    <h3>Joystick Control</h3>
    <div class="remote-help">Left joystick: Forward / Reverse | Right joystick: Turn Left / Right</div>
    <div class="joy-row">
      <div class="joy-wrap">
        <div class="joy-label">Throttle</div>
        <canvas class="joystick" id="joyL" width="150" height="150"></canvas>
        <div class="joy-val" id="joyLVal">Thr: 0</div>
      </div>
      <div class="joy-wrap">
        <div class="joy-label">Steering</div>
        <canvas class="joystick" id="joyR" width="150" height="150"></canvas>
        <div class="joy-val" id="joyRVal">Str: 0</div>
      </div>
    </div>
  </div>

  <div class="card" style="grid-column:span 2">
    <h3>Remote Tuning</h3>
    <div class="remote-help">Progressive turning: only reduces the inner wheel while moving. No instant inner-wheel reverse unless pivot is enabled at zero throttle.</div>
    <label>Max RPM Forward: <span id="maxRpmFwdVal">180</span></label><input class="slider" id="maxRpmFwd" type="range" min="50" max="1300" value="180">
    <label>Max RPM Reverse: <span id="maxRpmRevVal">140</span></label><input class="slider" id="maxRpmRev" type="range" min="50" max="1300" value="140">
    <label>Min Inner Ratio Forward: <span id="minInnerFwdVal">0.45</span></label><input class="slider" id="minInnerFwd" type="range" min="10" max="100" value="45">
    <label>Min Inner Ratio Reverse: <span id="minInnerRevVal">0.60</span></label><input class="slider" id="minInnerRev" type="range" min="10" max="100" value="60">
    <label>Steer Expo Forward: <span id="expoFwdVal">1.60</span></label><input class="slider" id="expoFwd" type="range" min="10" max="40" value="16">
    <label>Steer Expo Reverse: <span id="expoRevVal">1.80</span></label><input class="slider" id="expoRev" type="range" min="10" max="40" value="18">
    <label>Throttle Deadband %: <span id="thDbVal">5</span></label><input class="slider" id="thDb" type="range" min="0" max="30" value="5">
    <label>Steer Deadband %: <span id="stDbVal">5</span></label><input class="slider" id="stDb" type="range" min="0" max="30" value="5">
    <label><input id="pivotEnable" type="checkbox"> Allow pivot at zero throttle</label>
    <label>Pivot Turn RPM: <span id="pivotRpmVal">90</span></label><input class="slider" id="pivotRpm" type="range" min="40" max="400" value="90">
  </div>

  <div class="card"><h3>Status</h3><div id="stat" class="kv mono"></div></div>
  <div class="card"><h3>Safety</h3><div id="remoteSafety" class="remote-help">Loading...</div></div>
</div>

<script>
function makeJoystick(canvasId, axis){
  var cv=document.getElementById(canvasId);
  var ctx=cv.getContext('2d');
  var R=cv.width/2, knobR=27;
  var dx=0, dy=0;
  var activePointerId=null;

  function draw(){
    ctx.clearRect(0,0,cv.width,cv.height);

    ctx.beginPath();
    ctx.arc(R,R,R-5,0,Math.PI*2);
    ctx.fillStyle='#0d1b2a';
    ctx.fill();
    ctx.strokeStyle='#2a4a6b';
    ctx.lineWidth=2;
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(R,12); ctx.lineTo(R,cv.height-12);
    ctx.moveTo(12,R); ctx.lineTo(cv.width-12,R);
    ctx.strokeStyle='rgba(116,157,196,.35)';
    ctx.lineWidth=1;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(R,R,3,0,Math.PI*2);
    ctx.fillStyle='#2a4a6b';
    ctx.fill();

    ctx.beginPath();
    ctx.arc(R+dx,R+dy,knobR,0,Math.PI*2);
    var g=ctx.createRadialGradient(R+dx-5,R+dy-5,2,R+dx,R+dy,knobR);
    g.addColorStop(0,activePointerId!==null?'#29b6f6':'#1976d2');
    g.addColorStop(1,activePointerId!==null?'#0277bd':'#0d47a1');
    ctx.fillStyle=g;
    ctx.fill();
    ctx.strokeStyle='rgba(255,255,255,.65)';
    ctx.lineWidth=1;
    ctx.stroke();
  }

  function getVal(){
    var max=R-knobR;
    if(axis==='y') return -Math.round(dy/max*100);
    return Math.round(dx/max*100);
  }

  function updatePos(clientX,clientY){
    var rect=cv.getBoundingClientRect();
    var nx=clientX-rect.left-R;
    var ny=clientY-rect.top-R;

    if(axis==='x') ny=0;
    if(axis==='y') nx=0;

    var dist=Math.sqrt(nx*nx+ny*ny);
    var max=R-knobR;
    if(dist>max){
      nx=nx/dist*max;
      ny=ny/dist*max;
    }

    dx=nx;
    dy=ny;
    draw();
  }

  function release(pointerId){
    if(pointerId!==activePointerId) return;
    activePointerId=null;
    dx=0;
    dy=0;
    draw();
    sendWheel();
  }

  cv.addEventListener('pointerdown',function(e){
    e.preventDefault();
    activePointerId=e.pointerId;
    cv.setPointerCapture(activePointerId);
    updatePos(e.clientX,e.clientY);
    sendWheel();
  });

  cv.addEventListener('pointermove',function(e){
    if(e.pointerId===activePointerId){
      e.preventDefault();
      updatePos(e.clientX,e.clientY);
    }
  });

  cv.addEventListener('pointerup',function(e){release(e.pointerId);});
  cv.addEventListener('pointercancel',function(e){release(e.pointerId);});
  cv.addEventListener('lostpointercapture',function(e){release(e.pointerId);});

  draw();
  return {getVal:getVal};
}

var joyL=makeJoystick('joyL','y');
var joyR=makeJoystick('joyR','x');
var lastSentT=999, lastSentS=999;
const maxRpmFwd=document.getElementById('maxRpmFwd');
const maxRpmRev=document.getElementById('maxRpmRev');
const minInnerFwd=document.getElementById('minInnerFwd');
const minInnerRev=document.getElementById('minInnerRev');
const expoFwd=document.getElementById('expoFwd');
const expoRev=document.getElementById('expoRev');
const thDb=document.getElementById('thDb');
const stDb=document.getElementById('stDb');
const pivotEnable=document.getElementById('pivotEnable');
const pivotRpm=document.getElementById('pivotRpm');
function updateTuneLabels(){
  document.getElementById('maxRpmFwdVal').innerText=maxRpmFwd.value;
  document.getElementById('maxRpmRevVal').innerText=maxRpmRev.value;
  document.getElementById('minInnerFwdVal').innerText=(minInnerFwd.value/100).toFixed(2);
  document.getElementById('minInnerRevVal').innerText=(minInnerRev.value/100).toFixed(2);
  document.getElementById('expoFwdVal').innerText=(expoFwd.value/10).toFixed(2);
  document.getElementById('expoRevVal').innerText=(expoRev.value/10).toFixed(2);
  document.getElementById('thDbVal').innerText=thDb.value;
  document.getElementById('stDbVal').innerText=stDb.value;
  document.getElementById('pivotRpmVal').innerText=pivotRpm.value;
}
[maxRpmFwd,maxRpmRev,minInnerFwd,minInnerRev,expoFwd,expoRev,thDb,stDb,pivotRpm].forEach(function(el){el.addEventListener('input',updateTuneLabels);});
updateTuneLabels();

async function api(u){
  try{await fetch(u);}catch(e){}
  refresh();
}

function setMode(v){
  api(v?'/api/mode?m=remote':'/api/mode?m=auto');
}

function sendWheel(){
  var t=joyL.getVal();
  var s=joyR.getVal();
  document.getElementById('joyLVal').innerText='Thr: '+t;
  document.getElementById('joyRVal').innerText='Str: '+s;
  lastSentT=t; lastSentS=s;
  var url='/api/remote?throttle='+t+'&steer='+s+
    '&maxrpmfwd='+maxRpmFwd.value+
    '&maxrpmrev='+maxRpmRev.value+
    '&mininnerfwd='+(minInnerFwd.value/100)+
    '&mininnerrev='+(minInnerRev.value/100)+
    '&expofwd='+(expoFwd.value/10)+
    '&exporev='+(expoRev.value/10)+
    '&thdb='+thDb.value+
    '&stdb='+stDb.value+
    '&pivotenable='+(pivotEnable.checked?1:0)+
    '&pivotrpm='+pivotRpm.value;
  fetch(url).catch(function(){});
}

function remoteStop(){
  fetch('/api/remote/stop').catch(function(){});
  document.getElementById('joyLVal').innerText='Thr: 0';
  document.getElementById('joyRVal').innerText='Str: 0';
  refresh();
}

function kv(id,arr){
  document.getElementById(id).innerHTML=arr.map(x=>`<div>${x[0]}</div><div>${x[1]}</div>`).join('');
}

async function refresh(){
  try{
    let s=await (await fetch('/api/status')).json();
    kv('stat',[
      ['State',s.state],
      ['Remote Mode',s.remoteMode?'YES':'NO'],
      ['Drive Enabled',s.remoteDriveEnabled?'YES':'NO'],
      ['Last Cmd Age',s.lastRemoteAgeMs+' ms'],
      ['Throttle',s.remoteThrottlePct],
      ['Steer',s.remoteSteerPct],
      ['CmdL',`${s.cmdLeftRpm}/${s.cmdLeftDir}`],
      ['CmdR',`${s.cmdRightRpm}/${s.cmdRightDir}`],
      ['Rotor',`${s.cmdRotorRpm}/${s.cmdRotorDir}`],
      ['Max F/R',`${s.remoteMaxRpmForward}/${s.remoteMaxRpmReverse}`],
      ['Inner F/R',`${s.remoteMinInnerRatioForward}/${s.remoteMinInnerRatioReverse}`],
      ['Expo F/R',`${s.remoteSteerExpoForward}/${s.remoteSteerExpoReverse}`]
    ]);
    document.getElementById('remoteSafety').innerText = s.remoteDriveEnabled
      ? 'Remote drive enabled. Progressive wheel control active.'
      : 'Remote drive stopped. Wheels are commanded STOP.';
  }catch(e){}
}

// Send live control every 120 ms while page is open.
// Timeout stop is intentionally not used; joystick release sends zero immediately.
setInterval(sendWheel,120);
setInterval(refresh,250);
refresh();
</script></body></html>
)HTML";

static const char TELEMETRY_PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head><title>A2B Telemetry</title>%HEAD%<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" /><script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>
:root{--bg:#0c1219;--panel:#141f2a;--panel2:#0d1620;--line:#2b4158;--blue:#83c8ff;--green:#24e36c;--yellow:#ffd43b;--red:#ff4d4d;--cyan:#20d5ff}
body{background:var(--bg);color:#eef6ff}
.tele-wrap{padding:10px;display:grid;grid-template-columns:1fr;gap:10px}
.tele-card{background:var(--panel);border:1px solid var(--line);border-radius:18px;padding:14px;box-shadow:0 4px 18px rgba(0,0,0,.25)}
.tele-title{color:var(--blue);font-weight:900;font-size:22px;letter-spacing:1px;margin:2px 0 14px}
.metric-grid{display:grid;grid-template-columns:repeat(5,1fr);gap:12px}
.metric{background:#0b141d;border:1px solid #2b4158;border-radius:12px;min-height:92px;display:flex;flex-direction:column;align-items:center;justify-content:center;text-align:center}
.metric .v{font-size:34px;font-weight:900;line-height:1;color:#fff;text-shadow:0 0 4px #4a7fff}
.metric .l{font-size:16px;color:#9ec6ed;letter-spacing:1.5px;margin-top:8px;text-transform:uppercase}
.diag{display:grid;grid-template-columns:200px 1fr;gap:8px;font-family:Consolas,monospace;font-size:16px;margin-top:16px}
.diag .k{color:#9ec6ed}.diag .v{font-weight:900;color:#fff}.good{color:var(--green)!important}.bad{color:var(--red)!important}.warntext{color:var(--yellow)!important}
.bar-wrap{margin-top:14px;color:#9ec6ed;font-size:16px}.bar{height:8px;border-radius:20px;background:#203244;overflow:hidden;margin-top:7px}.fill{height:100%;border-radius:20px;width:0%}.blue{background:#4a7fff}.greenbar{background:#2bd36b}.yellowbar{background:#ffd43b}
.map-wrap{position:relative;height:470px;border-radius:18px;overflow:hidden;background:#172840;border:1px solid #2b4158}
#tmap{height:100%;width:100%;border-radius:18px;background:#172840}
.map-status{position:absolute;left:12px;right:12px;bottom:12px;z-index:700;background:rgba(11,20,29,.92);border:1px solid #2b4158;border-radius:10px;padding:8px 12px;display:flex;align-items:center;justify-content:space-between;gap:10px;font-size:18px;font-weight:900}
.map-status .left{display:flex;gap:22px;align-items:center;flex-wrap:wrap}.fix{color:var(--green)}.nofix{color:var(--red)}.state-badge{color:var(--green);font-family:Consolas,monospace}
.route-grid-note{background-image:linear-gradient(rgba(255,255,255,.06) 1px,transparent 1px),linear-gradient(90deg,rgba(255,255,255,.06) 1px,transparent 1px);background-size:64px 64px}
.leaflet-control-attribution{display:none}
@media(max-width:820px){.metric-grid{grid-template-columns:repeat(2,1fr)}.metric .v{font-size:30px}.map-wrap{height:420px}.diag{grid-template-columns:150px 1fr;font-size:14px}.tele-title{font-size:20px}.map-status{font-size:14px}.map-status .left{gap:10px}}
@media(max-width:430px){header{font-size:14px;padding:8px}.tele-wrap{padding:6px}.tele-card{padding:10px;border-radius:14px}.metric-grid{grid-template-columns:repeat(2,1fr);gap:8px}.metric{min-height:78px}.metric .v{font-size:26px}.metric .l{font-size:12px}.map-wrap{height:360px}.diag{grid-template-columns:135px 1fr;font-size:13px}.bar-wrap{font-size:13px}.tele-title{font-size:18px}.map-status{font-size:12px;padding:7px}}
</style>
</head><body>
<header><b>A2B Telemetry</b><a href="/planner">Planner</a><a href="/remote">Remote</a><a href="/telemetry">Telemetry</a></header>
<div class="tele-wrap">

  <section class="tele-card">
    <div class="tele-title">LIVE TELEMETRY</div>
    <div class="metric-grid">
      <div class="metric"><div class="v" id="mHeading">0.0°</div><div class="l">Heading</div></div>
      <div class="metric"><div class="v" id="mDist">0.0 m</div><div class="l">Dist → Target</div></div>
      <div class="metric"><div class="v" id="mLeft">0</div><div class="l">Left RPM</div></div>
      <div class="metric"><div class="v" id="mRight">0</div><div class="l">Right RPM</div></div>
      <div class="metric"><div class="v" id="mRotor">0</div><div class="l">Rotor RPM</div></div>
      <div class="metric"><div class="v" id="mLogs">0</div><div class="l">Log Rows</div></div>
      <div class="metric"><div class="v" id="mMode">AUTO</div><div class="l">Mode</div></div>
      <div class="metric"><div class="v" id="mTarget">-</div><div class="l">Target</div></div>
      <div class="metric"><div class="v" id="mSpeed">0.0</div><div class="l">km/h</div></div>
      <div class="metric"><div class="v" id="mSats">0</div><div class="l">Satellites</div></div>
    </div>

    <div class="diag">
      <div class="k">GPS Location Age</div><div class="v" id="dGpsLoc">-</div>
      <div class="k">Last Byte Age</div><div class="v" id="dByte">-</div>
      <div class="k">Last Point Age</div><div class="v" id="dPoint">-</div>
      <div class="k">GPS Stale</div><div class="v" id="dStale">-</div>
      <div class="k">GPS Restarts</div><div class="v" id="dRestart">-</div>
      <div class="k">Route State</div><div class="v" id="dState">-</div>
      <div class="k">Event</div><div class="v" id="dEvent">-</div>
    </div>

    <div class="bar-wrap">Left Wheel RPM (max 1300)<div class="bar"><div class="fill blue" id="barLeft"></div></div></div>
    <div class="bar-wrap">Right Wheel RPM (max 1300)<div class="bar"><div class="fill greenbar" id="barRight"></div></div></div>
    <div class="bar-wrap">Rotor RPM (max 2600)<div class="bar"><div class="fill yellowbar" id="barRotor"></div></div></div>
  </section>

  <section class="tele-card">
    <div class="tele-title">LIVE POSITION MAP</div>
    <div class="map-wrap route-grid-note">
      <div id="tmap"></div>
      <div class="map-status">
        <div class="left">
          <span id="mapFix" class="fix">● GPS FIX</span>
          <span>Sats: <span id="mapSats">0</span></span>
          <span>Speed: <span id="mapSpeed">0.0</span> km/h</span>
        </div>
        <span class="state-badge" id="mapState">ST_IDLE</span>
      </div>
    </div>
  </section>

</div>

<script>
let token='%MAPBOX_TOKEN%';
let map=L.map('tmap',{zoomControl:false}).setView([18.52,73.85],18);
if(token.length>10){
  L.tileLayer('https://api.mapbox.com/styles/v1/mapbox/satellite-streets-v12/tiles/256/{z}/{x}/{y}@2x?access_token='+token,{maxZoom:22}).addTo(map);
}else{
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',{maxZoom:22}).addTo(map);
}
let machineIcon=L.divIcon({className:'',html:'<div style="background:#20d5ff;border:5px solid #dff9ff;border-radius:50%;width:22px;height:22px;box-shadow:0 0 12px #20d5ff"></div>',iconSize:[32,32],iconAnchor:[16,16]});
let marker=L.marker([18.52,73.85],{icon:machineIcon}).addTo(map);
let trail=L.polyline([],{weight:4,color:'#20d5ff'}).addTo(map);
let fullRoute=L.polyline([],{weight:3,color:'#3d74d8'}).addTo(map);
let doneRoute=L.polyline([],{weight:5,color:'#24e36c'}).addTo(map);
let activeRoute=L.polyline([],{weight:5,color:'#ffd43b'}).addTo(map);
let wpMarkers=[];
let firstFix=true;

function wpName(i){let s='';i++;while(i>0){let r=(i-1)%26;s=String.fromCharCode(65+r)+s;i=Math.floor((i-1)/26);}return s;}
function pct(v,maxv){v=Math.max(0,Math.min(maxv,Number(v)||0));return (v*100/maxv).toFixed(1)+'%';}
function setText(id,v){let e=document.getElementById(id); if(e) e.textContent=v;}
function setClass(id,cls){let e=document.getElementById(id); if(e) e.className=cls;}

function drawWp(s){
  wpMarkers.forEach(m=>map.removeLayer(m)); wpMarkers=[];
  let pts=s.waypoints.map(p=>[p.lat,p.lon]);
  fullRoute.setLatLngs(pts);

  let done=[];
  if(pts.length && s.currentTargetIndex>0) done=pts.slice(0, Math.min(s.currentTargetIndex+1, pts.length));
  doneRoute.setLatLngs(done);

  if(pts.length && s.currentTargetIndex<pts.length){
    let activeStart=s.currentTargetIndex>0 ? pts[s.currentTargetIndex-1] : ((s.self.lat&&s.self.lon)?[s.self.lat,s.self.lon]:pts[0]);
    activeRoute.setLatLngs([activeStart, pts[s.currentTargetIndex]]);
  } else {
    activeRoute.setLatLngs([]);
  }

  s.waypoints.forEach((p,i)=>{
    let isTarget=i===s.currentTargetIndex && !s.routeCompleted;
    let bg=isTarget?'#ffd43b':'#3d74d8';
    let fg=isTarget?'#000':'#fff';
    let pulse=isTarget?'box-shadow:0 0 0 5px rgba(255,212,59,.25),0 2px 8px #000;':'box-shadow:0 2px 8px #000;';
    let icon=L.divIcon({className:'',html:`<div style="background:${bg};color:${fg};border:3px solid #fff;border-radius:50%;width:34px;height:34px;line-height:28px;text-align:center;font-weight:900;font-size:17px;${pulse}">${wpName(i)}</div>`,iconSize:[34,34],iconAnchor:[17,17]});
    wpMarkers.push(L.marker([p.lat,p.lon],{icon}).addTo(map).bindTooltip(`${wpName(i)}${isTarget?' - Current Target':''}`));
  });
}

async function refresh(){
  try{
    let s=await (await fetch('/api/status',{cache:'no-store'})).json();

    setText('mHeading',(Number(s.headingDeg)||0).toFixed(1)+'°');
    setText('mDist',(Number(s.distanceToTargetM)||0).toFixed(1)+' m');
    setText('mLeft',s.cmdLeftRpm);
    setText('mRight',s.cmdRightRpm);
    setText('mRotor',s.cmdRotorRpm);
    setText('mLogs',s.logCounter);
    setText('mMode',s.remoteMode?'REMOTE':'AUTO');
    setText('mTarget',s.waypoints[s.currentTargetIndex]?wpName(s.currentTargetIndex):'-');
    setText('mSpeed',(Number(s.gpsSpeed)||0).toFixed(1));
    setText('mSats',s.gpsSats);

    setText('dGpsLoc',s.gpsLocationAgeMs+' ms');
    setText('dByte',s.lastGpsByteAgeMs+' ms');
    setText('dPoint',s.lastGpsPointAgeMs+' ms');
    setText('dStale',String(s.gpsStale));
    setText('dRestart',s.gpsRestartCounter);
    setText('dState',s.state);
    setText('dEvent',s.event);

    setClass('dStale',s.gpsStale?'v bad':'v good');
    setClass('mapFix',s.gpsFix?'fix':'nofix');
    setText('mapFix',s.gpsFix?'● GPS FIX':'● NO GPS');
    setText('mapSats',s.gpsSats);
    setText('mapSpeed',(Number(s.gpsSpeed)||0).toFixed(1));
    setText('mapState',s.state);

    document.getElementById('barLeft').style.width=pct(s.cmdLeftRpm,1300);
    document.getElementById('barRight').style.width=pct(s.cmdRightRpm,1300);
    document.getElementById('barRotor').style.width=pct(s.cmdRotorRpm,2600);

    if(s.self.lat && s.self.lon){
      marker.setLatLng([s.self.lat,s.self.lon]);
      if(firstFix){map.setView([s.self.lat,s.self.lon],18); firstFix=false;}
    }
    trail.setLatLngs(s.trail.map(p=>[p.lat,p.lon]));
    drawWp(s);
  }catch(e){
    setText('dEvent','Telemetry fetch failed');
  }
}
setInterval(refresh,500);
refresh();
</script></body></html>
)HTML";

static String injectPage(const char *page) {
  String html = FPSTR(page);
  html.replace("%HEAD%", FPSTR(COMMON_HEAD));
  html.replace("%MAPBOX_TOKEN%", MAPBOX_TOKEN);
  return html;
}

/* ===================== JSON STATUS ===================== */

static void appendPointJson(String &out, const GeoPoint &p) {
  out += "{\"lat\":";
  out += String(p.lat, 7);
  out += ",\"lon\":";
  out += String(p.lon, 7);
  out += "}";
}

static void appendBoolJson(String &out, bool v) {
  out += v ? "true" : "false";
}

static void appendEscapedString(String &out, const char *s) {
  while (*s) {
    if (*s == '"') out += "\\\"";
    else if (*s == '\\') out += "\\\\";
    else out += *s;
    s++;
  }
}

static void handleStatus() {
  StateSnapshot snap = getSnapshot();
  String out;
  out.reserve(9000);

  out += "{";
  out += "\"state\":\""; out += stateName(snap.s.runState); out += "\",";
  out += "\"event\":\""; appendEscapedString(out, snap.s.lastEvent); out += "\",";
  out += "\"waypointCount\":" + String(snap.s.waypointCount) + ",";
  out += "\"currentTargetIndex\":" + String(snap.s.currentTargetIndex) + ",";
  out += "\"routeArmed\":"; appendBoolJson(out, snap.s.routeArmed); out += ",";
  out += "\"routeCompleted\":"; appendBoolJson(out, snap.s.routeCompleted); out += ",";
  out += "\"distanceToTargetM\":" + String(snap.s.distanceToTargetM, 2) + ",";
  out += "\"desiredTrackDeg\":" + String(snap.s.desiredTrackDeg, 2) + ",";
  out += "\"bearingToTargetDeg\":" + String(snap.s.bearingToTargetDeg, 2) + ",";
  out += "\"targetHeadingDeg\":" + String(snap.s.targetHeadingDeg, 2) + ",";
  out += "\"headingDeg\":" + String(snap.s.headingDeg, 2) + ",";
  out += "\"magRawHeadingDeg\":" + String(snap.s.magRawHeadingDeg, 2) + ",";
  out += "\"headingOffsetDeg\":" + String(snap.s.headingOffsetDeg, 2) + ",";
  out += "\"magInvertX\":"; appendBoolJson(out, snap.s.magInvertX); out += ",";
  out += "\"magInvertY\":"; appendBoolJson(out, snap.s.magInvertY); out += ",";
  out += "\"magSwapXY\":"; appendBoolJson(out, snap.s.magSwapXY); out += ",";
  out += "\"headingErrorDeg\":" + String(snap.s.headingErrorDeg, 2) + ",";
  out += "\"crossTrackErrorM\":" + String(snap.s.crossTrackErrorM, 2) + ",";
  out += "\"routeProgressPct\":" + String(snap.s.routeProgressPct, 2) + ",";

  out += "\"cmdLeftRpm\":" + String(snap.s.cmdLeftRpm) + ",";
  out += "\"cmdRightRpm\":" + String(snap.s.cmdRightRpm) + ",";
  out += "\"cmdLeftDir\":" + String(snap.s.cmdLeftDir) + ",";
  out += "\"cmdRightDir\":" + String(snap.s.cmdRightDir) + ",";
  out += "\"fbLeftRpm\":" + String(snap.s.fbLeftRpm) + ",";
  out += "\"fbRightRpm\":" + String(snap.s.fbRightRpm) + ",";
  out += "\"cmdRotorRpm\":" + String(snap.s.cmdRotorRpm) + ",";
  out += "\"cmdRotorDir\":" + String(snap.s.cmdRotorDir) + ",";
  out += "\"rotorEnable\":"; appendBoolJson(out, snap.s.rotorEnable); out += ",";
  out += "\"rotorSliderRpm\":" + String(ROTOR_FIXED_RPM) + ",";
  out += "\"rotorDisplayRpm\":" + String(ROTOR_FIXED_RPM) + ",";
  out += "\"canReady\":"; appendBoolJson(out, canReady); out += ",";
  out += "\"canInitClockMHz\":" + String(snap.s.canInitClockMHz) + ",";
  out += "\"canTxCounter\":" + String(snap.s.canTxCounter) + ",";
  out += "\"canOkTxCounter\":" + String(snap.s.canOkTxCounter) + ",";
  out += "\"canTxFailCounter\":" + String(snap.s.canTxFailCounter) + ",";
  out += "\"lastCanTxStatus\":" + String(snap.s.lastCanTxStatus) + ",";
  out += "\"lastCanTxId\":" + String(snap.s.lastCanTxId) + ",";

  out += "\"logCounter\":" + String(snap.s.logCounter) + ",";
  out += "\"logFailCounter\":" + String(snap.s.logFailCounter) + ",";
  out += "\"remoteMode\":"; appendBoolJson(out, snap.s.remoteMode); out += ",";
  out += "\"remoteThrottlePct\":" + String(snap.s.remoteThrottlePct) + ",";
  out += "\"remoteSteerPct\":" + String(snap.s.remoteSteerPct) + ",";
  out += "\"remoteTimeoutActive\":"; appendBoolJson(out, snap.s.remoteTimeoutActive); out += ",";
  out += "\"lastRemoteAgeMs\":" + String(snap.millisNow - snap.s.lastRemoteMs) + ",";
  out += "\"remoteTimeoutMs\":" + String(REMOTE_TIMEOUT_MS) + ",";
  out += "\"remoteDriveEnabled\":"; appendBoolJson(out, snap.s.remoteDriveEnabled); out += ",";
  out += "\"remoteMaxRpmForward\":" + String(snap.s.remoteMaxRpmForward) + ",";
  out += "\"remoteMaxRpmReverse\":" + String(snap.s.remoteMaxRpmReverse) + ",";
  out += "\"remoteMinInnerRatioForward\":" + String(snap.s.remoteMinInnerRatioForward, 2) + ",";
  out += "\"remoteMinInnerRatioReverse\":" + String(snap.s.remoteMinInnerRatioReverse, 2) + ",";
  out += "\"remoteSteerExpoForward\":" + String(snap.s.remoteSteerExpoForward, 2) + ",";
  out += "\"remoteSteerExpoReverse\":" + String(snap.s.remoteSteerExpoReverse, 2) + ",";
  out += "\"remoteThrottleDeadbandPct\":" + String(snap.s.remoteThrottleDeadbandPct) + ",";
  out += "\"remoteSteerDeadbandPct\":" + String(snap.s.remoteSteerDeadbandPct) + ",";
  out += "\"remoteAllowPivotAtZeroThrottle\":"; appendBoolJson(out, snap.s.remoteAllowPivotAtZeroThrottle); out += ",";
  out += "\"remotePivotTurnRpm\":" + String(snap.s.remotePivotTurnRpm) + ",";

  out += "\"gpsFix\":"; appendBoolJson(out, snap.s.gpsFix); out += ",";
  out += "\"gpsSats\":" + String(snap.s.gpsSats) + ",";
  out += "\"gpsAlt\":" + String(snap.s.gpsAlt, 2) + ",";
  out += "\"gpsSpeed\":" + String(snap.s.gpsSpeed, 2) + ",";
  out += "\"gpsChars\":" + String(snap.s.gpsChars) + ",";
  out += "\"gpsGoodSentences\":" + String(snap.s.gpsGoodSentences) + ",";
  out += "\"gpsLocationAgeMs\":" + String(snap.s.gpsLocationAgeMs) + ",";
  out += "\"lastGpsPointAgeMs\":" + String(snap.s.lastGpsPointMs == 0 ? 999999 : (snap.millisNow - snap.s.lastGpsPointMs)) + ",";
  out += "\"lastGpsByteAgeMs\":" + String(snap.s.lastGpsByteMs == 0 ? 999999 : (snap.millisNow - snap.s.lastGpsByteMs)) + ",";
  out += "\"gpsRestartCounter\":" + String(snap.s.gpsRestartCounter) + ",";
  out += "\"gpsStale\":"; appendBoolJson(out, snap.s.gpsStale); out += ",";
  out += "\"wifiStaConnected\":"; appendBoolJson(out, WiFi.status() == WL_CONNECTED); out += ",";
  out += "\"staIp\":\"" + WiFi.localIP().toString() + "\",";
  out += "\"apIp\":\"" + WiFi.softAPIP().toString() + "\",";
  out += "\"wifiHostname\":\"" + String(WIFI_HOSTNAME) + "\",";

  out += "\"self\":"; appendPointJson(out, snap.s.selfPos); out += ",";
  out += "\"pointA\":"; appendPointJson(out, snap.s.pointA); out += ",";
  out += "\"pointB\":"; appendPointJson(out, snap.s.pointB); out += ",";

  out += "\"waypoints\":[";
  for (uint8_t i = 0; i < snap.s.waypointCount; i++) {
    if (i > 0) out += ",";
    appendPointJson(out, snap.s.waypoints[i]);
  }
  out += "],";

  out += "\"trail\":[";
  for (uint8_t i = 0; i < snap.s.trailCount; i++) {
    if (i > 0) out += ",";
    appendPointJson(out, snap.s.trail[i]);
  }
  out += "]";
  out += "}";

  server.send(200, "application/json", out);
}

/* ===================== HTTP ROUTES ===================== */

static void sendOk(const char *msg) {
  server.send(200, "text/plain", msg);
}

static void handleAddWaypoint() {
  if (!server.hasArg("lat") || !server.hasArg("lon")) {
    server.send(400, "text/plain", "lat/lon missing");
    return;
  }

  double lat = server.arg("lat").toDouble();
  double lon = server.arg("lon").toDouble();

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (gState.waypointCount < MAX_WAYPOINTS) {
      gState.waypoints[gState.waypointCount].lat = lat;
      gState.waypoints[gState.waypointCount].lon = lon;
      gState.waypointCount++;
      setEventLocked("WAYPOINT_ADDED");
    } else {
      setEventLocked("WAYPOINT_LIMIT_FULL");
    }
    xSemaphoreGive(stateMutex);
  }

  sendOk("OK");
}

static void setupWebRoutes() {
  server.on("/", []() { server.send(200, "text/html", injectPage(HOME_PAGE)); });
  server.on("/planner", []() { server.send(200, "text/html", injectPage(PLANNER_PAGE)); });
  server.on("/remote", []() { server.send(200, "text/html", injectPage(REMOTE_PAGE)); });
  server.on("/telemetry", []() { server.send(200, "text/html", injectPage(TELEMETRY_PAGE)); });
  server.on("/api/status", handleStatus);
  server.on("/api/waypoint/add", handleAddWaypoint);

  server.on("/api/route/clear", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.waypointCount = 0;
      gState.currentTargetIndex = 0;
      gState.routeArmed = false;
      gState.routeCompleted = false;
      gState.routeStartCaptured = false;
      stopWheelsLocked();
      gState.runState = ST_IDLE;
      setEventLocked("ROUTE_CLEARED");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/trail/clear", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.trailCount = 0;
      setEventLocked("TRAIL_CLEARED");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/start", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (gState.waypointCount > 0 && gState.gpsFix) {
        gState.routeArmed = true;
        gState.routeCompleted = false;
        gState.currentTargetIndex = 0;
        gState.routeStartPos = gState.selfPos;
        gState.routeStartCaptured = true;
        gState.remoteMode = false;
        gState.runState = ST_ALIGN;
        setEventLocked("ROUTE_STARTED");
      } else {
        setEventLocked("START_BLOCKED_NO_ROUTE_OR_GPS");
      }
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/stop", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.routeArmed = false;
      gState.runState = ST_STOPPED;
      stopWheelsLocked();
      setEventLocked("STOP_WHEELS_ONLY");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/estop", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.routeArmed = false;
      gState.remoteMode = false;
      gState.remoteDriveEnabled = false;
      gState.runState = ST_ESTOP;
      stopAllLocked();
      setEventLocked("ESTOP_ALL_STOP");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/reset", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.routeArmed = false;
      gState.routeCompleted = false;
      gState.remoteMode = false;
      gState.remoteDriveEnabled = false;
      gState.remoteThrottlePct = 0;
      gState.remoteSteerPct = 0;
      gState.runState = ST_IDLE;
      stopAllLocked();
      setEventLocked("RESET_TO_IDLE");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/heading/zero_to_target", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      float err = angleError(gState.targetHeadingDeg, gState.headingDeg);
      gState.headingOffsetDeg = wrap360(gState.headingOffsetDeg + err);
      gState.headingDeg = gState.targetHeadingDeg;
      setEventLocked("HEADING_SET_TO_TARGET");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/heading/toggle", []() {
    String axis = server.arg("axis");
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (axis == "x") gState.magInvertX = !gState.magInvertX;
      else if (axis == "y") gState.magInvertY = !gState.magInvertY;
      else if (axis == "swap") gState.magSwapXY = !gState.magSwapXY;
      setEventLocked("MAG_CAL_CHANGED");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/mode", []() {
    String m = server.arg("m");
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (m == "remote") {
        gState.remoteMode = true;
        gState.remoteDriveEnabled = true;
        gState.routeArmed = false;
        gState.runState = ST_STOPPED;
        stopWheelsLocked();
        setEventLocked("REMOTE_MODE_ENABLED");
      } else {
        gState.remoteMode = false;
        gState.remoteDriveEnabled = false;
        gState.remoteThrottlePct = 0;
        gState.remoteSteerPct = 0;
        stopWheelsLocked();
        gState.runState = ST_IDLE;
        setEventLocked("AUTO_MODE");
      }
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/remote", []() {
    int throttle = server.hasArg("throttle") ? server.arg("throttle").toInt() : 0;
    int steer = server.hasArg("steer") ? server.arg("steer").toInt() : 0;

    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      if (gState.remoteMode) {
        gState.remoteThrottlePct = constrain(throttle, -100, 100);
        gState.remoteSteerPct = constrain(steer, -100, 100);

        if (server.hasArg("maxrpmfwd")) gState.remoteMaxRpmForward = clampiLocal(server.arg("maxrpmfwd").toInt(), 50, WHEEL_MAX_RPM);
        if (server.hasArg("maxrpmrev")) gState.remoteMaxRpmReverse = clampiLocal(server.arg("maxrpmrev").toInt(), 50, WHEEL_MAX_RPM);
        if (server.hasArg("mininnerfwd")) gState.remoteMinInnerRatioForward = clampfLocal(server.arg("mininnerfwd").toFloat(), 0.10f, 1.00f);
        if (server.hasArg("mininnerrev")) gState.remoteMinInnerRatioReverse = clampfLocal(server.arg("mininnerrev").toFloat(), 0.10f, 1.00f);
        if (server.hasArg("expofwd")) gState.remoteSteerExpoForward = clampfLocal(server.arg("expofwd").toFloat(), 1.00f, 4.00f);
        if (server.hasArg("exporev")) gState.remoteSteerExpoReverse = clampfLocal(server.arg("exporev").toFloat(), 1.00f, 4.00f);
        if (server.hasArg("thdb")) gState.remoteThrottleDeadbandPct = clampiLocal(server.arg("thdb").toInt(), 0, 30);
        if (server.hasArg("stdb")) gState.remoteSteerDeadbandPct = clampiLocal(server.arg("stdb").toInt(), 0, 30);
        if (server.hasArg("pivotenable")) gState.remoteAllowPivotAtZeroThrottle = (server.arg("pivotenable").toInt() == 1);
        if (server.hasArg("pivotrpm")) gState.remotePivotTurnRpm = clampiLocal(server.arg("pivotrpm").toInt(), 40, WHEEL_MAX_RPM);

        gState.lastRemoteMs = millis();
        gState.remoteTimeoutActive = false;
      }
      xSemaphoreGive(stateMutex);
    }

    sendOk("OK");
  });

  server.on("/api/remote/stop", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.remoteDriveEnabled = false;
      gState.remoteThrottlePct = 0;
      gState.remoteSteerPct = 0;
      stopWheelsLocked();
      setEventLocked("REMOTE_STOP_WHEELS_ONLY");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/rotor/on", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (gState.runState != ST_ESTOP) {
        gState.rotorEnable = true;
        sanitizeRotorLocked();
        setEventLocked("ROTOR_ON");
      }
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/rotor/off", []() {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      gState.rotorEnable = false;
      sanitizeRotorLocked();
      setEventLocked("ROTOR_OFF");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/api/rotor/dir", []() {
    String d = server.arg("d");
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (d == "rev") gState.rotorDirRequest = CMD_REV;
      else gState.rotorDirRequest = CMD_FWD;
      sanitizeRotorLocked();
      setEventLocked("ROTOR_DIR_CHANGED");
      xSemaphoreGive(stateMutex);
    }
    sendOk("OK");
  });

  server.on("/download", []() {
    if (!sdReady || !logFile) {
      server.send(404, "text/plain", "No log file");
      return;
    }

    logFile.flush();

    File root = SD.open("/");
    File f;
    String newest = "";

    while ((f = root.openNextFile())) {
      String name = f.name();
      if (name.endsWith(".csv")) newest = name;
      f.close();
    }

    if (newest.length() == 0) {
      server.send(404, "text/plain", "No CSV found");
      return;
    }

    File csv = SD.open("/" + newest, FILE_READ);
    server.streamFile(csv, "text/csv");
    csv.close();
  });


  server.on("/api/can/status", []() {
    StateSnapshot snap = getSnapshot();
    String out = "{";
    out += "\"canReady\":"; appendBoolJson(out, canReady); out += ",";
    out += "\"clockMHz\":" + String(snap.s.canInitClockMHz) + ",";
    out += "\"txTotal\":" + String(snap.s.canTxCounter) + ",";
    out += "\"txOk\":" + String(snap.s.canOkTxCounter) + ",";
    out += "\"txFail\":" + String(snap.s.canTxFailCounter) + ",";
    out += "\"lastStatus\":" + String(snap.s.lastCanTxStatus) + ",";
    out += "\"lastId\":" + String(snap.s.lastCanTxId);
    out += "}";
    server.send(200, "application/json", out);
  });

  server.on("/api/can/test", []() {
    bool ok1 = canSendCommand(CAN_ID_ROTOR_TX, ROTOR_FIXED_RPM, 1, CMD_FWD);
    delay(2);
    bool ok2 = canSendCommand(CAN_ID_LEFT_TX, 0, 0, CMD_STOP);
    delay(2);
    bool ok3 = canSendCommand(CAN_ID_RIGHT_TX, 0, 0, CMD_STOP);
    server.send(200, "text/plain", (ok1 && ok2 && ok3) ? "CAN TEST OK" : "CAN TEST FAIL");
  });

  server.on("/api/can/reinit", []() {
    canReady = initCAN();
    server.send(200, "text/plain", canReady ? "CAN REINIT OK" : "CAN REINIT FAIL");
  });

  server.begin();
}

static void restartGpsUart() {
  GPSSerial.end();
  delay(20);
  GPSSerial.setRxBufferSize(GPS_RX_BUFFER_SIZE);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}

/* ===================== TASKS ===================== */

void taskSensors(void *pv) {
  uint32_t lastCharsSeen = 0;
  uint32_t lastRestartCheckMs = 0;

  for (;;) {
    uint16_t readCount = 0;

    while (GPSSerial.available() && readCount < 512) {
      gps.encode((char)GPSSerial.read());
      readCount++;
    }

    uint32_t now = millis();
    uint32_t charsNow = gps.charsProcessed();

    if (charsNow != lastCharsSeen) {
      lastCharsSeen = charsNow;
      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        gState.lastGpsByteMs = now;
        xSemaphoreGive(stateMutex);
      }
    }

    if ((now - lastRestartCheckMs) > 1000) {
      lastRestartCheckMs = now;

      bool gpsSerialDead = false;
      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        gpsSerialDead = (gState.lastGpsByteMs != 0) && ((now - gState.lastGpsByteMs) > GPS_UART_RESTART_MS);
        xSemaphoreGive(stateMutex);
      }

      if (gpsSerialDead) {
        restartGpsUart();
        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
          gState.gpsRestartCounter++;
          gState.lastGpsByteMs = millis();
          setEventLocked("GPS_UART_RESTARTED");
          xSemaphoreGive(stateMutex);
        }
      }
    }

    readIMUPlaceholder();

    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      updateGpsLocked();
      updateHeadingFromBMM150Locked();
      updateNavValuesLocked();
      xSemaphoreGive(stateMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
void taskControl(void *pv) {
  for (;;) {
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      if (gState.runState == ST_ESTOP || gState.runState == ST_FAULT) {
        stopAllLocked();
      } else {
        if (gState.remoteMode) computeRemoteWheelsLocked();
        else computeAutoWheelsLocked();
        sanitizeRotorLocked();
      }
      xSemaphoreGive(stateMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void taskComms(void *pv) {
  uint32_t lastTx = 0;

  for (;;) {
    readCanFeedback();

    if (millis() - lastTx >= CAN_TX_PERIOD_MS) {
      lastTx = millis();
      StateSnapshot snap = getSnapshot();

      bool okRotor = canSendCommand(CAN_ID_ROTOR_TX, snap.s.cmdRotorRpm, snap.s.cmdRotorRpm > 0, snap.s.cmdRotorDir);
      delayMicroseconds(500);
      bool okLeft = canSendCommand(CAN_ID_LEFT_TX, snap.s.cmdLeftRpm, snap.s.cmdLeftRpm > 0, snap.s.cmdLeftDir);
      delayMicroseconds(500);
      bool okRight = canSendCommand(CAN_ID_RIGHT_TX, snap.s.cmdRightRpm, snap.s.cmdRightRpm > 0, snap.s.cmdRightDir);

      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        gState.canTxCounter += 3;
        xSemaphoreGive(stateMutex);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void taskWebAndLog(void *pv) {
  uint32_t lastLog = 0;
  uint32_t lastFlush = 0;
  uint32_t lastDebug = 0;

  for (;;) {
    server.handleClient();

    uint32_t now = millis();

    if (now - lastLog >= LOG_PERIOD_MS) {
      lastLog = now;
      StateSnapshot snap = getSnapshot();
      logSnapshotCsv(snap);
    }

    if (sdReady && logFile && now - lastFlush >= LOG_FLUSH_PERIOD_MS) {
      lastFlush = now;
      if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        digitalWrite(PIN_CAN_CS, HIGH);
        logFile.flush();
        digitalWrite(PIN_SD_CS, HIGH);
        xSemaphoreGive(spiMutex);
      }
    }

    if (now - lastDebug >= DEBUG_PRINT_PERIOD_MS) {
      lastDebug = now;
      StateSnapshot snap = getSnapshot();

      Serial.println("=========== A2B STATUS ===========");
      Serial.print("State: "); Serial.println(stateName(snap.s.runState));
      Serial.print("Event: "); Serial.println(snap.s.lastEvent);
      Serial.print("Self: "); Serial.print(snap.s.selfPos.lat, 7); Serial.print(", "); Serial.println(snap.s.selfPos.lon, 7);
      Serial.print("A: "); Serial.print(snap.s.pointA.lat, 7); Serial.print(", "); Serial.println(snap.s.pointA.lon, 7);
      Serial.print("B: "); Serial.print(snap.s.pointB.lat, 7); Serial.print(", "); Serial.println(snap.s.pointB.lon, 7);
      Serial.print("Dist->B: "); Serial.println(snap.s.distanceToTargetM, 2);
      Serial.print("AB track: "); Serial.println(snap.s.desiredTrackDeg, 2);
      Serial.print("Bearing->B: "); Serial.println(snap.s.bearingToTargetDeg, 2);
      Serial.print("Target heading: "); Serial.println(snap.s.targetHeadingDeg, 2);
      Serial.print("Heading: "); Serial.println(snap.s.headingDeg, 2);
      Serial.print("Heading err: "); Serial.println(snap.s.headingErrorDeg, 2);
      Serial.print("Xtrack: "); Serial.println(snap.s.crossTrackErrorM, 2);
      Serial.print("CmdL: "); Serial.print(snap.s.cmdLeftRpm); Serial.print(" Dir "); Serial.println(snap.s.cmdLeftDir);
      Serial.print("CmdR: "); Serial.print(snap.s.cmdRightRpm); Serial.print(" Dir "); Serial.println(snap.s.cmdRightDir);
      Serial.print("FbL: "); Serial.println(snap.s.fbLeftRpm);
      Serial.print("FbR: "); Serial.println(snap.s.fbRightRpm);
      Serial.print("Log rows: "); Serial.println(snap.s.logCounter);
      Serial.print("Log fails: "); Serial.println(snap.s.logFailCounter);
      Serial.print("Rotor: "); Serial.print(snap.s.cmdRotorRpm); Serial.print(" Dir "); Serial.println(snap.s.cmdRotorDir);
      Serial.print("Rotor Enable: "); Serial.println(snap.s.rotorEnable ? 1 : 0);
      Serial.print("GPS chars: "); Serial.println(snap.s.gpsChars);
      Serial.print("GPS good sentences: "); Serial.println(snap.s.gpsGoodSentences);
      Serial.print("GPS location age: "); Serial.println(snap.s.gpsLocationAgeMs);
      Serial.print("Last GPS point age: "); Serial.println(snap.s.lastGpsPointMs == 0 ? 999999 : (snap.millisNow - snap.s.lastGpsPointMs));
      Serial.print("Last GPS byte age: "); Serial.println(snap.s.lastGpsByteMs == 0 ? 999999 : (snap.millisNow - snap.s.lastGpsByteMs));
      Serial.print("GPS stale: "); Serial.println(snap.s.gpsStale ? 1 : 0);
      Serial.print("GPS restarts: "); Serial.println(snap.s.gpsRestartCounter);
      Serial.print("CAN ready: "); Serial.println(canReady ? 1 : 0);
      Serial.print("CAN clock MHz: "); Serial.println(snap.s.canInitClockMHz);
      Serial.print("CAN TX total: "); Serial.println(snap.s.canTxCounter);
      Serial.print("CAN TX OK: "); Serial.println(snap.s.canOkTxCounter);
      Serial.print("CAN TX fails: "); Serial.println(snap.s.canTxFailCounter);
      Serial.print("Last CAN status: "); Serial.println(snap.s.lastCanTxStatus);
      Serial.print("Last CAN ID: 0x"); Serial.println(snap.s.lastCanTxId, HEX);
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

/* ===================== SETUP / LOOP ===================== */

void setup() {
  Serial.begin(115200);
  delay(500);

  initState();

  stateMutex = xSemaphoreCreateMutex();
  spiMutex = xSemaphoreCreateMutex();
  if (!stateMutex || !spiMutex) {
    Serial.println("Mutex create failed");
    while (1) delay(1000);
  }

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  GPSSerial.setRxBufferSize(GPS_RX_BUFFER_SIZE);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

  pinMode(PIN_CAN_CS, OUTPUT);
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_CAN_CS, HIGH);
  digitalWrite(PIN_SD_CS, HIGH);

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI);

  bmmReady = (bmm.begin() == 0);
  if (bmmReady) {
    bmm.setOperationMode(BMM150_POWERMODE_NORMAL);
    bmm.setPresetMode(BMM150_PRESETMODE_REGULAR);
    bmm.setRate(BMM150_DATA_RATE_10HZ);
    bmm.setMeasurementXYZ();
    Serial.println("BMM150 OK");
  } else {
    Serial.println("BMM150 not found");
  }

  if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    digitalWrite(PIN_CAN_CS, HIGH);
    sdReady = SD.begin(PIN_SD_CS, SPI);
    digitalWrite(PIN_SD_CS, HIGH);
    xSemaphoreGive(spiMutex);
  }

  if (sdReady) {
    Serial.println("SD OK");
    openLogFile();
  } else {
    Serial.println("SD FAIL");
  }

  canReady = initCAN();
  if (canReady) {
    Serial.println("Sending CAN startup test frames...");
    canSendCommand(CAN_ID_ROTOR_TX, 0, 0, CMD_STOP);
    delay(2);
    canSendCommand(CAN_ID_LEFT_TX, 0, 0, CMD_STOP);
    delay(2);
    canSendCommand(CAN_ID_RIGHT_TX, 0, 0, CMD_STOP);
  }

  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(WIFI_HOSTNAME);

  bool apStarted = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  Serial.print("WiFi AP: ");
  Serial.println(apStarted ? "STARTED" : "FAILED");

  if (strlen(WIFI_STA_SSID) > 0) {
    Serial.print("Connecting STA to: ");
    Serial.println(WIFI_STA_SSID);
    WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);

    uint32_t wifiStartMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - wifiStartMs) < WIFI_STA_CONNECT_TIMEOUT_MS) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("WiFi STA connected");
    } else {
      Serial.println("WiFi STA not connected, AP fallback still active");
    }
  } else {
    Serial.println("WiFi STA disabled, AP only active");
  }

  Serial.println("========== WEB UI URLs ==========");
  Serial.print("AP URL  : http://");
  Serial.println(WiFi.softAPIP());
  Serial.print("STA URL : http://");
  Serial.println(WiFi.localIP());
  Serial.print("Hostname: ");
  Serial.println(WIFI_HOSTNAME);
  Serial.println("=================================");

  setupWebRoutes();

  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    gState.lastRemoteMs = millis();
    gState.remoteTimeoutActive = false;
    gState.remoteDriveEnabled = false;
    gState.remoteMaxRpmForward = 180;
    gState.remoteMaxRpmReverse = 140;
    gState.remoteMinInnerRatioForward = 0.45f;
    gState.remoteMinInnerRatioReverse = 0.60f;
    gState.remoteSteerExpoForward = 1.60f;
    gState.remoteSteerExpoReverse = 1.80f;
    gState.remoteThrottleDeadbandPct = 5;
    gState.remoteSteerDeadbandPct = 5;
    gState.remoteAllowPivotAtZeroThrottle = false;
    gState.remotePivotTurnRpm = 90;
    gState.rotorDirRequest = CMD_FWD;
    sanitizeRotorLocked();
    setEventLocked("SYSTEM_READY");
    xSemaphoreGive(stateMutex);
  }

  xTaskCreatePinnedToCore(taskSensors, "taskSensors", 8192, NULL, 6, NULL, 0);
  xTaskCreatePinnedToCore(taskComms, "taskComms", 8192, NULL, 5, NULL, 0);
  xTaskCreatePinnedToCore(taskControl, "taskControl", 8192, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(taskWebAndLog, "taskWebAndLog", 12288, NULL, 2, NULL, 1);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
