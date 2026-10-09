#pragma once
#include "TestProtocol.h"
#include <math.h>
#include <stddef.h>
// One-based CSV indices are documented in serial_studio/columns.md.
constexpr size_t TELEMETRY_COLUMNS = 69;
struct LocalOrigin {
    bool valid = false;
    double lat = 0, lon = 0;
    bool haveClock = false;
    uint32_t lastFcMs = 0;
};
inline void decodeValues(const TestProtocol::Snapshot& s, LocalOrigin& origin, double* v) {
    using namespace TestProtocol;
    for (size_t i = 0; i < TELEMETRY_COLUMNS; ++i) v[i] = NAN;
    size_t i = 0;
    const bool pos = s.flags & POSITION, vel = s.flags & VELOCITY, mag = s.flags & MAG_FRESH, imu = s.flags & IMU_FRESH;
    if (origin.haveClock && s.timestampMs < origin.lastFcMs && origin.lastFcMs - s.timestampMs < 0x80000000UL) origin.valid = false;
    origin.haveClock = true; origin.lastFcMs = s.timestampMs;
    double lat = s.latitudeE7 / 1e7, lon = s.longitudeE7 / 1e7;
    if (pos && !origin.valid) { origin.valid = true; origin.lat = lat; origin.lon = lon; }
    const double DEG = 3.14159265358979323846 / 180.0, R = 6378137.0;
    double dlon = lon - origin.lon;
    if (dlon > 180) dlon -= 360; if (dlon < -180) dlon += 360;
    v[i++] = s.timestampMs / 1000.0; v[i++] = s.sequence; v[i++] = (s.flags & EPOCH_VALID) ? s.gpsEpochMs : NAN; v[i++] = s.gpsSequence;
    v[i++] = pos ? lat : NAN; v[i++] = pos ? lon : NAN; v[i++] = (s.flags & ALTITUDE) ? s.altitudeMslMm / 1000.0 : NAN;
    v[i++] = pos ? (lat - origin.lat) * DEG * R : NAN;
    v[i++] = pos ? dlon * DEG * R * cos(origin.lat * DEG) : NAN;
    v[i++] = vel ? s.speedMmS / 1000.0 : NAN;
    v[i++] = (s.flags & COURSE) ? s.courseE5 / 1e5 : NAN;
    const bool horizontalVelocity = vel && (s.gpsProtocol == 2 || (s.flags & COURSE));
    v[i++] = horizontalVelocity ? s.velNorthMmS / 1000.0 : NAN;
    v[i++] = horizontalVelocity ? s.velEastMmS / 1000.0 : NAN;
    v[i++] = (s.flags & VELOCITY_3D) ? -double(s.velDownMmS) / 1000.0 : NAN;
    v[i++] = !!(s.flags & FIX_VALID); v[i++] = s.fixType; v[i++] = s.satellites;
    v[i++] = (s.flags & HDOP) ? s.hdop100 / 100.0 : NAN; v[i++] = (s.flags & PDOP) ? s.pdop100 / 100.0 : NAN;
    const bool accuracy = s.flags & ACCURACY;
    v[i++] = accuracy ? s.hAccMm / 1000.0 : NAN; v[i++] = accuracy ? s.vAccMm / 1000.0 : NAN; v[i++] = accuracy ? s.speedAccMmS / 1000.0 : NAN;
    v[i++] = s.gpsPositionAgeMs; v[i++] = s.gpsVelocityAgeMs; v[i++] = s.gpsAltitudeAgeMs; v[i++] = s.gpsFrameAgeMs;
    v[i++] = (s.flags & GPS_LINK) && s.gpsIntervalMs ? 1000.0 / s.gpsIntervalMs : NAN;
    v[i++] = s.gpsProtocol; v[i++] = s.gpsBaud; v[i++] = s.gpsFrames; v[i++] = s.gpsErrors; v[i++] = s.gpsBytes;
    v[i++] = s.magModel; v[i++] = s.magAddress;
    v[i++] = mag ? s.magX : NAN; v[i++] = mag ? s.magY : NAN; v[i++] = mag ? s.magZ : NAN;
    // +/-8G sensitivity: L=3000 counts/G, P=3750 counts/G; 1G=100uT.
    const double scale = s.magModel == 1 ? 100.0 / 3000.0 : 100.0 / 3750.0;
    const double mx = s.magX * scale, my = s.magY * scale, mz = s.magZ * scale;
    v[i++] = mag ? mx : NAN; v[i++] = mag ? my : NAN; v[i++] = mag ? mz : NAN;
    v[i++] = mag ? sqrt(mx*mx + my*my + mz*mz) : NAN;
    double angle = atan2(my, mx) / DEG; if (angle < 0) angle += 360;
    // Sensor-frame angle only. No hard/soft-iron calibration, mount rotation,
    // tilt compensation or magnetic declination has been applied.
    v[i++] = mag && (s.magX || s.magY) ? angle : NAN;
    v[i++] = s.magAgeMs; v[i++] = s.magSequence; v[i++] = s.magStatus;
    v[i++] = mag; v[i++] = !!(s.flags & MAG_OVERFLOW); v[i++] = s.magErrors;
    v[i++] = imu ? s.rollCd / 100.0 : NAN; v[i++] = imu ? s.pitchCd / 100.0 : NAN;
    v[i++] = imu ? s.gyroYawDps10 / 10.0 : NAN; v[i++] = s.imuAgeMs; v[i++] = imu;
    v[i++] = s.diagReadMask;
    v[i++] = (s.diagReadMask & 1) ? s.id0c00 : NAN; v[i++] = (s.diagReadMask & 2) ? s.id0c0d : NAN;
    v[i++] = (s.diagReadMask & 4) ? s.id0d0d : NAN; v[i++] = (s.diagReadMask & 8) ? s.id2c00 : NAN;
    for (unsigned chunk = 0; chunk < 4; ++chunk) {
        const uint8_t* p = s.i2cBitmap + 4 * chunk;
        v[i++] = uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
    }
    // 63..67 are controller counters/age; filled by TelemetryUdp.
    i += 5; v[i++] = s.fixQuality; v[i++] = s.flags;
}
