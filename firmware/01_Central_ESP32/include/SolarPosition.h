#ifndef SOLAR_POSITION_H
#define SOLAR_POSITION_H

#include <Arduino.h>
#include <math.h>
#include <time.h>

struct SolarAngles {
    float azimuthDeg;
    float elevationDeg;
};

inline int solarDayOfYear(int year, int month, int day) {
    static const int daysBeforeMonth[12] = {
        0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334
    };
    int result = daysBeforeMonth[month - 1] + day;
    const bool leap = ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
    if (leap && month > 2) ++result;
    return result;
}

inline bool calculateSolarAngles(const struct tm &localTime, float latitudeDeg,
                                 float longitudeDeg, float timeZoneHours,
                                 SolarAngles &angles) {
    if (localTime.tm_mon < 0 || localTime.tm_mon > 11 ||
        localTime.tm_mday < 1 || localTime.tm_mday > 31) return false;

    const int dayNumber = solarDayOfYear(localTime.tm_year + 1900,
                                         localTime.tm_mon + 1,
                                         localTime.tm_mday);
    const float B = radians((360.0f / 364.0f) * (dayNumber - 81));
    const float equationOfTime = 9.87f * sinf(2.0f * B)
                               - 7.53f * cosf(B)
                               - 1.5f * sinf(B);
    const float localHour = localTime.tm_hour + localTime.tm_min / 60.0f
                          + localTime.tm_sec / 3600.0f;
    const float standardMeridian = timeZoneHours * 15.0f;
    const float longitudeCorrection = 4.0f * (longitudeDeg - standardMeridian);
    const float apparentSolarTimeHours =
        (localHour * 60.0f + equationOfTime + longitudeCorrection) / 60.0f;
    const float hourAngle = radians(15.0f * (apparentSolarTimeHours - 12.0f));
    const float declination = radians(23.45f * sinf(radians((360.0f / 365.0f)
                                                          * (dayNumber - 81))));
    const float latitude = radians(latitudeDeg);

    const float elevationArgument = sinf(latitude) * sinf(declination)
                                  + cosf(latitude) * cosf(declination) * cosf(hourAngle);
    const float boundedArgument = constrain(elevationArgument, -1.0f, 1.0f);
    angles.elevationDeg = degrees(asinf(boundedArgument));

    const float azimuth = atan2f(-sinf(hourAngle),
        tanf(declination) * cosf(latitude) - sinf(latitude) * cosf(hourAngle));
    angles.azimuthDeg = degrees(azimuth);
    if (angles.azimuthDeg < 0.0f) angles.azimuthDeg += 360.0f;
    return true;
}

#endif
