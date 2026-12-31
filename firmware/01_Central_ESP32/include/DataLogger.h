#ifndef TRACKER_DATA_LOGGER_H
#define TRACKER_DATA_LOGGER_H

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <time.h>
#include "Config.h"
#include "NodeManager.h"

class DataLogger {
public:
    bool begin() {
        if (!SD.begin(Config::SD_CS_PIN)) return false;
        if (!SD.exists(Config::LOG_FILE)) {
            File file = SD.open(Config::LOG_FILE, FILE_WRITE);
            if (!file) return false;
            file.println("timestamp,uptime_ms,mode,controller,azimuth_reference_deg,azimuth_position_deg,elevation_reference_deg,elevation_position_deg,environmental_online,environmental_mask,ambient_aht21_temp_C,ambient_aht21_rh_pct,ambient_aqi,ambient_eco2_ppm,ambient_tvoc_ppb,ambient_lm75_temp_C,cabinet_dht22_temp_C,cabinet_dht22_rh_pct,cabinet_aht10_temp_C,cabinet_aht10_rh_pct,pv_dht11_temp_C,pv_dht11_rh_pct,pv_mlx_object_temp_C,solar_online,solar_mask,irradiance_W_m2,illuminance_lux,wind_speed_m_s,extension_online,extension_payload");
            file.close();
        }
        if (!SD.exists("/node_frames.csv")) {
            File frames = SD.open("/node_frames.csv", FILE_WRITE);
            if (!frames) return false;
            frames.println("timestamp,uptime_ms,node_id,payload");
            frames.close();
        }
        ready_ = true;
        return true;
    }

    bool ready() const { return ready_; }

    void appendNodeFrame(const char *timestamp, uint32_t uptimeMs,
                         uint8_t nodeId, const char *payload) {
        if (!ready_) return;
        File file = SD.open("/node_frames.csv", FILE_APPEND);
        if (!file) return;
        file.printf("%s,%lu,%u,", timestamp,
                    static_cast<unsigned long>(uptimeMs), nodeId);
        writeCsvField(file, payload ? payload : "");
        file.write('\n');
        file.close();
    }

    void append(const char *timestamp, uint32_t uptimeMs, const char *mode,
                const char *controller, float azRefDeg, float azPosDeg,
                float elRefDeg, float elPosDeg, const NodeManager &nodes) {
        if (!ready_) return;
        File file = SD.open(Config::LOG_FILE, FILE_APPEND);
        if (!file) return;

        const EnvironmentalSnapshot &env = nodes.environmental();
        const SolarSnapshot &solar = nodes.solar();
        const ExtensionSnapshot &extension = nodes.extension();
        const auto envValue = [&env](uint8_t index, float scale) -> float {
            if (!env.available || env.values[index] == -32768 || env.values[index] == -1) return NAN;
            return env.values[index] / scale;
        };
        const auto solarValue = [&solar](int32_t value, float scale) -> float {
            if (!solar.available || value < 0) return NAN;
            return value / scale;
        };

        file.printf("%s,%lu,%s,%s,%.4f,%.4f,%.4f,%.4f,%u,%u,",
                    timestamp, static_cast<unsigned long>(uptimeMs), mode, controller,
                    azRefDeg, azPosDeg, elRefDeg, elPosDeg,
                    env.online ? 1U : 0U,
                    static_cast<unsigned int>(env.validityMask));
        file.printf("%.2f,%.2f,%.0f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,",
                    envValue(0, 100.0f), envValue(1, 100.0f), envValue(2, 1.0f),
                    envValue(3, 1.0f), envValue(4, 1.0f), envValue(5, 100.0f),
                    envValue(6, 100.0f), envValue(7, 100.0f),
                    envValue(8, 100.0f), envValue(9, 100.0f),
                    envValue(10, 100.0f), envValue(11, 100.0f),
                    envValue(12, 100.0f));
        file.printf("%u,%u,%.1f,%.3f,%.1f,%u,",
                    solar.online ? 1U : 0U,
                    static_cast<unsigned int>(solar.validityMask),
                    solarValue(solar.irradianceRaw, 10.0f),
                    solarValue(solar.illuminanceRaw, 1000.0f),
                    solarValue(solar.windRaw, 10.0f), extension.online ? 1U : 0U);
        writeCsvField(file, extension.payload);
        file.write('\n');
        file.close();
    }

private:
    static void writeCsvField(File &file, const char *value) {
        file.write('"');
        if (value) {
            while (*value) {
                if (*value == '"') file.write('"');
                file.write(static_cast<uint8_t>(*value++));
            }
        }
        file.write('"');
    }

    bool ready_ = false;
};

#endif
