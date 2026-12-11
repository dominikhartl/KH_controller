#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include "checked_preferences.h"
#include "observation_state.h"

class ConfigStore {
public:
  void begin();
  void beginWriteCheck() { prefs.resetWriteStatus(); }
  bool writesSucceeded() const { return prefs.writesSucceeded(); }
  Observation getObservation(bool accepted);
  bool saveObservation(const Observation& observation, bool accepted);

  // Device name (mDNS hostname, MQTT prefix, UI title)
  void getDeviceName(char* buf, size_t len);
  void setDeviceName(const char* name);

  bool saveAnalogCalibration(bool external, int buffer, float voltage, float temperature, uint32_t timestamp);
  float getCalibrationPointTemperature(int buffer, bool external);
  float getCalibrationReferenceTemperature(bool external);

  // pH calibration voltages
  float getVoltage4PH();
  float getVoltage7PH();
  float getVoltage10PH();
  void setVoltage4PH(float v);
  void setVoltage7PH(float v);
  void setVoltage10PH(float v);

  // KH calculation parameters
  int getPendingTitrationCalUnits();
  void setPendingTitrationCalUnits(int units);
  bool savePendingTitrationCalibration(float volume);
  float getTitrationVolume();   // mL per calUnits (default 9.8)
  float getCorrectionFactor();  // unitless (default 1.0)
  float getHClMolarity();       // mol/L (default 0.02)
  float getHClVolume();         // mL remaining (default 5000)
  int getCalUnits();             // units per calibration run (default 6000)
  float getFastTitrationPH();   // pH threshold: fast→precise (default 5.0)
  uint8_t getEndpointMethod();  // 0=Gran, 1=Fixed (default 0)
  float getMinStartPH();        // Minimum acceptable starting pH (default 7.5)
  int getStabilizationTimeout(); // Stabilization timeout in ms (default 2000, max 5000)
  int getMixDelay();         // Mixing delay in ms for medium+Gran zones (default TITRATION_MIX_DELAY_GRAN_MS)
  float getGranMinR2();          // Minimum R² for Gran fit (default 0.995, range 0.990-1.000)
  void setTitrationVolume(float v);
  void setCorrectionFactor(float v);
  void setHClMolarity(float v);
  void setHClVolume(float v);
  void setCalUnits(int v);
  void setFastTitrationPH(float v);
  void setEndpointMethod(uint8_t m);
  void setMinStartPH(float v);
  void setStabilizationTimeout(int ms);
  void setMixDelay(int ms);
  void setGranMinR2(float v);
  float getDropVolumeUL();       // Gran zone drop volume in µL (default 26.0)
  void setDropVolumeUL(float ul);
  float getGranBurstRPM();       // Gran zone burst ejection speed in RPM (default GRAN_BURST_RPM)
  void setGranBurstRPM(float rpm);
  uint32_t getGranBurstAccel();  // Gran zone burst acceleration in steps/s² (default GRAN_BURST_ACCEL)
  void setGranBurstAccel(uint32_t accel);
  float getFastPhaseRPM();       // Fast titration phase speed in RPM (default 50)
  void setFastPhaseRPM(float rpm);
  int getFillBurstCount();       // Fill phase-1 detach burst count (×FILL_BURST_UL, default FILL_BURST_COUNT)
  void setFillBurstCount(int n);
  int getFillPulseCount();       // Fill phase-2 flush pulse count (×FILL_PULSE_UL, default FILL_PULSE_COUNT)
  void setFillPulseCount(int n);
  float getMaxAcidML();           // Calculated acid budget for 12 dKH plus endpoint completion (mL)
  void setMaxAcidML(float ml);
  int getFastStepUL();             // Fast phase max step volume in µL (default 330, range 50-2000)
  void setFastStepUL(int ul);
  float getMeasTempC();           // Measurement temperature in °C (default 21.0)
  void setMeasTempC(float t);
  float getCalTempC();            // Temperature at which pH calibration was performed
  void setCalTempC(float t);
  float getBufferPH4();           // Buffer pH 4 value at 25°C (as printed on bottle)
  void setBufferPH4(float v);
  float getBufferPH7();           // Buffer pH 7 value at 25°C
  void setBufferPH7(float v);
  float getBufferPH10();          // Buffer pH 10 value at 25°C
  void setBufferPH10(float v);
  int getSlopeWindowHours();      // KH slope lookback window in hours (default 72, range 24-168)
  void setSlopeWindowHours(int h);
  float getSamplePumpRPM();        // Sample pump speed in RPM (default MOTOR_TARGET_RPM, range 20-400)
  void setSamplePumpRPM(float rpm);
  float getSampleCalRevsPerML();   // Sample pump calibration: revolutions per mL (default ~4.55)
  void setSampleCalRevsPerML(float v);
  int getPendingSampleCalRevolutions();
  void setPendingSampleCalRevolutions(int revolutions);
  bool savePendingSampleCalibration(float volume);
  int getSampleCalRevolutions();   // Revolutions used during sample pump calibration run (default 350)
  void setSampleCalRevolutions(int v);
  int getNumWashes();              // Number of washes before measurement (default 2, range 1-5)
  void setNumWashes(int n);
  int getGranReadings();           // Number of pH readings per Gran step (default 10, range 3-50)
  void setGranReadings(int n);

  // EMA-smoothed KH (persistent across reboots)
  float getKHEMA();                // Last EMA-smoothed KH value (default NAN)
  void setKHEMA(float v);
  float getKHEMAAlpha();           // EMA smoothing factor (default 0.3, range 0.1-1.0)
  void setKHEMAAlpha(float a);

  // EMA of Gran-vs-endpoint cross-val diff — baseline for outlier detection (default NAN)
  float getCrossValEMA();
  void setCrossValEMA(float v);

  // Gran slope-ratio baseline: captured on the first healthy run after each
  // titration pump calibration; drift is a relative diagnostic, not a unique
  // indication of tube wear or pump faults (default NAN)
  float getSlopeRatioBase();
  void setSlopeRatioBase(float v);
  uint32_t getSlopeRatioBaseTs();
  void setSlopeRatioBaseTs(uint32_t ts);

  // Scavenge pass before the final sample fill (default false)
  bool getScavengeEnabled();
  void setScavengeEnabled(bool v);

  // pH sensor type: 0=auto, 1=internal, 2=ADS1115, 3=EZO
  uint8_t getPhSensorType();
  void setPhSensorType(uint8_t t);

  // ADS1115 external ADC calibration voltages
  float getVoltage4PHExt();         // External ADC calibration voltages
  float getVoltage7PHExt();
  float getVoltage10PHExt();
  void setVoltage4PHExt(float v);
  void setVoltage7PHExt(float v);
  void setVoltage10PHExt(float v);

  // TMC2209 per-motor chopper mode
  bool getSampleSpreadCycle();        // Use SpreadCycle for sample pump (default false)
  void setSampleSpreadCycle(bool v);
  bool getTitrateSpreadCycle();       // Use SpreadCycle for titration pump (default false)
  void setTitrateSpreadCycle(bool v);

  // Motor max speed from diagnostics (RPM, 0 = not tested)
  float getSampleMaxRPM();
  void setSampleMaxRPM(float rpm);
  float getTitrateMaxRPM();
  void setTitrateMaxRPM(float rpm);

  // WiFi credentials (stored in NVS, migrated from credentials.h on first boot)
  bool hasWifiCredentials();
  void getWifiSSID(char* buf, size_t len);
  void getWifiPassword(char* buf, size_t len);
  void setWifiCredentials(const char* ssid, const char* password);
  void clearWifiCredentials();

  // MQTT broker config (stored in NVS, migrated from config.h defaults on first boot)
  void getMqttServer(char* buf, size_t len);
  int getMqttPort();
  void getMqttUsername(char* buf, size_t len);
  void getMqttPassword(char* buf, size_t len);
  void setMqttConfig(const char* server, int port, const char* user, const char* pass);

  // Boot counter for triple power-cycle WiFi reset detection
  uint8_t getBootCount();
  void setBootCount(uint8_t count);
  uint32_t getLastBootTime();
  void setLastBootTime(uint32_t ms);
  void clearBootCount();

  // Last measurement results (persistent across reboots)
  float getLastKH();
  float getLastStartPH();
  void setLastKH(float v);
  void setLastStartPH(float v);

  struct ScheduleConfig {
    uint32_t magic=0x4b485331;
    uint16_t slots[8]={120,480,840,1200,0,0,0,0};
    uint16_t anchor=1200;
    uint8_t count=4,mode=1,interval=6;
  };
  ScheduleConfig getScheduleConfig();
  bool saveScheduleConfig(const ScheduleConfig& schedule);

  // Schedule (minutes from midnight, up to 8 slots)
  uint8_t getScheduleCount();
  uint16_t getScheduleTime(uint8_t index);
  void setScheduleCount(uint8_t count);
  void setScheduleTime(uint8_t index, uint16_t minutesFromMidnight);

  // Schedule mode (0=custom, 1=interval, 2=never)
  uint8_t getScheduleMode();
  void setScheduleMode(uint8_t mode);

  // Interval mode parameters
  uint8_t getIntervalHours();        // one of {1,2,3,4,6,8,12,24}
  bool setIntervalHours(uint8_t h);  // returns false if invalid
  uint16_t getAnchorTime();          // minutes from midnight
  void setAnchorTime(uint16_t mins);

  // Calibration timestamps (Unix epoch)
  uint32_t getCalTimestamp();
  void setCalTimestamp(uint32_t ts);
  uint32_t getSampleCalTimestamp();
  void setSampleCalTimestamp(uint32_t ts);
  uint32_t getTitrationCalTimestamp();
  void setTitrationCalTimestamp(uint32_t ts);

  // Timezone (POSIX TZ string, e.g. "CET-1CEST,M3.5.0/2,M10.5.0/3")
  const char* getTimezone();
  void setTimezone(const char* tz);

  // Slope history (up to 10 entries, newest last)
  static const int MAX_SLOPE_HISTORY = 10;
  struct SlopeEntry {
    uint32_t timestamp;
    float slope;
    float asymmetry;
  };
  int getSlopeHistory(SlopeEntry* entries, int maxEntries);
  void addSlopeEntry(uint32_t timestamp, float slope, float asymmetry);

  // 0=auto (fail closed), 1=required UART, 2=explicit legacy.
  uint8_t getDriverMode(bool sample);
  void setDriverMode(bool sample, uint8_t mode);

private:
  CheckedPreferences prefs;
  void migrateFromEEPROM();
};

extern ConfigStore configStore;

#endif // CONFIG_STORE_H
