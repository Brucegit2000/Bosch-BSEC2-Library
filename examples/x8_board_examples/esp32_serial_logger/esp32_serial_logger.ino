/**
 * Bosch BME688 8-channel serial logger for Adafruit ESP32 Feather board.
 *
 * This sketch configures the 8-channel BME688 development kit with a custom
 * heater and duty-cycle profile (matching the sample .bmeconfig provided in the
 * task description) and continuously streams raw sensor data over the serial
 * port. The data layout matches the columns that appear in the development kit
 * raw data files so it can be piped directly into logging or parsing tools.
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <ArduinoJson.h>
#include <bsec2.h>
#include <commMux/commMux.h>

/* -------------------------------------------------------------------------- */
/* Configuration constants                                                    */
/* -------------------------------------------------------------------------- */

constexpr uint8_t kNumSensors = 8;
constexpr uint8_t kMaxHeaterSteps = 10;
constexpr uint32_t kHeaterTimeBaseMs = 140;   // Matches timeBase in the config
constexpr uint32_t kGasWaitSharedMs = 140;    // From the reference firmware
constexpr size_t kJsonDocSize = 4096;         // Enough for the embedded config
constexpr uint32_t kLabelTagDefault = 0;      // Static label, adapt if needed
constexpr uint32_t kUnixEpochAtBoot = 0;      // Set to UNIX epoch if RTC is used

/* -------------------------------------------------------------------------- */
/* Board configuration (taken from the provided .bmeconfig)                   */
/* -------------------------------------------------------------------------- */

static const char kBoardConfiguration[] = R"json({
  "configHeader": {
    "dateCreated_ISO": "2025-06-25T02:44:33.373Z",
    "appVersion": "3.1.0",
    "boardType": "board_8",
    "boardMode": "burn_in",
    "boardLayout": "grouped"
  },
  "configBody": {
    "heaterProfiles": [
      {
        "id": "heater_354",
        "timeBase": 140,
        "temperatureTimeVectors": [
          [ 320, 5 ],
          [ 100, 2 ],
          [ 100, 10 ],
          [ 100, 30 ],
          [ 200, 5 ],
          [ 200, 5 ],
          [ 200, 5 ],
          [ 320, 5 ],
          [ 320, 5 ],
          [ 320, 5 ]
        ]
      }
    ],
    "dutyCycleProfiles": [
      {
        "id": "duty_5_10",
        "numberScanningCycles": 5,
        "numberSleepingCycles": 10
      }
    ],
    "sensorConfigurations": [
      { "sensorIndex": 0, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 1, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 2, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 3, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 4, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 5, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 6, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" },
      { "sensorIndex": 7, "heaterProfile": "heater_354", "dutyCycleProfile": "duty_5_10" }
    ]
  }
})json";

/* -------------------------------------------------------------------------- */
/* Data structures                                                            */
/* -------------------------------------------------------------------------- */

struct SensorState
{
  uint32_t sensorId = 0;
  uint16_t heaterTemperature[kMaxHeaterSteps] = {0};
  uint16_t heaterDuration[kMaxHeaterSteps] = {0};
  uint8_t heaterLength = 0;
  uint8_t scanCycles = 0;
  uint64_t sleepDurationMs = 0;

  uint64_t wakeUpTimeMs = 0;
  uint32_t scanCycleIndex = 1;
  uint8_t mode = BME68X_SLEEP_MODE;
  uint8_t cyclePosition = 0;
  uint8_t nextGasIndex = 0;
  bool isConfigured = false;
  int32_t lastError = 0;
};

/* -------------------------------------------------------------------------- */
/* Globals                                                                    */
/* -------------------------------------------------------------------------- */

static Bme68x gSensors[kNumSensors];
static comm_mux gCommunication[kNumSensors];
static SensorState gStates[kNumSensors];
static StaticJsonDocument<kJsonDocSize> gConfigDoc;
static bool gHeaderPrinted = false;
static bool gFirstRow = true;

/* -------------------------------------------------------------------------- */
/* Helper utilities                                                           */
/* -------------------------------------------------------------------------- */

static void panicBlink(uint8_t pin)
{
  pinMode(pin, OUTPUT);
  while (true)
  {
    digitalWrite(pin, HIGH);
    delay(200);
    digitalWrite(pin, LOW);
    delay(200);
  }
}

static void logError(const __FlashStringHelper *message, int32_t code)
{
  Serial.print(F("# ERROR: "));
  Serial.print(message);
  Serial.print(F(" (code="));
  Serial.print(code);
  Serial.println(')');
}

static bool loadBoardConfiguration()
{
  DeserializationError error = deserializeJson(gConfigDoc, kBoardConfiguration);
  if (error)
  {
    Serial.print(F("# Failed to parse board configuration: "));
    Serial.println(error.c_str());
    return false;
  }
  return true;
}

static JsonObject findProfileById(JsonArray array, const char *id)
{
  for (JsonObject obj : array)
  {
    const char *candidate = obj["id"] | nullptr;
    if (candidate && strcmp(candidate, id) == 0)
    {
      return obj;
    }
  }
  return JsonObject();
}

static bool configureSensor(uint8_t index, JsonObject sensorCfg)
{
  SensorState &state = gStates[index];
  state = SensorState();

  state.mode = BME68X_SLEEP_MODE;
  state.scanCycleIndex = 1;
  state.wakeUpTimeMs = 0;
  state.cyclePosition = 0;
  state.nextGasIndex = 0;
  state.lastError = 0;

  gCommunication[index] = comm_mux_set_config(Wire, SPI, index, gCommunication[index]);

  gSensors[index].begin(BME68X_SPI_INTF, comm_mux_read, comm_mux_write, comm_mux_delay, &gCommunication[index]);
  if (gSensors[index].status < BME68X_OK)
  {
    state.lastError = gSensors[index].status;
    return false;
  }

  state.sensorId = gSensors[index].getUniqueId();
  if (gSensors[index].status < BME68X_OK)
  {
    state.lastError = gSensors[index].status;
    return false;
  }

  JsonArray heaterProfiles = gConfigDoc["configBody"]["heaterProfiles"].as<JsonArray>();
  JsonObject heater = findProfileById(heaterProfiles, sensorCfg["heaterProfile"].as<const char*>());
  if (heater.isNull())
  {
    Serial.print(F("# Heater profile not found for sensor "));
    Serial.println(index);
    return false;
  }

  JsonArray tempTime = heater["temperatureTimeVectors"].as<JsonArray>();
  state.heaterLength = (uint8_t)min((size_t)tempTime.size(), (size_t)kMaxHeaterSteps);
  if (state.heaterLength == 0)
  {
    Serial.print(F("# Heater profile has no steps for sensor "));
    Serial.println(index);
    return false;
  }

  uint64_t totalStepDurationMs = 0;
  for (uint8_t i = 0; i < state.heaterLength; ++i)
  {
    state.heaterTemperature[i] = tempTime[i][0].as<uint16_t>();
    state.heaterDuration[i] = tempTime[i][1].as<uint16_t>();
    totalStepDurationMs += (uint64_t)state.heaterDuration[i] * kHeaterTimeBaseMs;
  }

  JsonArray dutyProfiles = gConfigDoc["configBody"]["dutyCycleProfiles"].as<JsonArray>();
  JsonObject duty = findProfileById(dutyProfiles, sensorCfg["dutyCycleProfile"].as<const char*>());
  if (duty.isNull())
  {
    Serial.print(F("# Duty cycle profile not found for sensor "));
    Serial.println(index);
    return false;
  }

  state.scanCycles = duty["numberScanningCycles"].as<uint8_t>();
  if (state.scanCycles == 0)
  {
    state.scanCycles = 1;
  }
  uint8_t sleepingCycles = duty["numberSleepingCycles"].as<uint8_t>();
  state.sleepDurationMs = totalStepDurationMs * sleepingCycles;

  gSensors[index].setTPH();
  if (gSensors[index].status < BME68X_OK)
  {
    state.lastError = gSensors[index].status;
    return false;
  }

  int32_t sharedDuration = (int32_t)kHeaterTimeBaseMs - (int32_t)(gSensors[index].getMeasDur(BME68X_PARALLEL_MODE) / INT64_C(1000));
  if (sharedDuration < 0)
  {
    sharedDuration = 0;
  }

  gSensors[index].setHeaterProf(state.heaterTemperature, state.heaterDuration,
                                (uint16_t)sharedDuration, state.heaterLength);
  if (gSensors[index].status < BME68X_OK)
  {
    state.lastError = gSensors[index].status;
    return false;
  }

  state.isConfigured = true;
  return true;
}

static void startNextScanWindow(uint8_t index, uint32_t nowMs)
{
  SensorState &state = gStates[index];
  gSensors[index].setOpMode(BME68X_PARALLEL_MODE);
  state.lastError = gSensors[index].status;
  if (state.lastError >= BME68X_OK)
  {
    state.mode = BME68X_PARALLEL_MODE;
    state.nextGasIndex = 0;
    state.cyclePosition = 0;
    state.wakeUpTimeMs = nowMs + kGasWaitSharedMs;
  }
  else
  {
    logError(F("Failed to enter parallel mode"), state.lastError);
    state.mode = BME68X_SLEEP_MODE;
    state.wakeUpTimeMs = nowMs + state.sleepDurationMs;
  }
}

static void scheduleSleep(uint8_t index, uint32_t nowMs)
{
  SensorState &state = gStates[index];
  gSensors[index].setOpMode(BME68X_SLEEP_MODE);
  state.lastError = gSensors[index].status;
  state.mode = BME68X_SLEEP_MODE;
  state.wakeUpTimeMs = nowMs + state.sleepDurationMs;
  state.nextGasIndex = 0;
}

static void printHeader()
{
  if (gHeaderPrinted)
  {
    return;
  }

  Serial.println(F("# Bosch BME688 8-channel serial logger"));
  Serial.println(F("# Columns: sensor_index,sensor_id,time_since_power_on_ms,real_time_clock,temp_c,pressure_hpa,relative_humidity_pct,gas_resistance_ohms,heater_step_index,scanning_enabled,scanning_cycle_index,label_tag,error_code"));
  Serial.println(F("# Configuration in use:"));
  Serial.println(kBoardConfiguration);
  gHeaderPrinted = true;
}

static void printDataRow(uint8_t sensorIndex, const SensorState &state, const bme68x_data &sample)
{
  const uint32_t timeSinceBoot = millis();
  const uint32_t realTimeClock = (kUnixEpochAtBoot == 0) ? 0 : (kUnixEpochAtBoot + (timeSinceBoot / 1000U));
  const float pressureHpa = sample.pressure * 0.01f;
  const uint8_t scanningEnabled = (state.mode == BME68X_PARALLEL_MODE) ? 1 : 0;

  if (!gFirstRow)
  {
    Serial.println();
  }
  gFirstRow = false;

  Serial.print(sensorIndex);
  Serial.print(',');
  Serial.print(state.sensorId);
  Serial.print(',');
  Serial.print(timeSinceBoot);
  Serial.print(',');
  Serial.print(realTimeClock);
  Serial.print(',');
  Serial.print(sample.temperature, 6);
  Serial.print(',');
  Serial.print(pressureHpa, 6);
  Serial.print(',');
  Serial.print(sample.humidity, 6);
  Serial.print(',');
  Serial.print(sample.gas_resistance, 6);
  Serial.print(',');
  Serial.print(sample.gas_index);
  Serial.print(',');
  Serial.print(scanningEnabled);
  Serial.print(',');
  Serial.print(state.scanCycleIndex);
  Serial.print(',');
  Serial.print(kLabelTagDefault);
  Serial.print(',');
  Serial.print(state.lastError);
}

/* -------------------------------------------------------------------------- */
/* Arduino setup/loop                                                         */
/* -------------------------------------------------------------------------- */

void setup()
{
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  }

  if (!loadBoardConfiguration())
  {
    panicBlink(LED_BUILTIN);
  }

  Wire.begin();
  SPI.begin();
  comm_mux_begin(Wire, SPI);

  JsonArray sensorsCfg = gConfigDoc["configBody"]["sensorConfigurations"].as<JsonArray>();
  for (JsonVariant sensorCfgVariant : sensorsCfg)
  {
    JsonObject sensorCfg = sensorCfgVariant.as<JsonObject>();
    uint8_t index = sensorCfg["sensorIndex"].as<uint8_t>();
    if (index >= kNumSensors)
    {
      Serial.print(F("# Sensor index out of range: "));
      Serial.println(index);
      continue;
    }

    if (!configureSensor(index, sensorCfg))
    {
      logError(F("Failed to configure sensor"), gStates[index].lastError);
    }
  }

  const uint32_t nowMs = millis();
  for (uint8_t i = 0; i < kNumSensors; ++i)
  {
    if (gStates[i].isConfigured)
    {
      startNextScanWindow(i, nowMs);
    }
  }

  printHeader();
}

void loop()
{
  const uint32_t nowMs = millis();

  for (uint8_t i = 0; i < kNumSensors; ++i)
  {
    SensorState &state = gStates[i];
    if (!state.isConfigured)
    {
      continue;
    }

    if (state.mode == BME68X_SLEEP_MODE)
    {
      if (nowMs >= state.wakeUpTimeMs)
      {
        startNextScanWindow(i, nowMs);
      }
      continue;
    }

    if (nowMs < state.wakeUpTimeMs)
    {
      continue;
    }

    const uint8_t nFields = gSensors[i].fetchData();
    state.lastError = gSensors[i].status;

    if (state.lastError < BME68X_OK)
    {
      logError(F("fetchData failed"), state.lastError);
      scheduleSleep(i, nowMs);
      continue;
    }

    bme68x_data *allData = gSensors[i].getAllData();

    bool validSampleFound = false;
    for (uint8_t field = 0; field < nFields; ++field)
    {
      bme68x_data &sample = allData[field];

      if ((sample.status & BME68X_GASM_VALID_MSK) == 0)
      {
        continue;
      }

      validSampleFound = true;

      if (sample.gas_index != state.nextGasIndex)
      {
        if (sample.gas_index < state.heaterLength)
        {
          state.nextGasIndex = sample.gas_index;
        }
        else
        {
          continue;
        }
      }

      printDataRow(i, state, sample);

      state.nextGasIndex = sample.gas_index + 1;
      if (state.nextGasIndex >= state.heaterLength)
      {
        state.nextGasIndex = 0;
        state.cyclePosition++;

        if (sample.gas_index == state.heaterLength - 1)
        {
          state.scanCycleIndex++;
          if (state.scanCycleIndex > state.scanCycles)
          {
            state.scanCycleIndex = 1;
          }
        }

        if (state.cyclePosition >= state.scanCycles)
        {
          scheduleSleep(i, nowMs);
          break;
        }
        else
        {
          state.wakeUpTimeMs = nowMs + kGasWaitSharedMs;
        }
      }
      else
      {
        state.wakeUpTimeMs = nowMs + kGasWaitSharedMs;
      }
    }

    if (!validSampleFound)
    {
      state.wakeUpTimeMs = nowMs + kGasWaitSharedMs;
    }
  }

  delay(5);
}
