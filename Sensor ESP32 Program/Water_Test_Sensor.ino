// Author: Francis Le Blanc
// Sensor-node firmware for the underwater BECAN ESP32.
//
// This node reads the internal pressure sensor, external pressure/depth sensor,
// humidity/temperature sensor, and leak inputs, then publishes summarized
// telemetry and health information to the control node over CAN.
//
// It also retries failed sensor initialization and marks sensors unhealthy if
// valid readings stop arriving for too long.

#include <Arduino.h>
#include <Wire.h>
#include <driver/twai.h>

#include <Adafruit_ADS1X15.h>
#include "MS5837.h"
#include <ArtronShop_SHT3x.h>

// Hardware pin assignments
static const int I2C_SDA = 16;
static const int I2C_SCL = 17;

static const int CAN_TX = 22;
static const int CAN_RX = 21;

static const int WATER2 = 26;
static const int WATER3 = 33;

// Leak sensor polarity
static constexpr bool LEAK_ACTIVE_LOW = false;

// CAN IDs (matching can_protocol.h)
static constexpr uint32_t ID_SENSE_TELEM_A   = 0x220;
static constexpr uint32_t ID_SENSE_TELEM_B   = 0x221;
static constexpr uint32_t ID_SENSE_HEARTBEAT = 0x310;

// Timing Constants
static constexpr uint32_t TELEM_A_PERIOD_MS   = 200;   // 5 Hz
static constexpr uint32_t TELEM_B_PERIOD_MS   = 1000;  // 1 Hz
static constexpr uint32_t HEARTBEAT_PERIOD_MS = 200;   // 5 Hz
static constexpr uint32_t RETRY_PERIOD_MS     = 5000;  // retry init every 5s if not OK
static constexpr uint32_t SENSOR_STALE_MS     = 2000;  // 2s

// ADS1115 (internal pressure sensor ADC)
Adafruit_ADS1115 ads;
static const uint8_t ADS_ADDR = 0x48;

// NOSHOK C10 (internal pressure-sensor) calibration constants
static const float V0_V = 0.008750f;
static const float PSI_PER_VOLT = 1467.0f;

// Constants used to convert MS5837 pressure readings into depth estimates
static const float SURFACE_PRESSURE_MBAR = 1003.25f;
static const float FLUID_DENSITY_KG_M3 = 997.0f;
static const float G_M_S2 = 9.80665f;

// Averaging for ADS voltage
static const int AVG_N = 10;
static float vbuf[AVG_N];
static int vbuf_i = 0;
static bool vbuf_full = false;

// Update the moving-average buffer used to smooth the ADS1115 pressure reading.
static float avg_update(float x) 
{
  vbuf[vbuf_i] = x;
  vbuf_i = (vbuf_i + 1) % AVG_N;
  if (vbuf_i == 0) vbuf_full = true;

  int n = vbuf_full ? AVG_N : vbuf_i;
  float sum = 0.0f;
  for (int i = 0; i < n; i++) sum += vbuf[i];
  return (n > 0) ? (sum / n) : x;
}

// MS5837 (depth/external pressure sensor)
MS5837 ms;

// SHT3x (humidity/temp sensor)
ArtronShop_SHT3x sht3x(0x44, &Wire);

// Health state
static bool ads_ok = false;
static bool ms_ok  = false;
static bool sht_ok = false;

static uint32_t next_retry_ads_ms = 0;
static uint32_t next_retry_ms_ms  = 0;
static uint32_t next_retry_sht_ms = 0;

static uint32_t last_good_ads_ms = 0;
static uint32_t last_good_ms_ms  = 0;
static uint32_t last_good_sht_ms = 0;

// Last-known-good values
static float last_intPsi   = 0.0f;
static float last_depthFt  = 0.0f;
static float last_extPsi   = 14.7f;
static float last_boxTempC = 20.0f;
static float last_rh       = 50.0f;

// Helpers
static inline void be16_write(uint8_t *d, uint16_t v) 
{
  d[0] = uint8_t((v >> 8) & 0xFF);
  d[1] = uint8_t(v & 0xFF);
}

static inline void be16s_write(uint8_t *d, int16_t v) 
{
  be16_write(d, (uint16_t)v);
}

static inline uint16_t clamp_u16(int32_t x) 
{
  if (x < 0) return 0;
  if (x > 65535) return 65535;
  return (uint16_t)x;
}

static inline int16_t clamp_i16(int32_t x) 
{
  if (x < -32768) return -32768;
  if (x > 32767) return 32767;
  return (int16_t)x;
}

static inline uint16_t psi_to_dpsi_u16(float psi) 
{
  return clamp_u16((int32_t)lroundf(psi * 10.0f));
}

// CHANGED: depth now sent in centi-feet (ft*100), not deci-feet (ft*10)
static inline uint16_t ft_to_cft_u16(float ft) 
{
  return clamp_u16((int32_t)lroundf(ft * 100.0f));
}

static inline int16_t C_to_dC_i16(float c) 
{
  return clamp_i16((int32_t)lroundf(c * 10.0f));
}

static inline float mbar_to_psi(float mbar) 
{
  return (mbar * 100.0f) / 6894.757f;
}

static inline float m_to_ft(float m) 
{
  return m * 3.280839895f;
}

static inline float pressure_mbar_to_depth_m(float pressure_mbar) 
{
  float dp_pa = (pressure_mbar - SURFACE_PRESSURE_MBAR) * 100.0f;
  float depth_m = dp_pa / (FLUID_DENSITY_KG_M3 * G_M_S2);
  if (depth_m < 0.0f) depth_m = 0.0f;
  return depth_m;
}

// Diagnostic I2C scan used at startup to verify which devices respond on the bus.
static void i2c_scan() 
{
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) 
  {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) 
    {
      Serial.printf("  found 0x%02X\n", addr);
      found++;
    }
  }
  if (!found) Serial.println("  (none found)");
}

// Initialize the ESP32 TWAI driver for 500 kbps CAN communication.
static bool can_init(uint8_t tx_gpio, uint8_t rx_gpio) 
{

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)tx_gpio, (gpio_num_t)rx_gpio, TWAI_MODE_NORMAL);

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
  if (err != ESP_OK) return false;

  err = twai_start();
  return (err == ESP_OK);
}

// Transmit a standard CAN frame and print diagnostic counters if transmission fails.
static bool can_send(uint32_t id, const uint8_t *data, uint8_t dlc) 
{
  twai_message_t m = {};
  m.identifier = id;
  m.extd = 0;
  m.rtr = 0;
  m.data_length_code = dlc;
  for (int i = 0; i < dlc; i++) m.data[i] = data[i];

  esp_err_t err = twai_transmit(&m, pdMS_TO_TICKS(10));
  if (err != ESP_OK) 
  {
    twai_status_info_t st{};
    twai_get_status_info(&st);
    Serial.printf("CAN TX fail id=0x%03lX err=%d tx_err=%lu rx_err=%lu\n",
                  (unsigned long)id, (int)err,
                  (unsigned long)st.tx_error_counter,
                  (unsigned long)st.rx_error_counter);
    return false;
  }
  return true;
}

// Individual sensor/module initialization helpers
static bool init_ads() 
{
  if (!ads.begin(ADS_ADDR, &Wire)) return false;
  ads.setGain(GAIN_SIXTEEN);
  ads.setDataRate(RATE_ADS1115_128SPS);
  vbuf_i = 0;
  vbuf_full = false;
  return true;
}

static bool init_sht() 
{
  return sht3x.begin();
}

static bool init_ms() 
{
  if (!ms.init()) return false;
  ms.setModel(MS5837::MS5837_02BA);
  ms.setFluidDensity(997);
  return true;
}

// Sensor Polling

// Read and smooth the internal pressure sensor signal, then convert it to PSI
// using the calibrated voltage-to-pressure relationship.
static bool read_internal_pressure_psi(float &psi_out) 
{
  if (!ads_ok) return false;
  int16_t raw = ads.readADC_Differential_0_1();
  float volts = ads.computeVolts(raw);
  float vavg = avg_update(volts);

  float psi = (vavg - V0_V) * PSI_PER_VOLT;
  if (psi < 0) psi = 0;

  psi_out = psi;
  return true;
}

// Read the MS5837 and convert pressure to both external PSI and estimated depth.
static bool read_ms5837(float &depth_ft_out, float &ext_psi_out, float &tempC_out) 
{
  if (!ms_ok) return false;

  ms.read();
  float mbar = ms.pressure();
  float depth_m = pressure_mbar_to_depth_m(mbar);
  float tempC = ms.temperature();

  ext_psi_out = mbar_to_psi(mbar);
  depth_ft_out = m_to_ft(depth_m);
  tempC_out = tempC;
  return true;
}

static bool read_sht3x(float &tempC_out, float &rh_out) 
{
  if (!sht_ok) return false;
  if (!sht3x.measure()) return false;

  tempC_out = sht3x.temperature();
  rh_out = sht3x.humidity();
  return true;
}

static bool read_leak_flag() 
{
  int w2 = digitalRead(WATER2);
  int w3 = digitalRead(WATER3);
  if (LEAK_ACTIVE_LOW) return (w2 == LOW) || (w3 == LOW);
  return (w2 == HIGH) || (w3 == HIGH);
}

// Update sensor health state based on whether each sensor produced a valid
// reading recently. Sensors are marked unhealthy if they remain stale longer
// than SENSOR_STALE_MS.
static void update_health_from_reads(uint32_t now,
                                    bool ok_ads_read,
                                    bool ok_ms_read,
                                    bool ok_sht_read) 
{
  if (ok_ads_read) last_good_ads_ms = now;
  if (ok_ms_read)  last_good_ms_ms  = now;
  if (ok_sht_read) last_good_sht_ms = now;

  if (last_good_ads_ms != 0 && (now - last_good_ads_ms) > SENSOR_STALE_MS) ads_ok = false;
  if (last_good_ms_ms  != 0 && (now - last_good_ms_ms)  > SENSOR_STALE_MS) ms_ok  = false;
  if (last_good_sht_ms != 0 && (now - last_good_sht_ms) > SENSOR_STALE_MS) sht_ok = false;
}

// Loop timing
static uint32_t lastA  = 0;
static uint32_t lastB  = 0;
static uint32_t lastHB = 0;
static uint32_t lastDiag = 0;

void setup() 
{
  Serial.begin(115200);
  delay(200);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  delay(50);
  i2c_scan();

  pinMode(WATER2, INPUT_PULLUP);
  pinMode(WATER3, INPUT_PULLUP);

  if (!can_init(CAN_TX, CAN_RX)) 
  {
    Serial.println("TWAI/CAN init failed");
    while (1) delay(1000);
  }

  ads_ok = init_ads();
  sht_ok = init_sht();
  ms_ok  = init_ms();
  Serial.printf("Init: ADS=%d SHT=%d MS=%d\n", ads_ok ? 1 : 0, sht_ok ? 1 : 0, ms_ok ? 1 : 0);

  const uint32_t now = millis();
  next_retry_ads_ms = now + RETRY_PERIOD_MS;
  next_retry_sht_ms = now + RETRY_PERIOD_MS;
  next_retry_ms_ms  = now + RETRY_PERIOD_MS;
}


// Main sensor-node loop: retry missing sensors, publish heartbeat, send
// telemetry frames, and print periodic health diagnostics.
void loop() 
{
  const uint32_t now = millis();

  // Retry init for missing sensors
  if (!ads_ok && now >= next_retry_ads_ms) 
  {
    ads_ok = init_ads();
    Serial.printf("Retry ADS -> %d\n", ads_ok ? 1 : 0);
    next_retry_ads_ms = now + RETRY_PERIOD_MS;
  }

  if (!sht_ok && now >= next_retry_sht_ms) 
  {
    sht_ok = init_sht();
    Serial.printf("Retry SHT -> %d\n", sht_ok ? 1 : 0);
    next_retry_sht_ms = now + RETRY_PERIOD_MS;
  }

  if (!ms_ok && now >= next_retry_ms_ms) 
  {
    ms_ok = init_ms();
    Serial.printf("Retry MS -> %d\n", ms_ok ? 1 : 0);
    next_retry_ms_ms = now + RETRY_PERIOD_MS;
  }

  // Heartbeat
  if (now - lastHB >= HEARTBEAT_PERIOD_MS) 
  {
    lastHB = now;
    static uint8_t hb = 0;
    uint8_t d[1] = { hb++ };
    (void)can_send(ID_SENSE_HEARTBEAT, d, 1);
  }

  // TELEM_A
  if (now - lastA >= TELEM_A_PERIOD_MS) 
  {
    lastA = now;

    float intPsi = 0, depthFt = 0, extPsi = 0, msTempC = 0;
    float shtTempC = 0, rh = 0;

    const bool ok_ads_read = read_internal_pressure_psi(intPsi);
    const bool ok_ms_read  = read_ms5837(depthFt, extPsi, msTempC);
    const bool ok_sht_read = read_sht3x(shtTempC, rh);

    update_health_from_reads(now, ok_ads_read, ok_ms_read, ok_sht_read);

    if (ok_ads_read) last_intPsi = intPsi;
    if (ok_ms_read)  { last_depthFt = depthFt; last_extPsi = extPsi; }
    if (ok_sht_read) last_boxTempC = shtTempC;
    else if (ok_ms_read) last_boxTempC = msTempC;

    uint8_t d[8] = {0};

    // CHANGED: [0..1] depth in centi-feet (ft*100)
    be16_write(&d[0], ft_to_cft_u16(last_depthFt));

    be16_write(&d[2], psi_to_dpsi_u16(last_extPsi));
    be16s_write(&d[4], C_to_dC_i16(last_boxTempC));
    be16_write(&d[6], psi_to_dpsi_u16(last_intPsi));

    (void)can_send(ID_SENSE_TELEM_A, d, 8);
  }

  // TELEM_B
  if (now - lastB >= TELEM_B_PERIOD_MS) 
  {
    lastB = now;

    float shtTempC = 0, rh = 0;
    const bool ok_sht_read = read_sht3x(shtTempC, rh);
    if (ok_sht_read) 
    {
      last_rh = rh;
      last_good_sht_ms = now;
      sht_ok = true;
    }

    float rh_use = last_rh;
    if (rh_use < 0) rh_use = 0;
    if (rh_use > 100) rh_use = 100;

    const bool leak = read_leak_flag();

    uint8_t flags = 0;
    if (leak)   flags |= 0x01;
    if (ads_ok) flags |= 0x02;
    if (ms_ok)  flags |= 0x04;
    if (sht_ok) flags |= 0x08;

    uint8_t d[2] = {0};
    d[0] = (uint8_t)lroundf(rh_use);
    d[1] = flags;

    (void)can_send(ID_SENSE_TELEM_B, d, 2);

    Serial.printf("TELEM_B: RH=%u flags=0x%02X (ADS=%d MS=%d SHT=%d leak=%d)\n",
                  d[0], d[1], ads_ok ? 1 : 0, ms_ok ? 1 : 0, sht_ok ? 1 : 0, leak ? 1 : 0);
  }

  // Health diagnostic
  if (now - lastDiag >= 1000) 
  {
    lastDiag = now;
    twai_status_info_t st{};
    twai_get_status_info(&st);
    Serial.printf("DIAG: ADS=%d MS=%d SHT=%d  tx_err=%lu rx_err=%lu\n",
                  ads_ok ? 1 : 0, ms_ok ? 1 : 0, sht_ok ? 1 : 0,
                  (unsigned long)st.tx_error_counter,
                  (unsigned long)st.rx_error_counter);
  }

  delay(2);
}