#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------- I2C / PCA / MPU ----------------

#define SDA_PIN 4
#define SCL_PIN 5

#define PCA_ADDR 0x70
#define MPU_ADDR 0x68
#define NUM_SENSORS 8

Adafruit_MPU6050 mpu[NUM_SENSORS];
bool sensorWorking[NUM_SENSORS] = {false};

// ---------------- MicroSD SPI ----------------

#define SD_CS   9
#define SD_SCK  10
#define SD_MOSI 11
#define SD_MISO 12

SPIClass spi = SPIClass(FSPI);
File dataFile;

// ---------------- Wi-Fi ----------------

const char* ssid = "ESP32_GYRO_LOG";
const char* password = "12345678";

WebServer server(80);

// ---------------- Speed / logging options ----------------

#define I2C_CLOCK_HZ 400000

// 0 = fastest recording. 1 = prints occasional live data.
#define LIVE_SERIAL 0
#define LIVE_SERIAL_EVERY_N_SAMPLES 20

// Fewer decimals makes CSV writing faster and file smaller.
#define CSV_DECIMALS 3

#define FLUSH_EVERY_N_SAMPLES 148

// ---------------- Complementary filter ----------------

// 1 = correct X/Y drift using accelerometer.
// Z/yaw cannot be corrected by MPU6050 alone.
#define USE_COMPLEMENTARY_FILTER 1

const float COMPLEMENTARY_ALPHA = 0.98;

// ---------------- Gyro / angle values ----------------

float gx_deg_v[NUM_SENSORS] = {0};
float gy_deg_v[NUM_SENSORS] = {0};
float gz_deg_v[NUM_SENSORS] = {0};

double gx_deg[NUM_SENSORS] = {0};
double gy_deg[NUM_SENSORS] = {0};
double gz_deg[NUM_SENSORS] = {0};

float xAverage[NUM_SENSORS] = {0};
float yAverage[NUM_SENSORS] = {0};
float zAverage[NUM_SENSORS] = {0};

// Accelerometer angle values for X/Y drift correction
float accelRoll[NUM_SENSORS] = {0};
float accelPitch[NUM_SENSORS] = {0};
float rollAverage[NUM_SENSORS] = {0};
float pitchAverage[NUM_SENSORS] = {0};

// ---------------- Sampling ----------------

const float SAMPLE_RATE_HZ = 148.0;
const unsigned long SAMPLE_INTERVAL_US = (unsigned long)(1000000.0 / SAMPLE_RATE_HZ);

unsigned long nextSampleTime = 0;
unsigned long sampleCount = 0;

bool loggingActive = false;

unsigned long lastTime = 0;
unsigned long loggingStartTime = 0;

float deltaTime = 0;

int a = 0;
const int Amax = 1000;

char csvLine[2300];

// --------------------------------------------------
// Helper functions

void replaceDotsWithCommas(char* text) {
  for (int i = 0; text[i] != '\0'; i++) {
    if (text[i] == '.') {
      text[i] = ',';
    }
  }
}

int appendFloat(char* buffer, int pos, size_t bufferSize, double value) {
#if CSV_DECIMALS == 6
  pos += snprintf(buffer + pos, bufferSize - pos, ";%.6f", value);
#elif CSV_DECIMALS == 4
  pos += snprintf(buffer + pos, bufferSize - pos, ";%.4f", value);
#else
  pos += snprintf(buffer + pos, bufferSize - pos, ";%.3f", value);
#endif
  return pos;
}

double wrapAngle180(double angle) {
  while (angle > 180.0) angle -= 360.0;
  while (angle < -180.0) angle += 360.0;
  return angle;
}

// Accelerometer-based roll and pitch in degrees.
void calculateAccelAngles(const sensors_event_t &accel, float &roll, float &pitch) {
  roll = atan2(accel.acceleration.y, accel.acceleration.z) * 180.0 / PI;

  pitch = atan2(
    -accel.acceleration.x,
    sqrt(
      accel.acceleration.y * accel.acceleration.y +
      accel.acceleration.z * accel.acceleration.z
    )
  ) * 180.0 / PI;
}

// --------------------------------------------------
// PCA channel selection

void pcaSelect(uint8_t channel) {
  if (channel > 7) return;

  Wire.beginTransmission(PCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

// --------------------------------------------------
// Read WHO_AM_I register

bool readWhoAmI(uint8_t channel, uint8_t &whoami) {
  pcaSelect(channel);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  Wire.requestFrom(MPU_ADDR, (uint8_t)1);

  if (Wire.available()) {
    whoami = Wire.read();
    return true;
  }

  return false;
}

// --------------------------------------------------
// Test and initialize all IMUs

void testAllIMUs() {
  Serial.println("Testing all PCA channels...");

  for (int i = 0; i < NUM_SENSORS; i++) {
    pcaSelect(i);

    uint8_t whoami = 0;

    Serial.print("PCA channel ");
    Serial.print(i);
    Serial.print(": ");

    if (!readWhoAmI(i, whoami)) {
      sensorWorking[i] = false;
      Serial.println("No response");
      continue;
    }

    Serial.print("WHO_AM_I = 0x");
    if (whoami < 16) Serial.print("0");
    Serial.print(whoami, HEX);

    if (whoami != 0x68) {
      sensorWorking[i] = false;
      Serial.println(" -> skipped, not compatible with Adafruit MPU6050");
      continue;
    }

    pcaSelect(i);

    if (mpu[i].begin(MPU_ADDR, &Wire)) {
      sensorWorking[i] = true;

      mpu[i].setAccelerometerRange(MPU6050_RANGE_8_G);
      mpu[i].setGyroRange(MPU6050_RANGE_500_DEG);
      mpu[i].setFilterBandwidth(MPU6050_BAND_21_HZ);

      Serial.println(" -> WORKING");
    } else {
      sensorWorking[i] = false;
      Serial.println(" -> Adafruit init failed");
    }
  }

  Serial.println("IMU test finished.");

  Serial.print("Working channels: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sensorWorking[i]) {
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" ");
    }
  }
  Serial.println();

  Serial.print("Skipped channels: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sensorWorking[i]) {
      Serial.print("CH");
      Serial.print(i);
      Serial.print(" ");
    }
  }
  Serial.println();
}

// --------------------------------------------------
// CSV

void writeCSVHeader() {
  dataFile.print("sample;time_us");

  for (int i = 0; i < NUM_SENSORS; i++) {
    dataFile.print(";S"); dataFile.print(i); dataFile.print("_gx_deg");
    dataFile.print(";S"); dataFile.print(i); dataFile.print("_gy_deg");
    dataFile.print(";S"); dataFile.print(i); dataFile.print("_gz_deg");
  }

  dataFile.println();
}

// --------------------------------------------------
// Start / stop logging

void startLogging() {
  if (loggingActive) {
    return;
  }

  for (int i = 0; i < NUM_SENSORS; i++) {
    gx_deg_v[i] = 0;
    gy_deg_v[i] = 0;
    gz_deg_v[i] = 0;

    gx_deg[i] = 0;
    gy_deg[i] = 0;
    gz_deg[i] = 0;

    xAverage[i] = 0;
    yAverage[i] = 0;
    zAverage[i] = 0;

    accelRoll[i] = 0;
    accelPitch[i] = 0;
    rollAverage[i] = 0;
    pitchAverage[i] = 0;
  }

  a = 0;
  sampleCount = 0;

  loggingStartTime = micros();
  lastTime = loggingStartTime;
  nextSampleTime = loggingStartTime;

  if (SD.exists("/gyro_log.csv")) {
    SD.remove("/gyro_log.csv");
  }

  dataFile = SD.open("/gyro_log.csv", FILE_WRITE);

  if (!dataFile) {
    Serial.println("ERROR: Could not open gyro_log.csv");
    return;
  }

  writeCSVHeader();
  dataFile.flush();

  loggingActive = true;

  Serial.println("Logging STARTED.");
  Serial.println("Calibration started. Keep all working sensors completely still.");
}

void stopLogging() {
  if (!loggingActive) {
    return;
  }

  loggingActive = false;

  dataFile.flush();
  dataFile.close();

  Serial.println("Logging STOPPED.");
  Serial.print("Total samples written: ");
  Serial.println(sampleCount);
}

// --------------------------------------------------
// Web page and handlers

String makePage() {
  String html = "";

  html += "<html><head>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<style>";
  html += "body{font-family:Arial;text-align:center;margin-top:40px;}";
  html += "button{font-size:24px;padding:15px 30px;margin:10px;}";
  html += ".start{background:#4CAF50;color:white;}";
  html += ".stop{background:#f44336;color:white;}";
  html += ".download{background:#2196F3;color:white;}";
  html += "</style>";
  html += "</head><body>";

  html += "<h2>ESP32 8-IMU Gyro Logger</h2>";

  html += "<p>Status: ";
  if (loggingActive) {
    html += "<b style='color:green;'>LOGGING</b>";
  } else {
    html += "<b style='color:red;'>STOPPED</b>";
  }
  html += "</p>";

  html += "<p>Samples written: ";
  html += String(sampleCount);
  html += "</p>";
  

  html += "<p>Working channels: ";
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sensorWorking[i]) {
      html += "CH";
      html += String(i);
      html += " ";
    }
  }
  html += "</p>";

  html += "<p>Skipped channels: ";
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sensorWorking[i]) {
      html += "CH";
      html += String(i);
      html += " ";
    }
  }
  html += "</p>";

  html += "<a href='/start'><button class='start'>Start Logging</button></a><br>";
  html += "<a href='/stop'><button class='stop'>Stop Logging</button></a><br>";
  html += "<a href='/download'><button class='download'>Download CSV</button></a><br>";

  html += "<p>Refresh page to update sample count.</p>";

  html += "</body></html>";

  return html;
}

void handleRoot() {
  server.send(200, "text/html", makePage());
}

void handleStart() {
  startLogging();
  server.send(200, "text/html", makePage());
}

void handleStop() {
  stopLogging();
  server.send(200, "text/html", makePage());
}

void handleDownload() {
  if (loggingActive) {
    server.send(400, "text/plain", "Stop logging before downloading the CSV file.");
    return;
  }

  File file = SD.open("/gyro_log.csv");

  if (!file) {
    server.send(404, "text/plain", "gyro_log.csv not found.");
    return;
  }

  server.streamFile(file, "text/csv");
  file.close();
}

// --------------------------------------------------
// Setup

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Starting final 8-IMU gyro logger...");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() == 0) {
    Serial.println("PCA9548A found at 0x70.");
  } else {
    Serial.println("ERROR: PCA9548A not found at 0x70.");
  }

  testAllIMUs();

  spi.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);

  if (!SD.begin(SD_CS, spi)) {
    Serial.println("ERROR: SD card failed.");
    while (1) delay(1000);
  }

  Serial.println("SD card initialized.");

  WiFi.softAP(ssid, password);

  IPAddress IP = WiFi.softAPIP();

  Serial.println("Wi-Fi started.");
  Serial.print("SSID: ");
  Serial.println(ssid);
  Serial.print("Password: ");
  Serial.println(password);
  Serial.print("Open in browser: http://");
  Serial.println(IP);

  server.on("/", handleRoot);
  server.on("/start", handleStart);
  server.on("/stop", handleStop);
  server.on("/download", handleDownload);

  server.begin();

  Serial.println("Web server started.");
}

// --------------------------------------------------
// Main loop

void loop() {
  server.handleClient();

  if (!loggingActive) {
    return;
  }

  unsigned long now = micros();

  if ((long)(now - nextSampleTime) < 0) {
    return;
  }

  deltaTime = (now - lastTime) / 1000000.0;
  lastTime = now;
  nextSampleTime += SAMPLE_INTERVAL_US;

  // Prevent many immediate catch-up samples if one loop is delayed.
  if ((long)(micros() - nextSampleTime) > (long)SAMPLE_INTERVAL_US) {
    nextSampleTime = micros() + SAMPLE_INTERVAL_US;
  }

  unsigned long t = micros();
  unsigned long elapsedTimeUs = t - loggingStartTime;

  // Read all working sensors
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sensorWorking[i]) {
      gx_deg_v[i] = 0;
      gy_deg_v[i] = 0;
      gz_deg_v[i] = 0;
      continue;
    }

    pcaSelect(i);

    sensors_event_t accel, gyro, temp;
    mpu[i].getEvent(&accel, &gyro, &temp);

    gx_deg_v[i] = gyro.gyro.x * 180.0 / PI;
    gy_deg_v[i] = gyro.gyro.y * 180.0 / PI;
    gz_deg_v[i] = gyro.gyro.z * 180.0 / PI;

    calculateAccelAngles(accel, accelRoll[i], accelPitch[i]);

    if (a < Amax) {
      xAverage[i] += gx_deg_v[i];
      yAverage[i] += gy_deg_v[i];
      zAverage[i] += gz_deg_v[i];

      rollAverage[i] += accelRoll[i];
      pitchAverage[i] += accelPitch[i];
    }
  }

  // Calibration stage
  if (a < Amax) {
    a++;

    if (a % 100 == 0) {
      Serial.print("Calibration sample: ");
      Serial.println(a);
    }

    return;
  }

  // Finish calibration once, then reset timer so CSV starts near 0
  if (a == Amax) {
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (!sensorWorking[i]) {
        Serial.print("Sensor ");
        Serial.print(i);
        Serial.println(" skipped, average not calculated.");
        continue;
      }

      xAverage[i] /= Amax;
      yAverage[i] /= Amax;
      zAverage[i] /= Amax;

      rollAverage[i] /= Amax;
      pitchAverage[i] /= Amax;

      Serial.print("Sensor ");
      Serial.print(i);
      Serial.print(" gyro avg X=");
      Serial.print(xAverage[i], 6);
      Serial.print(" Y=");
      Serial.print(yAverage[i], 6);
      Serial.print(" Z=");
      Serial.print(zAverage[i], 6);
      Serial.print(" | accel baseline roll=");
      Serial.print(rollAverage[i], 3);
      Serial.print(" pitch=");
      Serial.println(pitchAverage[i], 3);
    }

    a++;
    Serial.println("Calibration finished. Timer reset.");

    loggingStartTime = micros();
    lastTime = loggingStartTime;
    nextSampleTime = loggingStartTime;
    sampleCount = 0;

    return;
  }

  // Build one complete CSV row in RAM
  int pos = 0;
  pos += snprintf(csvLine + pos, sizeof(csvLine) - pos, "%lu;%lu", sampleCount, elapsedTimeUs);

  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sensorWorking[i]) {
      pos += snprintf(csvLine + pos, sizeof(csvLine) - pos, ";;;");
      continue;
    }

    // Continuous gyro drift correction
    gx_deg_v[i] -= xAverage[i];
    gy_deg_v[i] -= yAverage[i];
    gz_deg_v[i] -= zAverage[i];

#if USE_COMPLEMENTARY_FILTER
    // Gyro prediction
    double gxGyroOnly = gx_deg[i] + gx_deg_v[i] * deltaTime;
    double gyGyroOnly = gy_deg[i] + gy_deg_v[i] * deltaTime;

    // Accelerometer relative angle compared to starting position
    double accelRollRelative = wrapAngle180(accelRoll[i] - rollAverage[i]);
    double accelPitchRelative = wrapAngle180(accelPitch[i] - pitchAverage[i]);

    // X/Y drift correction
    gx_deg[i] = COMPLEMENTARY_ALPHA * gxGyroOnly + (1.0 - COMPLEMENTARY_ALPHA) * accelRollRelative;
    gy_deg[i] = COMPLEMENTARY_ALPHA * gyGyroOnly + (1.0 - COMPLEMENTARY_ALPHA) * accelPitchRelative;

    // Z/yaw remains gyro-only
    gz_deg[i] += gz_deg_v[i] * deltaTime;
#else
    gx_deg[i] += gx_deg_v[i] * deltaTime;
    gy_deg[i] += gy_deg_v[i] * deltaTime;
    gz_deg[i] += gz_deg_v[i] * deltaTime;
#endif

    gx_deg[i] = wrapAngle180(gx_deg[i]);
    gy_deg[i] = wrapAngle180(gy_deg[i]);
    gz_deg[i] = wrapAngle180(gz_deg[i]);

    // Write only calculated angles
    pos = appendFloat(csvLine, pos, sizeof(csvLine), gx_deg[i]);
    pos = appendFloat(csvLine, pos, sizeof(csvLine), gy_deg[i]);
    pos = appendFloat(csvLine, pos, sizeof(csvLine), gz_deg[i]);
  }

  pos += snprintf(csvLine + pos, sizeof(csvLine) - pos, "\n");
  replaceDotsWithCommas(csvLine);

  dataFile.print(csvLine);

#if LIVE_SERIAL
  if (sampleCount % LIVE_SERIAL_EVERY_N_SAMPLES == 0) {
    Serial.print("sample=");
    Serial.print(sampleCount);
    Serial.print(" time_us=");
    Serial.print(elapsedTimeUs);

    for (int i = 0; i < NUM_SENSORS; i++) {
      if (sensorWorking[i]) {
        Serial.print(" | S");
        Serial.print(i);
        Serial.print(" gx=");
        Serial.print(gx_deg[i], 2);
        Serial.print(" gy=");
        Serial.print(gy_deg[i], 2);
        Serial.print(" gz=");
        Serial.print(gz_deg[i], 2);
      }
    }

    Serial.println();
  }
#endif

  sampleCount++;

  if (sampleCount % FLUSH_EVERY_N_SAMPLES == 0) {
    dataFile.flush();

#if LIVE_SERIAL
    Serial.print("Samples written: ");
    Serial.println(sampleCount);
#endif
  }
}
