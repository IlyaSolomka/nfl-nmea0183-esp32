#include <Arduino.h>
#include <NMEA0183.h>
#include <NMEA0183Msg.h>
#include <NMEA0183Messages.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ctype.h>
#include <math.h>

HardwareSerial &NMEA0183Port=Serial2;
tNMEA0183 NMEA0183;

//need to change these before running
const char *nflServerName = "https://noforeignland-uat.com/home/api/v1/boat/tracking/track";
const char *defaultSsid = "YourWiFiSSID";
const char *defaultWiFiPassword = "12345678";
const char *boatApiKey = "2158c1d7-ff4f-4ea0-ae0c-2efbec6acba4";
// This API key is for testing only and should not be used in production. Will be changed to a valid key soon.
const char *nflPluginApiKey = "20e9d116-7f42-4dd5-aecd-a411759f99bb";

const uint32_t sendIntervalMinutes = 1;
const uint32_t sendIntervalMs = sendIntervalMinutes * 60UL * 1000UL;
const size_t rmcBufferCapacity = 100;
const double maxCoordinateJumpMeters = 100.0;
const double minSendDistanceMeters = 100.0;
const uint32_t wifiConnectTimeoutMs = 15000;
const uint32_t wifiReconnectIntervalMs = 10000;

struct RmcFix {
  uint64_t unixMilliseconds;
  double latitude;
  double longitude;
};

RmcFix rmcBuffer[rmcBufferCapacity] = {};
size_t rmcBufferStart = 0;
size_t rmcBufferCount = 0;
RmcFix lastSentRmcFix = {};
bool hasLastSentRmcFix = false;
uint32_t lastWifiConnectAttemptTime = 0;
wl_status_t lastWifiStatus = WL_DISCONNECTED;


bool TryGetUnixMillisecondsFromRmc(const tNMEA0183Msg &message, uint64_t &unixMilliseconds) {
  if (!message.IsMessageCode("RMC")) {
    return false;
  }

  const char *utcTime = message.Field(0);
  if (utcTime == nullptr || utcTime[0] == '\0') {
    return false;
  }

  time_t unixSeconds = 0;
  tRMC rmc;
  if (!NMEA0183ParseRMC(message, rmc, &unixSeconds)) {
    return false;
  }

  uint16_t fractionalMilliseconds = 0;
  const char *fraction = strchr(utcTime, '.');
  if (fraction != nullptr) {
    uint16_t scale = 100;
    for (const char *digit = fraction + 1; *digit >= '0' && *digit <= '9' && scale > 0; ++digit) {
      fractionalMilliseconds += static_cast<uint16_t>((*digit - '0') * scale);
      scale /= 10;
    }
  }

  unixMilliseconds = static_cast<uint64_t>(unixSeconds) * 1000ULL + fractionalMilliseconds;
  return true;
}

bool TryParseNmeaCoordinate(const char *rawCoordinate, char direction, double &decimalDegrees) {
  if (rawCoordinate == nullptr || rawCoordinate[0] == '\0') {
    return false;
  }

  double value = atof(rawCoordinate);
  if (value <= 0.0) {
    return false;
  }

  int degrees = static_cast<int>(value / 100.0);
  double minutes = value - static_cast<double>(degrees) * 100.0;
  decimalDegrees = static_cast<double>(degrees) + minutes / 60.0;

  if (direction == 'S' || direction == 'W') {
    decimalDegrees = -decimalDegrees;
  } else if (direction != 'N' && direction != 'E') {
    return false;
  }

  return true;
}

double DegreesToRadians(double degrees) {
  return degrees * PI / 180.0;
}

double CalculateDistanceMeters(const RmcFix &left, const RmcFix &right) {
  const double latitudeDelta = DegreesToRadians(right.latitude - left.latitude);
  const double longitudeDelta = DegreesToRadians(right.longitude - left.longitude);
  const double leftLatitude = DegreesToRadians(left.latitude);
  const double rightLatitude = DegreesToRadians(right.latitude);

  const double sinLatitude = sin(latitudeDelta / 2.0);
  const double sinLongitude = sin(longitudeDelta / 2.0);
  const double a = sinLatitude * sinLatitude
    + cos(leftLatitude) * cos(rightLatitude) * sinLongitude * sinLongitude;
  const double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

  return 6371000.0 * c;
}

String UrlEncode(const String &value) {
  String encoded;
  encoded.reserve(value.length() * 3);

  for (size_t i = 0; i < value.length(); ++i) {
    unsigned char c = static_cast<unsigned char>(value[i]);
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      encoded += static_cast<char>(c);
    } else {
      char hex[4];
      snprintf(hex, sizeof(hex), "%%%02X", c);
      encoded += hex;
    }
  }

  return encoded;
}

bool TryGetRmcFix(const tNMEA0183Msg &message, RmcFix &fix) {
  if (!TryGetUnixMillisecondsFromRmc(message, fix.unixMilliseconds)) {
    return false;
  }

  const char *lat = message.Field(2);
  const char *latDir = message.Field(3);
  const char *lon = message.Field(4);
  const char *lonDir = message.Field(5);
  if (latDir == nullptr || lonDir == nullptr || latDir[0] == '\0' || lonDir[0] == '\0') {
    return false;
  }

  return TryParseNmeaCoordinate(lat, latDir[0], fix.latitude)
    && TryParseNmeaCoordinate(lon, lonDir[0], fix.longitude);
}

bool HasBufferedRmcFix() {
  return rmcBufferCount > 0;
}

const RmcFix &GetLastBufferedRmcFix() {
  const size_t lastIndex = (rmcBufferStart + rmcBufferCount - 1) % rmcBufferCapacity;
  return rmcBuffer[lastIndex];
}

bool IsCoordinateJumpValid(const RmcFix &fix) {
  if (!HasBufferedRmcFix()) {
    return true;
  }

  return CalculateDistanceMeters(GetLastBufferedRmcFix(), fix) <= maxCoordinateJumpMeters;
}

bool ShouldSendFix(const RmcFix &fix) {
  if (!hasLastSentRmcFix) {
    return true;
  }

  return CalculateDistanceMeters(lastSentRmcFix, fix) >= minSendDistanceMeters;
}

void AppendRmcFixToBuffer(const RmcFix &fix) {
  if (rmcBufferCount < rmcBufferCapacity) {
    const size_t index = (rmcBufferStart + rmcBufferCount) % rmcBufferCapacity;
    rmcBuffer[index] = fix;
    ++rmcBufferCount;
    return;
  }

  rmcBuffer[rmcBufferStart] = fix;
  rmcBufferStart = (rmcBufferStart + 1) % rmcBufferCapacity;
}

String BuildTrackJson(const RmcFix &fix) {
  return "[[" + String(fix.unixMilliseconds)
    + "," + String(fix.latitude, 6)
    + "," + String(fix.longitude, 6)
    + "]]";
}

String BuildNflFormBody(const RmcFix &fix) {
  return "timestamp=" + String(fix.unixMilliseconds)
    + "&track=" + UrlEncode(BuildTrackJson(fix))
    + "&boatApiKey=" + UrlEncode(String(boatApiKey));
}

void PrintRmcFix(const RmcFix &fix) {
  Serial.print("unix_ms=");
  Serial.print(static_cast<unsigned long long>(fix.unixMilliseconds));
  Serial.print(" lat=");
  Serial.print(String(fix.latitude, 6));
  Serial.print(" lon=");
  Serial.println(String(fix.longitude, 6));
}

const char *WifiStatusToString(wl_status_t status) {
  switch (status) {
    case WL_IDLE_STATUS:
      return "idle";
    case WL_NO_SSID_AVAIL:
      return "ssid-unavailable";
    case WL_SCAN_COMPLETED:
      return "scan-completed";
    case WL_CONNECTED:
      return "connected";
    case WL_CONNECT_FAILED:
      return "connect-failed";
    case WL_CONNECTION_LOST:
      return "connection-lost";
    case WL_DISCONNECTED:
      return "disconnected";
    default:
      return "unknown";
  }
}

void LogWifiStatusIfChanged() {
  const wl_status_t currentStatus = WiFi.status();
  if (currentStatus == lastWifiStatus) {
    return;
  }

  Serial.print("WiFi status: ");
  Serial.println(WifiStatusToString(currentStatus));
  if (currentStatus == WL_CONNECTED) {
    Serial.print("WiFi IP: ");
    Serial.println(WiFi.localIP());
  }

  lastWifiStatus = currentStatus;
}

void StartWifiConnectionAttempt() {
  Serial.printf("Connecting to WiFi SSID '%s'...\n", defaultSsid);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, false);
  WiFi.begin(defaultSsid, defaultWiFiPassword);
  lastWifiConnectAttemptTime = millis();
}

bool EnsureWifiConnected(bool waitForConnection) {
  LogWifiStatusIfChanged();
  if (WiFi.status() == WL_CONNECTED) {
    return true;
  }

  const uint32_t now = millis();
  if (lastWifiConnectAttemptTime == 0
      || now - lastWifiConnectAttemptTime >= wifiReconnectIntervalMs) {
    StartWifiConnectionAttempt();
  }

  if (!waitForConnection) {
    LogWifiStatusIfChanged();
    return WiFi.status() == WL_CONNECTED;
  }

  const uint32_t waitStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - waitStart < wifiConnectTimeoutMs) {
    delay(250);
    LogWifiStatusIfChanged();
  }

  LogWifiStatusIfChanged();
  return WiFi.status() == WL_CONNECTED;
}

bool SendToApi(const String &formBody) {
  if (!EnsureWifiConnected(true)) {
    Serial.println("WiFi not connected; cannot send data.");
    return false;
  }

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  const char *serverName = nflServerName;
  http.begin(client, serverName);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  http.addHeader("X-NFL-API-Key", nflPluginApiKey);
  Serial.printf("POST %s\n", serverName);
  Serial.println("Form body:");
  Serial.println(formBody);
  int httpResponseCode = http.POST(formBody);
  bool isSuccessful = false;
  if (httpResponseCode > 0) {
    String response = http.getString();
    Serial.printf("HTTPS response code: %d\nResponse: %s\n", httpResponseCode, response.c_str());
    isSuccessful = httpResponseCode >= 200 && httpResponseCode < 300;
  } else {
    Serial.printf("HTTPS POST error: %s\n", http.errorToString(httpResponseCode).c_str());
  }
  http.end();
  return isSuccessful;
}

void HandleRmcMessage(const tNMEA0183Msg &message) {
  RmcFix fix = {};
  if (!TryGetRmcFix(message, fix)) {
    Serial.println("Failed to parse RMC fix");
    return;
  }

  if (!IsCoordinateJumpValid(fix)) {
    Serial.print("Dropped RMC fix; jump exceeds ");
    Serial.print(maxCoordinateJumpMeters);
    Serial.println(" meters");
    return;
  }

  AppendRmcFixToBuffer(fix);
  PrintRmcFix(fix);
}

void setup() {
  Serial.begin(115200);
  //Serial2.begin(4800, SERIAL_8N1, 16, 17);
  NMEA0183Port.begin(4800);
  NMEA0183.SetMessageStream(&NMEA0183Port,3);
  NMEA0183.Open();
  EnsureWifiConnected(false);

}

uint32_t lastUpdateTime = 0;

void loop() {
  EnsureWifiConnected(false);

  tNMEA0183Msg message;
  if (millis() - lastUpdateTime > sendIntervalMs) {
    bool hasNewBufferedFix = false;
    while (NMEA0183.GetMessage(message)) {
      Serial.print(message.Sender());
      Serial.print(message.MessageCode()); 
      Serial.print(" ");
      if (message.IsMessageCode("RMC")) {
        const size_t bufferedBefore = rmcBufferCount;
        HandleRmcMessage(message);
        hasNewBufferedFix = hasNewBufferedFix || (rmcBufferCount != bufferedBefore);
      }
      Serial.print("\n");
    }

    if (hasNewBufferedFix && HasBufferedRmcFix()) {
      const RmcFix &lastFix = GetLastBufferedRmcFix();
      if (!ShouldSendFix(lastFix)) {
        Serial.println("Skipping send; latest fix is within 100 meters of the last sent fix");
      } else if (SendToApi(BuildNflFormBody(lastFix))) {
        lastSentRmcFix = lastFix;
        hasLastSentRmcFix = true;
      }
    }

    lastUpdateTime = millis();
  }
}
