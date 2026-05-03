# NFL NMEA0183 Gateway

ESP32-based tracker that reads NMEA 0183 `RMC` messages from `Serial2`, filters unrealistic position jumps, and sends the latest valid position to the NoForeignLand tracking API.

## What it does

- Reads incoming NMEA 0183 sentences from `Serial2` at `4800` baud.
- Parses only `RMC` messages.
- Converts NMEA latitude and longitude into decimal degrees.
- Keeps a rolling buffer of the last 100 accepted `RMC` fixes.
- Rejects a new fix if its distance from the previously accepted fix is greater than 100 meters.
- Stores the last successfully sent fix and skips sending if the latest valid fix is closer than 100 meters to it.
- Sends only the latest accepted fix to the NoForeignLand API.
- Sends data once per configured interval, currently every 1 minute.
- Reconnects to Wi-Fi automatically if the connection is lost.

## Hardware and software

- ESP32 devboard
- Arduino framework via PlatformIO
- NMEA 0183 source connected to `Serial2` via RS422 adapter

## Configuration

The current project keeps runtime settings directly in `src/main.cpp`:

- Wi-Fi SSID and password
- NoForeignLand plugin API key
- Boat API key
- Send interval in minutes
- Maximum allowed coordinate jump in meters
- Minimum distance from the last sent point before sending again
- RMC buffer size
- Wi-Fi reconnect timing

Main constants:

- `sendIntervalMinutes = 1`
- `maxCoordinateJumpMeters = 100.0`
- `minSendDistanceMeters = 100.0`
- `rmcBufferCapacity = 100`
- `wifiConnectTimeoutMs = 15000`
- `wifiReconnectIntervalMs = 10000`

Before publishing or deploying, replace the hardcoded credentials with your own values.


## Monitor serial output

```bash
platformio device monitor
```

## How filtering works

Each new `RMC` fix is compared against the last accepted fix using great-circle distance.
If the jump is greater than 100 meters, the fix is ignored and not sent.
Accepted fixes are stored in a 100-entry rolling buffer so the device keeps a short local history.

Before sending, the latest valid fix is also compared against the last successfully sent fix.
If the distance is less than `minSendDistanceMeters`, the request is skipped.

## Wi-Fi behavior

The device starts in station mode and attempts to connect to the configured network.
If Wi-Fi drops, it retries periodically and waits briefly for reconnection before sending data to the API.

## License

MIT License
