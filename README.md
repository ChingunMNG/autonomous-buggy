# Autonomous Buggy

A team-built autonomous buggy (Arduino UNO R4 WiFi) that follows a track with IR sensors, tracks distance and speed with wheel encoders, stops for obstacles with an ultrasonic sensor, reads HuskyLens AprilTags to change speed and turn at junctions, and streams telemetry to a Processing GUI over WiFi with remote start/stop. The team passed all three challenge levels (Bronze, Silver, Gold) with the top result.

University team project (Trinity College Dublin, module 2E10).

## My contribution

- PID speed control from wheel-encoder feedback
- Ultrasonic object following (second PID) and obstacle detection
- Wiring of the HuskyLens, wheel encoders and battery

The rest of the system was built by the team.

## Repository layout

```
firmware/buggy_gold/                  Gold-challenge Arduino firmware
gui/silver_original/                  Processing GUI from the Silver stage (original)
gui/gold_reconstructed/               Processing GUI written to match the Gold firmware (see below)
docs/2E10_Final_Report.pdf            Team report: block diagrams, schematic, pseudocode
```

## How it works

- **Line following:** two IR sensors; both on the line = straight, one off = steer back.
- **Speed control:** PID on wheel speed (rev/s) from the encoders, smoothed with a 10-sample rolling average. The set-point comes from AprilTags (speed-up / slow-down).
- **AprilTags (HuskyLens):** four tags: speed up, slow down, right junction, left junction. A tag below a minimum width is ignored. Junction tags set a flag so the turn is deferred until the buggy reaches the junction (both IR sensors off the line), then the turn runs until the line is found or 10 cm is travelled.
- **Obstacles:** the buggy stops when an object is between 2 and 8 cm away.
- **Follow mode:** a second PID holds a set distance behind a moving object using the ultrasonic sensor. The function exists in the Gold firmware but the Gold main loop does not call it (it was a Silver-challenge feature).
- **WiFi:** the Arduino is a WiFi access point (`192.168.4.1`, TCP port 5200).

### Gold protocol

- PC to buggy: `speedCm,follow,moving,rpsFlag\n` (the team report describes sending it every 200 ms; the Gold firmware only uses `moving` and `rpsFlag`)
- Buggy to PC, every 500 ms: `distance_cm,object_cm,rps,tag,junctionExpected\n`

## About the two GUIs

- `gui/silver_original/` is the team's original Silver-stage GUI. It uses a simpler command set (`G`, `S`, `M1`, `M2`) and **will not work with the Gold firmware**.
- `gui/gold_reconstructed/` is a **new sketch written afterwards** to match the Gold firmware's protocol, because the team's original Gold GUI was not available. It has not been tested against the physical buggy, and it is not the original team code. Set `LAP_CM` to your track length.

## Setup

Arduino IDE with the `PID_v1` and HuskyLens libraries (`HUSKYLENS`), plus the `WiFiS3` core. Set your own access-point name and password in `firmware/buggy_gold/buggy_gold.ino` (the published values are placeholders). Open the Processing sketch and join the buggy's WiFi network first.

## Known issues

- Telemetry is sent every 500 ms (the report quotes a faster rate).
- A queued junction turn stays queued until a junction is detected.
- The team report notes one demo lap where the buggy turned at a junction after its tag had been removed.
- Written as a single `.ino` file with no version control; the team report discusses modularising it.
