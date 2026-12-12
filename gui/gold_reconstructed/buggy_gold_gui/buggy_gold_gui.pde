/*
  Buggy Gold GUI  (reconstructed to match GoldwithPID.ino)

  NOTE: This is a NEW sketch written to match the Gold firmware's serial/TCP
  protocol. It is NOT the original team GUI. It has not been run against the buggy.

  Protocol (from GoldwithPID.ino):
    PC -> buggy, every 200 ms:   "speedCm,follow,moving,rpsFlag\n"
        speedCm : ignored by the Gold firmware (speed comes from AprilTags)
        follow  : parsed but unused by the Gold loop
        moving  : 1 = run, 0 = stop
        rpsFlag : 0 = buggy has not moved for 500 ms (firmware boosts voltage), 1 = moving
    buggy -> PC, every 500 ms:   "distance_cm,object_cm,rps,tag,junctionExpected\n"
        tag : -1 none, 1 speed up, 2 slow down, 3 right junction, 4 left junction,
              5 tag seen but too small to read
  Buggy WiFi access point: 192.168.4.1, TCP port 5200.
*/

import processing.net.*;

// ---- connection ----
final String ARDUINO_IP = "192.168.4.1";
final int ARDUINO_PORT = 5200;
Client myClient;
int lastConnectAttempt = -5000;

// ---- telemetry from buggy ----
int distanceTravelled = 0;   // cm
int distanceFromObject = 0;  // cm (0 = no echo)
float speedRPS = 0;
int currentTag = -1;
boolean junctionExpected = false;
int lastTag = -1;            // last readable tag (1-4)
int lastTagTime = -10000;    // when it was first seen

// ---- command state ----
boolean running = false;
int lastSend = 0;
int lastMoveTime = 0;
int prevDistance = 0;
final int SEND_INTERVAL = 200;   // ms
final int NO_MOVE_MS = 500;      // ms without movement -> rpsFlag = 0

// ---- display settings ----
final float WHEEL_DIAM_CM = 6.0;       // matches firmware
final float LAP_CM = 300.0;            // SET THIS to your track's lap length
final int POPUP_MS = 2500;

// ---- layout ----
int btnW = 150, btnH = 56;
int startX, stopX, btnY;
float tx = 60, ty = 215, tw = 780, th = 330;   // track rectangle

void setup() {
  size(900, 600);
  startX = width/2 - btnW - 20;
  stopX = width/2 + 20;
  btnY = 120;
  connectToBuggy();
}

void connectToBuggy() {
  lastConnectAttempt = millis();
  myClient = new Client(this, ARDUINO_IP, ARDUINO_PORT);
}

boolean connected() {
  return myClient != null && myClient.active();
}

void draw() {
  background(250, 232, 238);

  if (!connected() && millis() - lastConnectAttempt > 2000) connectToBuggy();

  readTelemetry();
  sendCommand();

  drawTitle();
  drawButtons();
  drawTrackAndCar();
  drawTagPanel();
  drawTagPopup();
}

// ---------- networking ----------
void readTelemetry() {
  if (!connected()) return;
  while (myClient.available() > 0) {
    String line = myClient.readStringUntil('\n');
    if (line == null) break;
    line = trim(line);
    String[] p = split(line, ',');
    if (p.length < 5) continue;

    distanceTravelled  = int(float(trim(p[0])));
    distanceFromObject = int(float(trim(p[1])));
    speedRPS           = float(trim(p[2]));
    currentTag         = int(trim(p[3]));
    junctionExpected   = int(trim(p[4])) == 1;

    if (currentTag >= 1 && currentTag <= 4 && currentTag != lastTag) {
      lastTag = currentTag;
      lastTagTime = millis();
    }
    if (distanceTravelled != prevDistance) {
      lastMoveTime = millis();
      prevDistance = distanceTravelled;
    }
  }
}

void sendCommand() {
  if (!connected() || millis() - lastSend < SEND_INTERVAL) return;
  lastSend = millis();
  int moving = running ? 1 : 0;
  int rpsFlag = (millis() - lastMoveTime > NO_MOVE_MS) ? 0 : 1;
  myClient.write("0,0," + moving + "," + rpsFlag + "\n");
}

// ---------- input ----------
void mousePressed() {
  if (overRect(startX, btnY, btnW, btnH)) {
    running = true;
    lastMoveTime = millis();
  } else if (overRect(stopX, btnY, btnW, btnH)) {
    running = false;
  }
}

void keyPressed() {
  if (key == 'g' || key == 'G') { running = true; lastMoveTime = millis(); }
  if (key == 's' || key == 'S') running = false;
}

boolean overRect(float x, float y, float w, float h) {
  return mouseX >= x && mouseX <= x + w && mouseY >= y && mouseY <= y + h;
}

// ---------- drawing ----------
void drawTitle() {
  textAlign(CENTER, CENTER);
  textSize(34);
  fill(40);
  text("Buggy Control Panel", width/2, 36);
  textSize(14);
  fill(connected() ? color(30, 140, 60) : color(190, 40, 40));
  text(connected() ? "Connected to buggy (" + ARDUINO_IP + ")" : "Not connected - join the buggy's WiFi", width/2, 66);
}

void drawButtons() {
  drawBtn(startX, btnY, "START", running, color(138, 206, 0));
  drawBtn(stopX, btnY, "STOP", !running, color(235, 70, 70));
}

void drawBtn(int x, int y, String label, boolean active, int c) {
  stroke(0); strokeWeight(3);
  fill(active ? c : 255);
  rect(x, y, btnW, btnH, 28);
  fill(0); textAlign(CENTER, CENTER); textSize(22);
  text(label, x + btnW/2, y + btnH/2);
}

void drawTrackAndCar() {
  // track
  noFill(); stroke(0); strokeWeight(26);
  rect(tx, ty, tw, th, 50);
  stroke(255); strokeWeight(10);
  rect(tx, ty, tw, th, 50);

  // car position from distance travelled
  float lapFrac = (distanceTravelled % LAP_CM) / LAP_CM;
  float[] pos = trackPoint(lapFrac);
  pushMatrix();
  translate(pos[0], pos[1]);
  rotate(pos[2]);
  rectMode(CENTER);
  fill(running ? color(60, 120, 230) : color(130));
  stroke(0); strokeWeight(2);
  rect(0, 0, 40, 22, 6);
  fill(255);
  noStroke();
  rect(12, 0, 8, 14, 3);
  rectMode(CORNER);
  popMatrix();
}

// point on the rectangular track at fraction f (0..1), clockwise from top-left
float[] trackPoint(float f) {
  float per = 2 * (tw + th);
  float d = f * per;
  float x, y, a;
  if (d < tw) { x = tx + d; y = ty; a = 0; }
  else if (d < tw + th) { x = tx + tw; y = ty + (d - tw); a = HALF_PI; }
  else if (d < 2*tw + th) { x = tx + tw - (d - tw - th); y = ty + th; a = PI; }
  else { x = tx; y = ty + th - (d - 2*tw - th); a = -HALF_PI; }
  return new float[] { x, y, a };
}

void drawTagPanel() {
  // live readouts inside the track
  float cx = tx + tw/2, cy = ty + th/2;
  float speedCm = speedRPS * PI * WHEEL_DIAM_CM;
  textAlign(CENTER, CENTER);
  fill(40);
  textSize(20);
  text("Distance travelled: " + distanceTravelled + " cm", cx, cy - 95);
  text("Speed: " + nf(speedRPS, 1, 2) + " rev/s  (" + nf(speedCm, 1, 1) + " cm/s)", cx, cy - 62);

  // obstacle warning
  boolean blocked = distanceFromObject >= 2 && distanceFromObject <= 8;
  boolean near = distanceFromObject > 8 && distanceFromObject <= 15;
  String msg = blocked ? "Obstacle - buggy stopped (" + distanceFromObject + " cm)"
             : near ? "Object ahead (" + distanceFromObject + " cm)"
             : "Path clear";
  fill(blocked ? color(235, 70, 70) : near ? color(245, 190, 60) : color(255));
  stroke(0); strokeWeight(3);
  rect(cx - 190, cy - 30, 380, 46, 14);
  fill(0); textSize(20);
  text(msg, cx, cy - 7);

  // last tag + junction flag
  textSize(18);
  fill(40);
  text("Last tag: " + tagName(lastTag), cx, cy + 40);
  fill(junctionExpected ? color(200, 60, 20) : color(90));
  text(junctionExpected ? "Junction expected - turn queued" : "No turn queued", cx, cy + 68);
}

String tagName(int t) {
  switch (t) {
    case 1: return "Speed up";
    case 2: return "Slow down";
    case 3: return "Turn right at junction";
    case 4: return "Turn left at junction";
    default: return "none yet";
  }
}

void drawTagPopup() {
  if (lastTag < 1 || millis() - lastTagTime > POPUP_MS) return;
  float w = 250, h = 90;
  float x = width - w - 20, y = 100;
  stroke(0); strokeWeight(3);
  fill(255, 250, 200);
  rect(x, y, w, h, 16);
  fill(0); textAlign(CENTER, CENTER);
  textSize(14);
  text("AprilTag detected", x + w/2, y + 24);
  textSize(20);
  text(tagName(lastTag), x + w/2, y + 56);
}
