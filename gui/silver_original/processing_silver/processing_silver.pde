import processing.net.*;
import java.io.*;

// SENSOR DATA GLOBALS
int distanceFromObject = 100;
int distanceTravelled = 0;
int currentSpeed = 0;
int refSpeed = 0;
int controlMode = 1;  // 1 is manual, 2 is object following
boolean startPressed = false;
boolean stopPressed = false;
String usMessage = "";
int titleY = 100;
boolean isManualMode = false;
boolean isObjectFollowing = false;

Client myClient;
String data;

void setup() {
  size(900, 600);  
  myClient = new Client(this, "192.168.4.1", 5200);
 
  if (myClient.active()) {
    println("Connected to Arduino");
  } else {
    println("Failed to connect to Arduino");
  }
}

void draw() {
  background(255, 182, 193);
  
  // Make little road
  noFill();
  // Black layer
  stroke(0);
  strokeWeight(28); 
  rect(24, 24, width - 48, height - 48, 40);
  // White layer
  stroke(255);
  strokeWeight(16);  
  rect(38, 38, width - 76, height - 76, 39); 
  // Black layer
  stroke(0);
  strokeWeight(28);  
  rect(50, 50, width - 100, height - 100, 36);  
  
  // Draw title at the top
  textAlign(CENTER, CENTER);
  textSize(40);
  fill(255);
  stroke(0);
  strokeWeight(6);
  text("Bowie's Control Panel", (width / 2) + 1, titleY);
  
  textAlign(CENTER, CENTER);
  fill(0);
  textSize(40.5);
  noFill();
  text("Bowie's Control Panel", width / 2, titleY);
  
  // Row 1: Sensor Boxes
  int sensorBoxWidth = 300;
  int sensorBoxHeight = 60;
  int sensorBoxSpacing = 20;
  int sensorStartX = (width - (2 * sensorBoxWidth + sensorBoxSpacing)) / 2;
  int sensorRowY = titleY + 50;
  
  drawSensorBox(sensorStartX, sensorRowY, sensorBoxWidth, sensorBoxHeight, "Distance Travelled: ", distanceTravelled, "cm");
  drawSensorBox(sensorStartX + sensorBoxWidth + sensorBoxSpacing, sensorRowY, sensorBoxWidth, sensorBoxHeight, "Distance From Object: ", distanceFromObject, "cm");
  
  // Row 2: Buttons (Start/Stop)
  int spaceBelowSensor = 60;
  int buttonWidth = 150;
  int buttonHeight = 60;
  int buttonSpacing = 40;
  int buttonRowY = sensorRowY + sensorBoxHeight + spaceBelowSensor;  
  int buttonStartX = (width - (2 * buttonWidth + buttonSpacing)) / 2;
  
  drawStartButton(buttonStartX, buttonRowY, buttonWidth, buttonHeight, "START", startPressed);
  drawStopButton(buttonStartX + buttonWidth + buttonSpacing, buttonRowY, buttonWidth, buttonHeight, "STOP", stopPressed);
  
  // Row 3: Warning Message Box
  int spaceBelowButtons = 60;
  int warningBoxWidth = 400;
  int warningBoxHeight = 60;
  int warningBoxX = (width - warningBoxWidth) / 2;
  int warningBoxY = buttonRowY + buttonHeight + spaceBelowButtons; 
  drawBox(warningBoxX, warningBoxY, warningBoxWidth, warningBoxHeight, usMessage);
  
  // Row 4: Mode Selection Buttons
  int modeButtonWidth = 150;
  int modeButtonHeight = 60;
  int modeButtonSpacing = 40;
  int modeRowY = warningBoxY + warningBoxHeight + 20;
  int modeButtonStartX = (width - (2 * modeButtonWidth + modeButtonSpacing)) / 2;
  
  // Directly using system state booleans for the button visual state:
  drawButton(modeButtonStartX, modeRowY, modeButtonWidth, modeButtonHeight, "Manual Mode", isManualMode);
  drawButton(modeButtonStartX + modeButtonWidth + modeButtonSpacing, modeRowY, modeButtonWidth, modeButtonHeight, "Object Follow", isObjectFollowing);
  
  // ----- Sensor Data Reading from Arduino -----
  if (myClient.available() > 0) {
    data = myClient.readStringUntil('\n');
    if (data != null) {
      data = data.trim();
     
      if (distanceFromObject <= 15) {
        usMessage = "Something in the way";
      } else {
        usMessage = "Smooth Sailing";
      }
   
      processSensorData(data);
      println("receiving data");
      printSensorData();
    }
  }
}

void mousePressed() {
  // Check if the mouse is inside the START button bounds
  if (dist(mouseX, mouseY, (width - (2 * 150 + 20)) / 2 + 150/2, (titleY + 50 + 60 + 40) + 60/2) <= 75) {
    startPressed = true;
    stopPressed = false;
    String command = "G"; // Send command "G" for start
    if (myClient != null && myClient.active()) {
      myClient.write(command);
      println("Sent command: " + command);
    }
  }
  // Check if the mouse is inside the STOP button bounds
  else if (dist(mouseX, mouseY, (width - (2 * 150 + 20)) / 2 + 150 + 20 + 150/2, (titleY + 50 + 60 + 40) + 60/2) <= 75) {
    stopPressed = true;
    startPressed = false;
    String command = "S\n";  // Send command "S" for stop
    if (myClient != null && myClient.active()) {
      myClient.write(command);
      println("Sent command: " + command);
    }
  }
  else {
    // Mode Selection buttons:
    int modeButtonWidth = 150;
    int modeButtonHeight = 60;
    int modeButtonSpacing = 40;
    int spaceBelowButtons = 60;
    int sensorRowY = titleY + 50;
    int sensorBoxHeight = 60;
    int spaceBelowSensor = 60;
    int buttonRowY = sensorRowY + sensorBoxHeight + spaceBelowSensor;
    int buttonHeight = 60;
    int warningBoxY = buttonRowY + buttonHeight + spaceBelowButtons;
    int modeRowY = warningBoxY + 60 + 20;  // 60 is the warningBoxHeight
    int modeButtonStartX = (width - (2 * modeButtonWidth + modeButtonSpacing)) / 2;
    
    // Debug prints:
    println("Mode row Y: " + modeRowY + "  Mode button start X: " + modeButtonStartX);
    println("Mouse X: " + mouseX + " Mouse Y: " + mouseY);
    
    // Check if mouse is within the Manual Mode button area:
    if (mouseX >= modeButtonStartX && mouseX <= modeButtonStartX + modeButtonWidth &&
        mouseY >= modeRowY && mouseY <= modeRowY + modeButtonHeight) {
      if (myClient != null && myClient.active()) {
        myClient.write("M1\n");  // Command for Manual Mode
        println("Switched to Manual Mode");
        isManualMode = true;
        isObjectFollowing = false;
      }
    }
    // Check if mouse is within the Object Follow button area:
    else if (mouseX >= modeButtonStartX + modeButtonWidth + modeButtonSpacing &&
             mouseX <= modeButtonStartX + modeButtonWidth + modeButtonSpacing + modeButtonWidth &&
             mouseY >= modeRowY && mouseY <= modeRowY + modeButtonHeight) {
      if (myClient != null && myClient.active()) {
        myClient.write("M2\n");  // Command for Object Following Mode
        println("Switched to Object Following Mode");
        isManualMode = false;
        isObjectFollowing = true;
      }
    }
  }
}


void mouseReleased() {
  startPressed = false;
  stopPressed = false;
  // We do not reset isManualMode or isObjectFollowing here,
  // as they represent the current system state.
}

void processSensorData(String sensorData) {
  String[] sensorDataArray = sensorData.split(",");
  if (sensorDataArray.length >= 5) { 
    distanceTravelled = int(sensorDataArray[0].trim());
    distanceFromObject = int(sensorDataArray[1].trim());
    currentSpeed = int(sensorDataArray[2].trim());
    refSpeed = int(sensorDataArray[3].trim());
    controlMode = int(sensorDataArray[4].trim());
    
    // Update the system state based on controlMode.
    isManualMode = (controlMode == 1);
    isObjectFollowing = (controlMode == 2);
    
    // Update the display message based on the mode.
    if (isObjectFollowing) {
      usMessage = "Object Following Mode: ref speed = " + refSpeed + " | current speed = " + currentSpeed;
    } else if (isManualMode) {
      usMessage = "Manual Mode: ref speed = " + refSpeed + " | current speed = " + currentSpeed;
    }
  }
}

void printSensorData(){
  println("Distance Travelled: " + distanceTravelled);
  println("Distance From Object: " + distanceFromObject);
}

void drawStopButton(int x, int y, int w, int h, String label, boolean isPressed) {
  float radius = w/2;
  float diameter = radius * 2;
  if (isPressed) {
    fill(255, 0, 0); // Red when pressed
  } else {
    fill(255); // White otherwise
  }
  stroke(0);
  strokeWeight(3);
  ellipse(x + w/2, y + h/2, diameter, diameter);
  
  fill(0);
  textAlign(CENTER, CENTER);
  textSize(22);
  text(label, x + w/2, y + h/2);
}

void drawStartButton(int x, int y, int w, int h, String label, boolean isPressed) {
  float radius = w/2;
  float diameter = radius * 2;
  if (isPressed) {
    fill(138, 206, 0); // Green when pressed
  } else {
    fill(255); // White otherwise
  }
  stroke(0);
  strokeWeight(3);
  ellipse(x + w/2, y + h/2, diameter, diameter);
  
  fill(0);
  textAlign(CENTER, CENTER);
  textSize(22);
  text(label, x + w/2, y + h/2);
}

void drawBox(int x, int y, int w, int h, String warningMessage) {
  fill(255);
  stroke(0);
  strokeWeight(3);
  rect(x, y, w, h, 15);
  
  fill(0);
  textAlign(CENTER, CENTER);
  textSize(22);
  text(warningMessage, x + w/2, y + h/2);
}

// Updated sensor box: text appears on one line.
void drawSensorBox(int x, int y, int w, int h, String sensorName, int sensorData, String cm) {
  fill(255);
  stroke(0);
  strokeWeight(3);
  rect(x, y, w, h, 15);
  
  fill(0);
  textAlign(CENTER, CENTER);
  textSize(22);
  text(sensorName + sensorData + " " + cm, x + w/2, y + h/2);
}

// Helper function to draw a rectangular button.
void drawButton(int x, int y, int w, int h, String label, boolean isPressed) {
  if (isPressed) {
    fill(200);
  } else {
    fill(255);
  }
  stroke(0);
  strokeWeight(3);
  rect(x, y, w, h, 10);
  
  fill(0);
  textAlign(CENTER, CENTER);
  textSize(22);
  text(label, x + w/2, y + h/2);
}
