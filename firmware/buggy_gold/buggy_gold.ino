#include <WiFiS3.h>
#include <PID_v1.h>
#include "HUSKYLENS.h"
#include <vector>

// BOOLEANS -----------
bool isMoving = false;
bool isFollowing = false;
bool hasMoved = false;
bool rightJunctionExpected = false;
bool leftJunctionExpected = false;
String junctionExpectedCommand = "0";

// WHEEL ENCODERS CONSTANTS AND GLOBALS ----------
const int lEncoder = 2; 
const int rEncoder = 3;
const int LEFT_PULSES_PER_REV = 4;  // Pulses per revolution for the left wheel
const int RIGHT_PULSES_PER_REV = 4; // Pulses per revolution for the right wheel
const int WHEEL_DIAM_CM = 6; // measured in cm
const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAM_CM;
unsigned long prevDistanceTraveled_cm = 0;
unsigned long currentDistanceTraveled_cm = 0;


volatile unsigned long rLastPulseTime = 0; 
volatile unsigned long lLastPulseTime = 0; 
volatile unsigned long rPulseInterval = 0; 
volatile unsigned long lPulseInterval = 0; 
volatile unsigned long rCurrentTotalPulses = 0;   
volatile unsigned long lCurrentTotalPulses = 0;

float KpRPS = 1.5;     // Moderate proportional gain
float KiRPS = 0.001;     // Moderate integral gain
float KdRPS = 0.15;    // Small derivative gain

//SPEED PID VARIBALES AND GLOBALS=========
float setpointRPS = 1.0;           
float inputRPS = 0;             
float errorRPS = 0;              
float lastErrorRPS = 0;          
float integralRPS = 0;           
float derivativeRPS = 0;         
unsigned long currentTimeRPS = 0;
unsigned long lastTimeRPS = 0;
unsigned long lastTimePID = 0;
unsigned long currentTimePID = 0;
const int PID_INTERVAL = 50;

//FOLLOW PID CONSTANTS============
float KpDist = 4;               // Proportional gain
float KiDist = 0.00099;               // Integral gain
float KdDist= 0.006;               // Derivative gain

// Controller variables
float setpointDist = 10;    // Desired distance to be behind
float inputDist = 0;    // Current distanec
float errorDist = 0;     // Error between setpoint and input
float lastErrorDist = 0;    // Previous error for derivative calculation
float integralDist = 0;    // Integral accumulator
float derivativeDist = 0;         // Rate of change of error
unsigned long currentTimeDist = 0;
unsigned long lastTimeDist = 0;
float outputDist = 0;

float rRPS = 0;// RPS for the right wheel
float lRPS = 0; // RPS for the left wheel
float avgRPS = 0; // Average RPS for both wheels

const int NUM_SAMPLES = 10; // Number of samples for rolling average
float rpsSamples[NUM_SAMPLES]; 
int sampleIndex = 0;

// MOTORS CONSTANTS AND GLOBALS -------------
const int fwdPinL = 9; 
const int bwdPinL = 10; 
const int fwdPinR = 8;
const int bwdPinR = 12; 
const int engL = 6; // PWM pin for left motor
const int engR = 11; // PWM pin for right motor
const float FAST_SPEED_RPS = 1.1;
const float SLOW_SPEED_RPS = 0.9; //0.9
int inputSpeed = 120; //just like the sped that goes to both the motors set to 100 to start off
const int JUNC_TURNING_SPEED = 120; //can be changed based off what works

// US SENSORS CONSTANTS AND GLOBALS --------------
const int echoPin = 5;
const int trigPin = 7;
unsigned long distanceFromObject_cm = 0;
const int DISTANCE_THRESHOLD = 10;

// IR SENSORS CONSTANTS AND GLOBALS --------------
const int LEYE = 4; 
const int REYE = 13; 

// WIFI CONSTANTS AND GLOBALS ----------------
const char SSID[] = "BUGGY_AP";
const char PASS[] = "CHANGE_ME_PASSWORD";  // set your own (8+ characters)
WiFiServer server(5200);
WiFiClient client;

// SPEED UNIT CONSTANTS AND GLOBALS -------------
const int lSPEED = 140; 
const int rSPEED = 140; 
const int SAFE_SPEED = 75; // Minimum PWM value to ensure the motors run properly
const int TURNING_RATIO = 0.3;
int currentSpeedVoltage = 100; //only 100 for first loop and then PID takes over

// TIMING CONSTANTS AND GLOBALS
const int DATA_INTERVAL = 500; // Interval for sending sensor data
unsigned long lastSent = 0;
unsigned long lastUltrasonicPulse = 0;
const int US_PULSE_INTERVAL = 200;
unsigned long lastTimeRPM = 0;
const int RPM_UPDATE_INTERVAL = 20;


//HUSKYLENS STUFF=========================
HUSKYLENS huskylens; //initialise HUSKYLENS object
int currentTagDetected = -1;
int lastTagDetected = -1;
const int MIN_TAG_WIDTH = 20;
const int FAST_TAG = 1;
const int SLOW_TAG = 2;
const int RIGHT_JUNC_TAG = 3;
const int LEFT_JUNC_TAG = 4;

float calcDistanceTraveled_cm() {
  float rRevolutions = (float)rCurrentTotalPulses / RIGHT_PULSES_PER_REV;
  float lRevolutions = (float)lCurrentTotalPulses / LEFT_PULSES_PER_REV;
  float avgRevolutions = (rRevolutions + lRevolutions) / 2.0;
  return avgRevolutions * WHEEL_CIRCUMFERENCE;
}

// Send sensor data (distance traveled and object distance) to the connected client.
void sendSensorData(WiFiClient &client) {
  float sentRPS = inputRPS;
  if(!isMoving){ //RPS should be 0 if not moving but the way RPS works currently is that it gives last recored value
    sentRPS = 0.0;
  }
  if(leftJunctionExpected || rightJunctionExpected){
    junctionExpectedCommand = "1";
  }else{
    junctionExpectedCommand = "0";
  }
  if (millis() - lastSent >= DATA_INTERVAL) {
    String sensorData = String(currentDistanceTraveled_cm) + "," + String(distanceFromObject_cm) + "," + String(sentRPS) + ","
     + String(currentTagDetected) + "," + junctionExpectedCommand + "\n";
    client.print(sensorData);
    lastSent = millis();
    //Serial.print("Sensor Data Sent!");
    //Serial.print(sensorData);

  }
}

float RPScalcPID(){

  currentTimeRPS = millis();
  unsigned long elapsedTimeRPS = currentTimeRPS - lastTimeRPS;
  if(elapsedTimeRPS > 0){
    calculateRPS();
    float currentAvgRPS = calcAvgRPS();
    inputRPS = currentAvgRPS;
    errorRPS = setpointRPS - inputRPS; //if current is too low error is positive

    if(abs(errorRPS) > 0.01){
      integralRPS += errorRPS * elapsedTimeRPS;
    }/*else{
      integralRPS *= 0.99; //gradually reduces integral term
    } */

    integralRPS = constrain(integralRPS, -200, 200); //dont want it to be too big

    derivativeRPS = (errorRPS - lastErrorRPS)/elapsedTimeRPS;

    derivativeRPS = constrain(derivativeRPS, -200, 200); //dont want it to be too big

    float outputRPS = KpRPS * errorRPS + KiRPS * integralRPS + KdRPS * derivativeRPS;

    lastErrorRPS = errorRPS;
    lastTimeRPS = currentTimeRPS;

    return outputRPS;
  }
} 





float DistCalcPID() {
  currentTimeDist = millis();
  unsigned long elapsedTimeDist = currentTimeDist - lastTimeDist;
  
  if (elapsedTimeDist > 0) {
    inputDist = calcDistanceFromObject_cm();
    
  
    errorDist = inputDist - setpointDist;
    
    // If object is out of range or too far 
    if (inputDist < 3 || inputDist > 40) { //like on a cordner
      
      lastTimeDist = currentTimeDist;
      lastErrorDist = 0;
      integralDist = 0;
      return 0; // uses defualt speed in the loopp, this is our failsafe
    }
    
   
    if (abs(errorDist) < 20) {//dont want integral term if close bcecuase it is too much
      integralDist += errorDist * elapsedTimeDist / 1000.0; // Convert to seconds
    } else {
       //reset integral if the error is too large as then its probably not folling the objet
      integralDist = 0;
    }
    

    integralDist = constrain(integralDist, -100, 100); //constrain integral 
    
    
    derivativeDist = (errorDist - lastErrorDist) / (elapsedTimeDist / 1000.0); // Convert to seconds
    

    derivativeDist = constrain(derivativeDist, -50, 50); //limit derivative
    
    // Calculate output using PID formula
    outputDist = KpDist * errorDist + KiDist * integralDist + KdDist * derivativeDist;
    
    // Save error for next iteration
    lastErrorDist = errorDist;
    lastTimeDist = currentTimeDist;
    
    return outputDist;
  }
  
  return outputDist; // Return previous output if time hasnt elapsed
}

void followObject(int baseSpeed) {
  float distAdjustment = DistCalcPID();
  int adjustedSpeed;
  
  
  if (distAdjustment == 0) {
    adjustedSpeed = 120; // Default corner speed
  } else {

    adjustedSpeed = baseSpeed + distAdjustment;
    
  
    adjustedSpeed = constrain(adjustedSpeed, 60, 130); //dont go too fast
    
    
    if (inputDist < 10 && inputDist > 3) { ///if close stop
      adjustedSpeed = 0;
    }
  }
  
  
  if (adjustedSpeed > 0) { //failsafe and is adjusted to 0 if bad things happen
    followLine(adjustedSpeed);
  } else {
    fullStop(); 
  }
}



void receiveCommands(WiFiClient &client) {
  if (client.available()) {
    String command = client.readStringUntil('\n');
    command.trim();
    //Serial.print("Received CSV command: ");
    //Serial.println(command);
    
    int firstComma = command.indexOf(',');
    int secondComma = command.indexOf(',', firstComma + 1);
    int thirdComma = command.indexOf(',', secondComma + 1);
    if (firstComma != -1 && secondComma != -1) {
      float speedCm = command.substring(0, firstComma).toFloat();
      //setpointRPS = convertCmToRPS(speedCm);
      
      int followVal = command.substring(firstComma + 1, secondComma).toInt();
      isFollowing = (followVal != 0);
      
      int movingVal = command.substring(secondComma + 1, thirdComma).toInt();
      isMoving = (movingVal != 0);

      int valRPS = command.substring(thirdComma + 1).toInt();
      if(valRPS == 0 && isMoving){
        hasMoved = false; //so this increases voltage so it doesnt stop if stopped
      }else{
        hasMoved = true;
      }
      
    }
  }
}

// Interrupt Service Routine for the right wheel encoder.
void rEncoder_isr() {
  static unsigned long lastTime = 0;
  unsigned long currentTime = micros();
  rPulseInterval = currentTime - lastTime;
  lastTime = currentTime;
  rCurrentTotalPulses++;
}

// Interrupt Service Routine for the left wheel encoder.
void lEncoder_isr() {
  static unsigned long lastTime = 0;
  unsigned long currentTime = micros();
  lPulseInterval = currentTime - lastTime;
  lastTime = currentTime;
  lCurrentTotalPulses++;
} 


//Calculate RPS for each wheel and compute the average.
/*void calculateRPS() {
  if (rPulseInterval > 0) {
    rRPS = 1000000.0 / (rPulseInterval * RIGHT_PULSES_PER_REV);
  }else{
    rRPS = 0;
  }
  if (lPulseInterval > 0) {
    lRPS = 1000000.0 / (lPulseInterval * LEFT_PULSES_PER_REV);
  }else if(currentDistanceTravelled_cm - prevDistanceTravelled_cm == 0){
    avgRPS = 0;
  }else{
    lRPS = 0;
  }
  avgRPS = (rRPS + lRPS) / 2.0;
} */

void calculateRPS(){
  if(hasMoved){
    if(rPulseInterval > 0){
      rRPS = 1000000.0 / (rPulseInterval * RIGHT_PULSES_PER_REV);
    }else {
      rRPS = 0;
    }

    if(lPulseInterval > 0){
      lRPS = 1000000.0 / (lPulseInterval * LEFT_PULSES_PER_REV);
    }else{
      lRPS = 0;
    }
    avgRPS = (rRPS + lRPS) / 2.0;
  }
  else{
    avgRPS = 0.1;
  }
  
}



// Compute a rolling average for RPS to smooth out the measurement.
float calcAvgRPS() {
  rpsSamples[sampleIndex] = avgRPS;
  sampleIndex = (sampleIndex + 1) % NUM_SAMPLES;
  float sum = 0;
  for (int i = 0; i < NUM_SAMPLES; i++) {
    sum += rpsSamples[i];
  }
  return sum / NUM_SAMPLES;
}

// Convert RPS to cm/s using the wheel circumference.
float convertRPS_toCm(float rps) {
  return rps * WHEEL_CIRCUMFERENCE;
}

// Convert cm/s to RPS.
float convertCmToRPS(float cm) {
  return cm / WHEEL_CIRCUMFERENCE;
}

// Motor control functions:
void lForward(int speed_voltage) {
  digitalWrite(fwdPinL, HIGH);
  digitalWrite(bwdPinL, LOW);
  analogWrite(engL, speed_voltage);
}

void rForward(int speed_voltage) {
  digitalWrite(fwdPinR, HIGH);
  digitalWrite(bwdPinR, LOW);
  analogWrite(engR, speed_voltage);
}

void fullForward(int speed_voltage) {
  lForward(0.95 * speed_voltage);
  rForward(speed_voltage);
}
void rStop() {
  digitalWrite(fwdPinR, LOW);
  digitalWrite(bwdPinR, LOW);
  analogWrite(engR, 0);
}

void lStop() {
  digitalWrite(fwdPinL, LOW);
  digitalWrite(bwdPinL, LOW);
  analogWrite(engL, 0);
}

void fullStop() {
  lStop();
  rStop();
}

void lBackward(int speed_voltage) {
  digitalWrite(bwdPinL, HIGH);
  digitalWrite(fwdPinL, LOW);
  analogWrite(engL, speed_voltage);
}

void rBackward(int speed_voltage) {
  digitalWrite(bwdPinR, HIGH);
  digitalWrite(fwdPinR, LOW);
  analogWrite(engR, speed_voltage);
}

// Functions to perform turning by adjusting motor speeds:
void lTurn(int speed_voltage) {
 
 if(speed_voltage < 99){//we want a differential
    rForward(1.4 * speed_voltage);
    lForward(0.5 * speed_voltage);
  }else{
    rForward(speed_voltage);
    lStop();
  }

}

void rTurn(int speed_voltage) {

  if(speed_voltage < 101){//we want a differential
    lForward(1.4 * speed_voltage);
    rForward(0.61 * speed_voltage);
  }else{
    lForward(speed_voltage);
    rStop();
  }

}

void readTags(){
   if (huskylens.request()) {
        if (huskylens.isLearned() && huskylens.available()){
              std::vector<HUSKYLENSResult> blocks; //vector to store blocks
              int numBlocks = huskylens.count(); //how many blocks
              for(int i = 0; i < numBlocks; ++i){
                blocks.push_back(huskylens.get(i));
              }
              int maxWidthIndex = 0;
              int maxWidth = blocks[0].width;
              for(int i = 1; i < numBlocks; ++i){
                if(blocks[i].width > maxWidth){
                  maxWidthIndex = i;
                  maxWidth = blocks[i].width;
                }
              }
              int tagWidth = maxWidth;
              if(tagWidth < MIN_TAG_WIDTH){
                currentTagDetected = 5; // 5 means the buggy is not close enough to read a tag
                //Serial.println("Tag too small to read");
              }else {
                currentTagDetected = blocks[maxWidthIndex].ID;
                if(currentTagDetected!= lastTagDetected){
                  switch(blocks[maxWidthIndex].ID){
                  case FAST_TAG: 
                    lastTagDetected = FAST_TAG;
                    setpointRPS = FAST_SPEED_RPS;
                    //Serial.println("Speed up to Max Speed");
                    break;
                  case SLOW_TAG:
                    lastTagDetected = SLOW_TAG;
                    setpointRPS = SLOW_SPEED_RPS;
                    //Serial.println("Slow Down After Passing Tag");
                    break;
                  case RIGHT_JUNC_TAG:
                    lastTagDetected = RIGHT_JUNC_TAG;
                    rightJunctionExpected = true; //tells buggy to expect a right junction 
                    //Serial.println("Turn Right at Next Junction");
                    break;
                  case LEFT_JUNC_TAG:
                    lastTagDetected = LEFT_JUNC_TAG;
                    leftJunctionExpected = true; //boolean that tells the buggy to expect a juncton
                    //Serial.println("Turn Left at Next Junction");
                    break;
                }
              }
            }
        }
    }
}



/*void speedProtocol(){ //should be ran every loop but only should do something if having seen and then passed a speed tag
  if(lastTagDetected != currentTagDetected){ //basically if bowie has stopped seeing the tag means he is past it
    if(lastTagDetected == FAST_TAG){
      inputSpeed = MAX_SPEED; //set input speed to max which is fed to follow line function
    }
    else if(lastTagDetected == SLOW_TAG){
      inputSpeed = SLOW_SPEED;
    }
  }
}*/


void junctionProtocol(){ //decides what to do at the junction based off the booleans and only call it if both sensors are seeing white
  if(rightJunctionExpected){ //supposed to turn right at junction
    unsigned long lastDistanceTraveled = calcDistanceTraveled_cm(); //sets lastDistance to the current distance the buggy has travelled
    unsigned long junctionDistanceTraveled = 0; //initalise junction distance travelled
    while(junctionDistanceTraveled < 10){
      rTurn(JUNC_TURNING_SPEED); //turn 
      if((digitalRead(LEYE) == HIGH) &&  (digitalRead(REYE) == HIGH)){ //stop turning if both sensors see black
        break;
      }
      junctionDistanceTraveled = calcDistanceTraveled_cm() - lastDistanceTraveled; //update junction distance travelled 
    }
    rightJunctionExpected = false; //set the juncton boolean back to false upon completion of the junction
  }
  else if(leftJunctionExpected){
    unsigned long lastDistanceTraveled = calcDistanceTraveled_cm(); //sets lastDistance to the current distance the buggy has travelled
    unsigned long junctionDistanceTraveled = 0; //initalise junction distance travelled
    while(junctionDistanceTraveled < 10){
      lTurn(JUNC_TURNING_SPEED); //turn 
      if((digitalRead(LEYE) == HIGH) && (digitalRead(REYE) == HIGH)){ //stop turning if both sensors see black
        break;
      }
      junctionDistanceTraveled = calcDistanceTraveled_cm() - lastDistanceTraveled; //update junction distance travelled 
    }
    leftJunctionExpected = false;
    setpointRPS = 0.9;
  }
  else if((!leftJunctionExpected) && (!rightJunctionExpected)){ //no junction tag so go striaght at the jucntion
    fullForward(JUNC_TURNING_SPEED);
    delay(2); //small delay avoid buggy from line following just to get past the junction
  }
}

// Modified followLine function: always follows the line using the PID-computed base speed.
void followLine(int baseSpeed) {
  
  // Both sensors detect the line: go straight.
  if ((digitalRead(REYE) == HIGH) && (digitalRead(LEYE) == HIGH)) {
    fullForward(baseSpeed);
  }
  // Right sensor off the line: adjust by turning right.
  else if ((digitalRead(REYE) == LOW)) {
    rTurn(baseSpeed);
  }
  // Left sensor off the line: adjust by turning left.
  else if ((digitalRead(LEYE) == LOW)) {
    lTurn(baseSpeed);
  }
}

// Ultrasonic sensor helper: convert microseconds to centimeters.
long msToCm(long microseconds) {
  return microseconds / 29 / 2;
}

// Calculate distance from object using the ultrasonic sensor.
unsigned long calcDistanceFromObject_cm() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long duration = pulseIn(echoPin, HIGH, 50000);
  unsigned int distance = msToCm(duration);
  delay(2);
  return distance;
}



void setup() {
  Serial.begin(9600);

  // ENCODERS
  pinMode(lEncoder, INPUT_PULLUP);
  pinMode(rEncoder, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(rEncoder), rEncoder_isr, RISING);
  attachInterrupt(digitalPinToInterrupt(lEncoder), lEncoder_isr, RISING);

  // MOTORS
  pinMode(fwdPinL, OUTPUT);
  pinMode(bwdPinL, OUTPUT);
  pinMode(fwdPinR, OUTPUT);
  pinMode(bwdPinR, OUTPUT);
  pinMode(engL, OUTPUT);
  pinMode(engR, OUTPUT);

  // ULTRASONIC SENSORS
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  // IR SENSORS
  pinMode(REYE, INPUT);
  pinMode(LEYE, INPUT);

  // WIFI SETUP
  WiFi.beginAP(SSID, PASS);
  Serial.println("AP established");
  IPAddress ip = WiFi.localIP();
  Serial.print("IP Address:");
  Serial.println(ip);
  server.begin();

  // TIMING INITIALIZATIONS
  lastSent = millis();
  lastUltrasonicPulse = millis();
  lastTimeRPS = millis();
  lastTimeDist = millis();
  lastTimePID = millis();

  // Initialize rolling average array for RPS samples
  for (int i = 0; i < NUM_SAMPLES; i++) {
    rpsSamples[i] = 0;
  }


  //HUSKYLENS==================
  Serial1.begin(9600);  //Huskylens baud rate

    if (!huskylens.begin(Serial1)) {
        Serial.println("HuskyLens initialization failed!");
        while (1);
    }
    Serial.println("HuskyLens initialized!");

}

void loop() {
  
   // Check if a client is connected; if not, try to connect once.
if (!client.connected()) {
    WiFiClient newClient = server.available();
    if (newClient) {
      client = newClient;
      Serial.println("Client connected.");
    }
  }else{
    receiveCommands(client);
    sendSensorData(client);
  }

  currentDistanceTraveled_cm = calcDistanceTraveled_cm(); //get the sensor data 
  distanceFromObject_cm = calcDistanceFromObject_cm();
  readTags(); //sensor data is sent over to processing when this reads a tag successfully
  Serial.print(setpointRPS);
  Serial.print(",");
  Serial.println(inputRPS);

  if(isMoving){ //do stuff

   if(distanceFromObject_cm <= 8 && distanceFromObject_cm >= 2){ //stop as something is in the way
    fullStop();
  }else{ //just go

    if((digitalRead(LEYE) == LOW) && (digitalRead(REYE) == LOW)){ //both sensors seeing white then at a juncton
        junctionProtocol(); //turn when you get to the junction
      }else{

        float RPSAdjustment = RPScalcPID();
        currentSpeedVoltage += RPSAdjustment;
        currentSpeedVoltage = constrain(currentSpeedVoltage, 0, 150);
        followLine(currentSpeedVoltage); //follow the line normally at the speed set by tags and PID
      }
  }

  }else{ //not moving
    fullStop();
  }
 
}
  

