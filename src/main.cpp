#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <ESPAsyncWebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <AccelStepper.h>
#include <Adafruit_BME280.h> 
#include <Adafruit_ADS1X15.h>
#include <Wire.h>
#include <math.h>

#define I2C_SCL 22  //Pins for I2C
#define I2C_SDA 21

//Global Variables -------------------------------------------------------------
bool inHILwireing = false;  //False: Normal operations, activates the HILsendStepperPositionI2C function
bool reset = false;
float floatBottomWaterPressure = 0;   //relative Water pressure in kPa, surface of water = 0 kPa, messured at bottom of Float
bool BEreferenced = false;  //Has the lower Limit Switch been pressed yet? (Updates the correct zero position)

//Manual Controll specific Variables
bool moveStepsLaunchRequested = false;  //Button to move Stepper specified steps
bool moveToLaunchRequested = false;     //Button to move Stepper to specified position
int moveTo = 0;   //Position to move to manually
int moveSteps = 0;//Steps to move manually

//NBP specific Variables
int  NBPcurrentItterationStep = 0;   //Keeps track in which Itteration the NBP Machine is
int  NBPresolution = 0;        //How precise should the messurement be, set by user in Website
int  NBPresult = 0;            //Result of messurement once completetd, returned to user
int  NBPupperLimit = 6000;      //Max Position, later to be set in UI
int  NBPcurrentTarget;
int  NBPLogResolution = 10;  //How often is a log entry addet in ms^
bool NBPmanualButtonPressed = false;  //For manual Calibrations, Buttons in UI
bool NBPmanualButtonDive = false;     //Float started Diving, NBP too high
bool NBPmanualButtonStay = false;     //Float stayed, NBP too low

bool  NBPLogging = false;    //Flag to start logging data
bool  NBPlaunchRequested = false;  //Button to launch messurement

//Step Response specific Variables
int  stepResponseStartPosition = 0;   //Start position to start messuring the step response
int  stepResponseStepHight = 0;       //How High to step for the response
int  stepResponseDuration = 20000;        //How long does the FLOAT sink during the step response before starting to surface in ms
int  stepResponseTotalDuration = stepResponseDuration * 2.5;  //Max Time till function is finished, later to be set in UI
int  stepResponseLogResolution = 10;  //How often is a log entry addet in ms
bool  stepResponseLaunchRequested = false; //Starts the dive, set by UI
bool  stepResponseLogging = false;    //Flag to start logging data
long  stepResponseTimeAtStep = 0;     //Relevant for logging Data
int stepResponseMotorPosTarget = 0;   //Contains current Target
bool stepResponseSoftReset = false;   //Soft reset, so performs surface operation right away and moves back to Idle state

//Log specific Variables
uint32_t *logTime  = nullptr;      // time since launch in ms
float    *logPressure = nullptr;   // pressure reading
int *logStepper = nullptr;         //Sample Stepper Position, needet to verify Simulink Model
u_int16_t logCount    = 0;                 // number of valid samples

int  logSampleTime = 10;        //Sample Time in ms
int  logMaxSamples = 10000;     // 12000 * 10 ms = 120 s

//Log transfer to the page (one chunk per loop() pass)
const size_t logChunkSamples = 50;
bool    logSending = false;
size_t  logSendIndex = 0;
uint8_t logSendClient = 0;

//Stepper specific Variables
int stepperCurrentPos = 0;    //Position of Stepper, update every cycle of loop()
const int upperLimitSwitchPin = 13; //Pin for Upper Limit Switch
bool lowerLimitSwitchPressed = false; //Public to enable acces off Website access
const int lowerLimitSwitchPin = 14; //Pin for Lower Limit Switch
bool upperLimitSwitchPressed = false;
int debounceTime = 10;  //in ms
int stepperTargetPosition = 0;      //Target to move to during next step

//BME specific Variables
float bme280Pressure1 = 0;    //Pressure in kPa
float bme280Pressure2 = 0;    //Pressure in kPa
float bme280Temperature1 = 0;
float bme280Temperature2 = 0;
float bme280Humidity1 = 0;
float bme280Humidity2 = 0;

//Balluff specific Variables
float balluffPressure;  //Contains most recent pressure reading from Balluff sensor
long balluffPreviousTimeMillis = 0;   //Time of last pressure reading from Balluff sensor
int balluffSampleTime = 100;   //Time intervall between Blluff readings in ms, limited by reading time of ADS1115

//Website specific Variables 
long websitePreviousTimeMillis = 0; //Runntime variable, maybe place somewhere else
int websiteUpdateTime = 100;

//Hardware in the Loop specific Variables
int HILsendStepperPositionIntervall = 100;    //Time intervall between sending
long HILstepperPreviousTimeMillis = 0;
uint8_t HILlastI2CError = 0;
uint32_t HILi2CErrorCount = 0;

//Stepper Settings -------------------------------------------------------------
#define MotorInterfaceType 4  //FULL4Wires 

int velocitySteps = 700;      //Steps per s
int accelerationSteps = 700;  //Steps per s^2

AccelStepper stepper = AccelStepper(MotorInterfaceType, 19, 18, 17, 16);  //Pin 19-16 4 Phase connection


//I2C Sensor Settings ----------------------------------------------------------
Adafruit_BME280 bme280_1;   // Construct an BME280
Adafruit_BME280 bme280_2;   // Construct a 2nd BME280
Adafruit_ADS1115 ads1015;   // Construct an ads1115 

//Network Settings -------------------------------------------------------------
const char *ssid     = "Klara";       //Network name
const char *password = "123456789";   //Network password
 
IPAddress local_IP(192, 168, 4, 1);   //Network IP
IPAddress gateway(192, 168, 4, 1);    //Network Gateway
IPAddress subnet(255, 255, 255, 0);   //Network Subnet
 
AsyncWebServer server(80);                          // serves the files in data/
WebSocketsServer webSocket = WebSocketsServer(81);  // live connection to the page


//Website Functions ------------------------------------------------------------
void sendJsonFloat(const char *type, float value) {   //Sending Float data to website
  StaticJsonDocument<100> doc;
  doc["type"] = type;
  doc["value"] = value;
  String json;
  serializeJson(doc, json);
  webSocket.broadcastTXT(json);                  // to all connected pages
}

void sendJsonInt(const char *type, int value) {   //Sending Int data to website
  StaticJsonDocument<100> doc;
  doc["type"] = type;
  doc["value"] = value;
  String json;
  serializeJson(doc, json);
  webSocket.broadcastTXT(json);                  // to all connected pages
}

void sendJsonBool(const char *type, bool value) { //Sending Bool data to website
  StaticJsonDocument<100> doc;
  doc["type"] = type;
  doc["value"] = value;
  String json;
  serializeJson(doc, json);
  webSocket.broadcastTXT(json);
}

void sendJsonLogChunk() {  //Sending Log in Chunks to website
  size_t remaining = logCount - logSendIndex;
  size_t n = remaining < logChunkSamples ? remaining : logChunkSamples;
  bool last = (logSendIndex + n >= logCount);
 
  DynamicJsonDocument doc(3072);
  doc["type"]  = "logChunk";
  doc["start"] = logSendIndex;
  doc["last"]  = last;
  JsonArray t = doc.createNestedArray("t");
  JsonArray p = doc.createNestedArray("p");
  JsonArray s = doc.createNestedArray("s");
  
  for (size_t i = 0; i < n; i++) {
    t.add(logTime[logSendIndex + i]);
    p.add((double)lroundf(logPressure[logSendIndex + i] * 1000.0f) / 1000.0);  // 3 decimals
    s.add(logStepper[logSendIndex + i]);
  }

  String json;
  serializeJson(doc, json);
  webSocket.sendTXT(logSendClient, json);       // only to the asking client
 
  logSendIndex += n;
  if (last) logSending = false;
}

void handleNBPlaunch(uint8_t num, const JsonDocument &doc) {  //Recieving launch command and corrosponding NBPreloution
  //Serial.println("NBPlaunch received");
  NBPresolution = doc["value"] | 0;               // pulls NBP value out of doc
  sendJsonInt("NBPresolution", NBPresolution);    // echo, keeps other browsers in sync
  NBPlaunchRequested = true;                      // work is done in loop(), not here
}
 
void handleStepResponseLaunch(uint8_t num, const JsonDocument &doc) {
  //Serial.println("StepResponseLaunch received");

  // all three values must be present, otherwise ignore the message
  if (!doc.containsKey("startPosition") || !doc.containsKey("stepHight") || !doc.containsKey("duration")) {
    //Serial.println("stepResponseLaunch without all values");
    return;
  }

  stepResponseStartPosition = doc["startPosition"];
  stepResponseStepHight     = doc["stepHight"];
  stepResponseDuration      = int(doc["duration"]); //Duration transmitted in s, variable in ms
  
  stepResponseLaunchRequested = true;             // work is done in loop(), not here
}

void handleLogRequest(uint8_t num, const JsonDocument &doc) {
  logSendClient = num;
  logSendIndex = 0;
  logSending = true;
}

void handleMoveToRequest(uint8_t num, const JsonDocument &doc) {
  Serial.println("MoveToLaunch received");

  //value must be present, otherwise ignore the message
  if (!doc.containsKey("value")) {
    Serial.println("MoveToLaunch without all values");
    return;
  } //For some reason this doesnt work and I dont have claude creadits left

  moveTo = doc["value"];
  moveToLaunchRequested = true;
  Serial.print("MoveToLaunch received");
  Serial.println(moveTo);
}

void handleMoveStepsRequest(uint8_t num, const JsonDocument &doc) {
  //value must be present, otherwise ignore the message
  if (!doc.containsKey("value")) {
    Serial.println("MoveStepsLaunch without all values");
    return;
  }

  moveSteps = doc["value"];
  moveStepsLaunchRequested = true;
  Serial.print("MoveStepsLaunch received: ");
  Serial.println(moveSteps);
}

void handleNBPmanualResultStay(uint8_t num, const JsonDocument &doc){

  if (!doc.containsKey("value")) {
    Serial.println("Package wrong");
    return;
  } 

  NBPmanualButtonStay = true;
  NBPmanualButtonPressed = true;
  Serial.println("Manual Stay recieved");
}

void handleNBPmanualResultDive(uint8_t num, const JsonDocument &doc){

  if (!doc.containsKey("value")) {
    Serial.println("Package wrong");
    return;
  } 

  NBPmanualButtonDive = true;
  NBPmanualButtonPressed = true;
  Serial.println("Manual Dive recieved");
}

struct TypeHandler {    //detremines, what happens when recieving specific message from Website
  const char *type;
  void (*handler)(uint8_t, const JsonDocument &);
};
 
const TypeHandler typeHandlers[] = {  //contains all possible messages from Website to EPS32
  {"NBPlaunch",     handleNBPlaunch}, //Connects specific recieved message to handler
  {"stepResponseLaunch", handleStepResponseLaunch},  
  {"logRequest", handleLogRequest},
  {"moveSteps", handleMoveStepsRequest},
  {"moveTo", handleMoveToRequest},
  {"NBPmanualResultDive", handleNBPmanualResultDive},
  {"NBPmanualResultStay", handleNBPmanualResultStay}
};

void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      sendJsonInt("NBPresolution", NBPresolution); //Send current values after new client connects
      sendJsonInt("NBPresult", NBPresult);
      break;
 
    case WStype_TEXT: {
      StaticJsonDocument<200> doc;
      if (deserializeJson(doc, payload, length)) return;   // invalid JSON -> ignore
      const char *t = doc["type"];
      if (!t) return;
      for (const auto &h : typeHandlers) {
        if (strcmp(h.type, t) == 0) {
          h.handler(num, doc);
          return;
        }
      }
      //Serial.println("Unknown type: " + String(t));
      break;
    }
    default:
      break;
  }
}

void sendRegularWebsiteUpdate(){    //Regurlarly update Website Data, called in void loop, frequency controll via websiteUpdateTime
  //Update the Statusblock LEDs on the Website first
  sendJsonBool("zeroPositionKonwn", BEreferenced);
  sendJsonBool("lowerLimitSwitch", lowerLimitSwitchPressed);
  sendJsonBool("upperLimitSwitch", upperLimitSwitchPressed);

  //Update Statusblock Pressure Values 
  sendJsonFloat("pressureBalluff", balluffPressure);
  sendJsonFloat("pressureBosch", bme280Pressure1);
  sendJsonFloat("depthBottom", floatBottomWaterPressure * 10);  //Depth in cm, shoud later be calculated somewhere else
}

//stepResponse State Machine--------------------------------------------------------------------------------------------
enum class stepResponseState {  //States for determineNBP state machine
  Idle,             //On reset 
  moveToZero,       //Move to Endlage, that way, the BE always performes the test with the same Backlash
  moveToStart,      //Move to stepResponseStartPosition
  step,             //Move by stepResponseStepHeight
  stepBack,         //Move back to startPosition
};

class stepResponseStateMachine {    //State machine to automatically determin NBP
public:
    void update();                  //called by void.loop(), contains transition logic
    void reset();                   //Returns machine back to Idle
    stepResponseState getState();   //Getter for current State

private:
    stepResponseState state = stepResponseState::Idle;      
    stepResponseState prevState;
    
    void changeState(stepResponseState next);   //changes the state Variable
    void onChange(stepResponseState prev, stepResponseState next);  //Contains the the actions on transition 
};

void stepResponseStateMachine::changeState(stepResponseState next) {  //Updates the state variable and call onChange
  prevState = state;  
  state = next;
  onChange(prevState, state);
}

void stepResponseStateMachine::update() {   //contains the transition logic and delivers the next state for changeState()
    switch (state) {
        case stepResponseState::Idle:
          if (stepResponseLaunchRequested) changeState(stepResponseState::moveToZero);  //Moves BE to zero position after UI command
          break;  

        case stepResponseState::moveToZero:
          if (stepResponseSoftReset){ //Drives the BE abck to Zero for a Softreset. Better solution needed
            stepResponseSoftReset = false;  //Resets Flag
            moveTo = 0;
            moveToLaunchRequested = true;
            changeState(stepResponseState::Idle);
          }
          if (stepperCurrentPos == 0) changeState(stepResponseState::moveToStart);  //Moves BE to start position
          break;

        case stepResponseState::moveToStart:   
          if (stepResponseSoftReset){ //Drives the BE abck to Zero for a Softreset. Better solution needed
            stepResponseSoftReset = false;  //Resets Flag
            moveTo = 0;
            moveToLaunchRequested = true;
            changeState(stepResponseState::Idle);
          }
          if (stepperCurrentPos == stepResponseStartPosition) changeState(stepResponseState::step); //Moves BE by commandet step
          break;

        case stepResponseState::step:
          if (stepResponseSoftReset){ //Drives the BE abck to Zero for a Softreset. Better solution needed
            stepResponseSoftReset = false;  //Resets Flag
            moveTo = 0;
            moveToLaunchRequested = true;
            changeState(stepResponseState::Idle);
          }
          if (millis() - stepResponseTimeAtStep >= stepResponseDuration*1000) changeState(stepResponseState::stepBack); //After test time
          break;
        
        case stepResponseState::stepBack:
          if (logCount == logMaxSamples || millis() - stepResponseTimeAtStep >= stepResponseTotalDuration) changeState(stepResponseState::Idle);
          if (stepResponseSoftReset){ //Drives the BE abck to Zero for a Softreset. Better solution needed
            stepResponseSoftReset = false;  //Resets Flag
            moveTo = 0;
            moveToLaunchRequested = true;
            changeState(stepResponseState::Idle);
          }
          break;
    }
}

void stepResponseStateMachine::reset() {    //reset the machine to Idle
  changeState(stepResponseState::Idle);
}

void stepResponseStateMachine::onChange(stepResponseState prev, stepResponseState next){    //handles the tasks on transition
  switch (next) {
    case stepResponseState::Idle:
      if (prev == stepResponseState::stepBack){
        sendJsonBool("stepResponseSuccefull", true);  //Only respon true, when it went through whole state maschine
      }
      stepResponseLaunchRequested = false;  //Be raedy for new launch
      stepResponseLogging = false;  //Stop Logging
      Serial.println("Moved into Idle");
      break;
    
    case stepResponseState::moveToZero:
      stepResponseMotorPosTarget = -10000;    //Drive into Lower Limit to set Zero in the process, Find a better solution here
      sendJsonBool("stepResponseLaunchConfirmed", true);  //Send Confirmation to UI, later move
      Serial.println("Moved into moveToZero");
      break;

    case stepResponseState::moveToStart:
      stepResponseMotorPosTarget = stepResponseStartPosition;
      Serial.println("Moved into moveToStart");
      break;

    case stepResponseState::step:
      logCount = 0;
      stepResponseLogging = true;
      stepResponseTimeAtStep = millis();
      stepResponseMotorPosTarget = stepResponseStartPosition + stepResponseStepHight;
      Serial.println("Moved into steps");
      break;

    case stepResponseState::stepBack:
      stepResponseMotorPosTarget = stepResponseStartPosition;
      Serial.println("Moved into stepBack");
      break;
  }
}

stepResponseState stepResponseStateMachine::getState(){
  return state;
}

stepResponseStateMachine stepResponse;      //Initialise machien

//determineNBP State Machine, implemented as a class -----------------------------------------------------------------
enum class NBPstate {  //States for determineNBP state machine
  Idle,             //On reset 
  moveBEtoDive,     //Extend BE to current test value
  moveBEtoSurface,  //Move BE back to starting position and resurface
};

class determineNBPstateMachine {    //State machine to automatically determin NBP
public:
    void update();                  // wird zyklisch aus loop() / Task aufgerufen
    void reset();
    NBPstate getState();     //Getter for current State

private:
    NBPstate state = NBPstate::Idle;      
    NBPstate prevState;

    void changeState(NBPstate next);
    void onChange(NBPstate prev, NBPstate next);
};

void determineNBPstateMachine::changeState(NBPstate next) {  //Updates the state variable and call onChange
  prevState = state;  
  state = next;
  onChange(prevState, state);
}

void determineNBPstateMachine::update() {   //contains the transition logic and delivers the next state for changeState()
  switch (state) {
      case NBPstate::Idle:
        if (NBPlaunchRequested) changeState(NBPstate::moveBEtoDive);  //Start dive on Buttonpress in UI
        break;  
      case NBPstate::moveBEtoDive:    //End Dive after NBPtestTime
        if (NBPmanualButtonPressed) changeState(NBPstate::moveBEtoSurface); //Wait till User Inputs Button
        break;
      case NBPstate::moveBEtoSurface:   //Decide wether to performe another dive or not
        if(stepResponse.getState() == stepResponseState::Idle){     
          if (NBPcurrentItterationStep >= NBPresolution) changeState(NBPstate::Idle); //Checks if it has done enougth dives
          else changeState(NBPstate::moveBEtoDive);
        }
        break;
          
  }
}

void determineNBPstateMachine::reset() {    //reset the machine to Idle
  changeState(NBPstate::Idle);
}

void determineNBPstateMachine::onChange(NBPstate prev, NBPstate next){    //handles the tasks on transition
  switch (next) {
    case NBPstate::Idle:
      Serial.println("NBP Moved into Idle");
      if (prev == NBPstate::moveBEtoSurface){
        if(NBPmanualButtonStay){
          NBPcurrentTarget += NBPupperLimit / pow(2, NBPcurrentItterationStep+1); //Increase target Position
          NBPmanualButtonStay = false;  //Reset Button

        }
        if(NBPmanualButtonDive){
          NBPcurrentTarget -= NBPupperLimit / pow(2, NBPcurrentItterationStep+1); //Decrease Target Position
          NBPmanualButtonDive = false;  //Reset Button
        }

        NBPresult = NBPcurrentTarget;
        sendJsonBool("NBPdeterminedSuccesfull", true);    //UI Feedback, when detremined successfull
        sendJsonInt("NBPresult", NBPresult);
        NBPcurrentTarget = 0;
        NBPcurrentItterationStep = 0;
        NBPlaunchRequested = false;
      }
      break;
    
    case NBPstate::moveBEtoDive:
      Serial.println("NBP Moved into moveToDive");
      NBPcurrentItterationStep ++;  //Increase Itteration
      if (prev == NBPstate::Idle){
        sendJsonBool("NBPlaunchConfirmed", true);   //UI Feedback
        NBPcurrentTarget = NBPupperLimit / 2;       //First Target
      }
      if (prev == NBPstate::moveBEtoSurface){
        NBPmanualButtonPressed = false; //Reset Button
        if(NBPmanualButtonStay){
          NBPcurrentTarget += NBPupperLimit / pow(2, NBPcurrentItterationStep); //Increase target Position
          NBPmanualButtonStay = false;  //Reset Button

        }
        if(NBPmanualButtonDive){
          NBPcurrentTarget -= NBPupperLimit / pow(2, NBPcurrentItterationStep); //Decrease Target Position
          NBPmanualButtonDive = false;  //Reset Button
        }
      }
      Serial.println(NBPcurrentTarget),
      //Starts a stepResponse with changing Parameters
      stepResponseStartPosition = 0;   //Start position to start messuring the step response
      stepResponseStepHight = NBPcurrentTarget;       //How High to step for the response
      stepResponseDuration = 10;        //How long does the FLOAT sink during the step response before starting to surface in ms
      stepResponseLaunchRequested = true; //Starts the dive, set by UI
      sendJsonBool("NBPenableManualButtons", true);
      break;

    case NBPstate::moveBEtoSurface:
      stepResponseSoftReset = true;
      Serial.println("NBP Moved into moveToSurface");
      break;
  }
}

NBPstate determineNBPstateMachine::getState(){    //Getter for current State
  return state;
}

determineNBPstateMachine determineNBP;      //Initialise machien


//Log functions-------------------------------------------------------------------------------
bool logAllocArray() {      //Initiate Log Arrays
  logTime  = (uint32_t *)malloc(logMaxSamples * sizeof(uint32_t));    //initiate Array for Time Log
  logPressure = (float *)   malloc(logMaxSamples * sizeof(float));    //initiate Array for Pressure Log
  logStepper = (int *)malloc(logMaxSamples * sizeof(int));
  if (!logTime || !logPressure || !logStepper) {       //Exeption Handling
    Serial.println("Log array allocation failed");
    return false;
  }
  return true;
}

void logAddSample(uint32_t time, float pressure, int stepperPosition) {       //Add entry in Logs
  if (logCount >= logMaxSamples) return;    //Sops recording once array is full
  logTime[logCount]  = time;                //Add time to Log
  logPressure[logCount] = pressure;         //Add pressure to log
  logStepper[logCount] = stepperPosition;          //Add stepper to log
  logCount++;
}

void logAddSampleByTime(int timeIntervall, float pressure, int stepperPosition){
  static long logCurrentTimeMillis = 0;
  static long logPreviousTimeMillis = 0;

  logCurrentTimeMillis = millis();  //Get current Time;
  
  if (logCurrentTimeMillis >= logPreviousTimeMillis + timeIntervall) {    //If time has passed add another sample
    logAddSample(uint32_t(logCurrentTimeMillis - stepResponseTimeAtStep), pressure, stepperPosition);
    logPreviousTimeMillis = logCurrentTimeMillis;
  }
  return;

}


//Hardware in a Loop Functions
void HILsendStepperPositionI2C(int stepperPosition) {    //Sends Stepper Position to Pico over I2C
  
  if(millis() - HILstepperPreviousTimeMillis >= HILsendStepperPositionIntervall){   //Only Sending in Intervalls
    HILstepperPreviousTimeMillis = millis();

    uint8_t data[5];
    data[0] = 0x02;
    data[1] = (stepperPosition >> 24) & 0xFF;
    data[2] = (stepperPosition >> 16) & 0xFF;
    data[3] = (stepperPosition >> 8) & 0xFF;
    data[4] = stepperPosition & 0xFF;

    Wire.beginTransmission(0x48);
    Wire.write(data, 5);
    Wire.endTransmission();

    HILlastI2CError = Wire.endTransmission();

    if (HILlastI2CError != 0) {
      HILi2CErrorCount++;
    }
  }
}

//Stepper Functions
void stepperNegotiateMovement(){    //Negotiats where Stepper should move and if it is allowed to do so
  //Flow: 1)Read Limit Switches; 2)Read Current Position; 3)
  //Local variables
  static int targetPosition = 0;
  static int upperLimitPos = 1000;
  static bool previousLowerLimitSwitchPressed = true;         //Start with false
  static bool previousUpperLimitSwitchPressed = true;         //Start with false
  static int fallingEdgeLowerLimitSwitchTime;
  static int fallingEdgeUpperLimitSwitchTime;

  // 1) Read Switches and Stepper Position
  lowerLimitSwitchPressed = digitalRead(lowerLimitSwitchPin);  //Is switch pressed?
  upperLimitSwitchPressed = digitalRead(upperLimitSwitchPin);  //Is switch pressed?
  stepperCurrentPos = - stepper.currentPosition();    //Servo Position
  
  // 1.5) Debounce switches after falling edge
  if(!lowerLimitSwitchPressed && previousLowerLimitSwitchPressed){
    fallingEdgeLowerLimitSwitchTime = millis();
  }
  if(!upperLimitSwitchPressed && previousUpperLimitSwitchPressed){
    fallingEdgeUpperLimitSwitchTime = millis();
  }

  if(millis() <= fallingEdgeLowerLimitSwitchTime + debounceTime){
    lowerLimitSwitchPressed = false;  //Prevents debounce rises
  }
  if(millis() <= fallingEdgeUpperLimitSwitchTime + debounceTime){
    upperLimitSwitchPressed = false;  //Prevents debounce rises
  }
  
  // 2) Proccess Movemnet Requests, prioritise, prevent double Requests
  if(stepResponse.getState() != stepResponseState::Idle){   //External logic ensures no two state machines are active at the same time
    targetPosition = stepResponseMotorPosTarget;
  }

  if(moveStepsLaunchRequested){   //Handle manual MoveSteps, checks if no other movent is requested, lowest Prio
    if(stepResponse.getState() == stepResponseState::Idle && determineNBP.getState() == NBPstate::Idle){
      targetPosition = stepperCurrentPos + moveSteps;
      moveStepsLaunchRequested = false;
    }
  }

  if(moveToLaunchRequested){    //Handle manual MoveSteps, checks if no other movent is requested, lowest Prio
    if(stepResponse.getState() == stepResponseState::Idle && determineNBP.getState() == NBPstate::Idle){
      targetPosition = moveTo;
      moveToLaunchRequested = false;
    }
  }

  // 3) Prevent Crashes
  if(upperLimitSwitchPressed){              //is BE in Upper Limit
    if(!previousUpperLimitSwitchPressed){   //Rising Edge Upper Limit
      stepper.stop();                       //Haaaaalt Stopp, hier nach bewegt sich nix mehr hoffentlich, sonst Kurwa Bobre
      upperLimitPos = stepperCurrentPos;
      while (stepper.distanceToGo() != 0){  //Roadblock, to ensure servo is stopped
        stepper.run();                      //keep Servo running
        //Serial.println("Stoping");
      }
    } else if(targetPosition > upperLimitPos){  //If in Limit the second cycle, only allow movement out of Limit
      targetPosition = stepperCurrentPos;
      //Serial.println("Prevented negative Movement");
    }
  }

  if(lowerLimitSwitchPressed){              //Is BE in Lower Limit
    if(!previousLowerLimitSwitchPressed){   //Rising Edge Lower Limit
      stepper.stop();                       //Haaaaalt Stopp, hier bewegt sich nix mehr
      while (stepper.distanceToGo() != 0){  //Roadblock, to ensure servo is stopped
        stepper.run();                      //keep Servo running
        //Serial.println("Still Stoping");
      } 
      BEreferenced = true;    
      stepper.setCurrentPosition(0);        //Reset zero Position at the end of breaking, should stop at same position regardless of end switch
    } else if(targetPosition < 0){          //If in Limit the second cycle, only allow movement out of Limit
      targetPosition = stepperCurrentPos;   //Prevent Servo from driving over End Stop
      //Serial.println("Prevented Positive Movement");
    }  
  }
  previousLowerLimitSwitchPressed = lowerLimitSwitchPressed;
  previousUpperLimitSwitchPressed = upperLimitSwitchPressed;

  stepper.moveTo(-targetPosition);    //set final target
}

//Additional Website functions, that require the state machines, because I cant be bother right now (22:30) to implement it better
//Leck weiter Eier

void setup() {
  Serial.begin(115200);
  
  //Initiate Websocket -----------------------------------------------------------------------
  if (!LittleFS.begin()) Serial.println("LittleFS mount failed");

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(local_IP, gateway, subnet);
  WiFi.softAP(ssid, password, 6, false, 2);
  esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11N);
  Serial.println("AP IP: " + WiFi.softAPIP().toString());
 
  server.serveStatic("/", LittleFS, "/").setDefaultFile("webpage.html");
  server.begin();
 
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  webSocket.enableHeartbeat(5000, 1000, 2);

  //Initiate DetermineNBP State Machine ------------------------------------------------------
  determineNBP.reset();   //Reset to ensure current state is Idle

  //Initiate StepResponse State MAchine ------------------------------------------------------
  stepResponse.reset();   //Reset to ensure current state is Idle

  //Initiate Log Arrays ----------------------------------------------------------------------
  bool logArraysSucessfull = logAllocArray();

  //Stepper Config ---------------------------------------------------------------------------
  stepper.setMaxSpeed(velocitySteps);
  stepper.setAcceleration(500);
  
  //Initiate Upper and Lower Limit Switches --------------------------------------------------
  pinMode(upperLimitSwitchPin, INPUT_PULLUP);
  pinMode(lowerLimitSwitchPin, INPUT_PULLUP);

  //Initiate wire----------------------------------------------------------------------------
  Wire.begin(I2C_SDA, I2C_SCL);

  //Initialize BME --------------------------------------------------------------------------
  bme280_2.begin(0x77);  // Initialize BME280 at the default address 0x77
  bme280_1.begin(0x76);  // Initialize BME280 at the default address 0x76

  bme280Pressure1 = bme280_1.readPressure() / 1000;   //Initial readings in kPa, temporary until calibrate button is implemented
  bme280Pressure2 = bme280_2.readPressure() / 1000;   //Initial readings in kPa, temporary until calibrate button is implemented

  //Initialize ADS -------------------------------------------------------------------------
  ads1015.begin();            // Initialize ads1115 at the default address 0x48
  ads1015.setGain(GAIN_ONE);  // Set Gain to ±4.096V for 0-3.3V signals
  ads1015.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_1, true);
}

void loop() {
  //Gather required Sensor Readings

  if (millis() - balluffPreviousTimeMillis >= balluffSampleTime) {   //Only read new Balluff pressure every balluffSampleTime, getLastConversionResult() pause programm if new value is not available
    balluffPressure = (ads1015.computeVolts(ads1015.readADC_SingleEnded(1)) / 3.3*3000-1000) / 10; //Reads Voltage at ADS and calculates it to Pressure in Pa
    floatBottomWaterPressure = balluffPressure; //Balluff Pressure, as its a differential Sensor lol
    balluffPreviousTimeMillis = millis(); 
  }

  if (millis() - websitePreviousTimeMillis >= websiteUpdateTime){
    websitePreviousTimeMillis = millis(); //Slight loss between previous millis call and this one possible
    sendRegularWebsiteUpdate();
  }

  //Continuous loops
  determineNBP.update();
  stepResponse.update();
  stepperNegotiateMovement();
  stepper.run();
  webSocket.loop();
  if(inHILwireing){
    HILsendStepperPositionI2C(stepperCurrentPos);
  }

  //Continuous checks forspecific stuff
  if (stepResponseLogging) logAddSampleByTime(stepResponseLogResolution, balluffPressure, stepperCurrentPos);   //Adding log entry for stepResponse
  if (NBPLogging) logAddSampleByTime(NBPLogResolution, balluffPressure, stepperCurrentPos);   //Adding log entry for NBP
  if (logSending) sendJsonLogChunk();   //checks if log is to be send, is in loop, so it does not bog down the rest

}