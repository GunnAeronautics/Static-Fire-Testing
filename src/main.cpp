// Sup guys this is Tony the main programmer on the ASTRA24-25 tarc team
// make sure to use camelCase for variables and functions
// use ALLCAPS and UNDER_SCORES for definitions
//
#include <Arduino.h>
#include <math.h>

// Configuration and constants
#include "headers/config/config.h"

// Homebrew libraries:
#include "headers/sensors/bmpxxx.h"
#include "headers/sensors/imu.h"
#include "headers/sensors/adxl.h"
#include "headers/utils/sdcard.h"
#include "headers/utils/servos.h"
#include "headers/math/KalmanVelocityEstimator.h"

// Last tuned before 2nd launch 3/22/25 pls don't make the servo horns slip or ur gonna have to do ts again
// Servo deployment angles configured in config.h:
//   - Drag flaps deployed: 45°
//   - Drag flaps undeployed: 135°
//   - Parachute deployed: 170°
//   - Parachute undeployed: 10°

// Time variables
unsigned long lastT;
static int deltaT;
unsigned long startTimeStamp = 0; // ms
unsigned long burnoutTimeStamp = 0; // ms

long timeElapsed = 0;             // time elapsed in flight (ms)
long timeElapsedSinceBurnout = 0;             // time elapsed in flight (ms)

int lastMovementT = 0;            // ms

// Deployment states
bool dragFlapDeployed = false;
bool parachuteDeployed = false;

// States & triggers
// VVV (IMPORTANT) set 0 for testing logging data, 1 for arming the rocket
int flightState = 0;                   // state of the rocket's control
int flightStateAdvancementTrigger = 0; // counts number of times state switching event occurs
int flapDeploymentTrigger = 0;         // counts # of times you should deploy flaps
int numberOfNegatives = 0;
int timesTheRocketIsStill = 0;
float altitudeAccel = 0;
double dragCoefficient = 0;


float error[3] = {0,0,0};
float porportionalPortion[3] = {0,0,0};
float integralPortion[3] = {0,0,0};
float derivativePortion[3] = {0,0,0};
float servoError[3] = {0,0,0};
float P = 0.5;
float integral[3] = {0,0,0};
float I = 0;
float D = 0;
float previousError[3] = {0,0,0};
KalmanVelocityEstimator kalman(1, 3);
RollingAverage noAirBrakeDragCoef(100);
RollingAverage airBrakeDragCoef(100);

// everything related to timing
void timeStuff()
{
  while ((micros()-lastT) < 10000);
  deltaT = micros() - lastT; // deltaT
  lastT = micros();
  // to set a timer for when the rocket launches
  if ((startTimeStamp == 0) && (flightState != 0))
  {
    timeElapsed = 0;
  }
  else
  {
    timeElapsed = millis() - startTimeStamp;
  }

  if (flightState < 3){
    timeElapsedSinceBurnout = 0;
  }
  else{
    timeElapsedSinceBurnout = millis() - burnoutTimeStamp;
  }
}

float predictApogee(float alt, float v, float dragCoef)
{
  return alt + log((dragCoef * v * v / 9.81) + 1) / (2.0 * dragCoef); // copied from mower6.0
}
float predictApogeeIdeal(float alt, float v)
{
  return alt + pow(v, 2) / 2. / GRAVITY;
}
float coefOfDrag(float accel, float v)
{
  float coef = abs(accel / v / v);
  return coef;
}
void openOpenFlap(){
  dragFlapDeployed = true;
  closeSD();
  openOpenSD();
  openFlaps();
}
void closeCloseFlap(){
  dragFlapDeployed = false;
  closeSD();
  openOpenSD();
  closeFlaps();
}

void writeDataHeader(){
  String datalogHeader = 
  "timeElapsed,"
  "alt,"
  "altV,"
  "altA,"
  "predictApogee nobrakes,"
  "predictApogee brakes,"
  "drag coef,"
  "R Deployed,"
  "dragFlaps deployed,"
  "flight state,"
  "time still,"

  "so on"
  "\n";
  logData(datalogHeader);
}

void dataLogging()
{
  BaroData baro = getBaroData();
  String dataString = String(timeElapsed) + ',' +                                                                                   // rocket flight time
                      // String(pressure, DATAPRECISION) + ',' +                                                                  // pressure
                      String(altitude580, DATAPRECISION) + ',' +                                                                  // alt
                      String(altitudeV580, DATAPRECISION) + ',' +                                                                 // velocity - baro derived
                      String(altitudeAccel, DATAPRECISION) + ',' +                                                                         // global axis
                      String(xAccel, DATAPRECISION) + ',' +                                                                         // global axis
                      String(zAccel, DATAPRECISION) + ',' +                                                                         // global axis

                      // String(AccY, DATAPRECISION) + ',' +                                                                           // local axis
                      // String(zenith, DATAPRECISION) + ',' +                                                                         // angle from the vertical
                      String(predictApogee(altitude580, altitudeV580, noAirBrakeDragCoef.getData()), DATAPRECISION) + ',' + // apogee prediction
                      String(predictApogee(altitude580, altitudeV580, airBrakeDragCoef.getData()), DATAPRECISION) + ',' + // apogee prediction

                      String(dragCoefficient, DATAPRECISION) + ',' +
                      (String)parachuteDeployed + ',' +
                      (String)dragFlapDeployed + ',' +
                      (String)flightState + ',' +
                      (String)timesTheRocketIsStill + ',' +

                      "\n";
  logData(dataString);
}
void i2cScan(){//ai generated unfortunately
  byte errors, address;
  int nDevices = 0;

  Serial.println("Scanning...");

  for (address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    errors = Wire.endTransmission();

    if (errors == 0) {
      Serial.print("I2C device found at address 0x");
      if (address < 16) Serial.print("0");
      Serial.print(address, HEX);
      Serial.println("  !");

      nDevices++;
    } else if (errors == 4) {
      Serial.print("Unknown error at address 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
    }
  }

  if (nDevices == 0) {
    Serial.println("No I2C devices found\n");
  } else {
    Serial.println("Done.\n");
  }
  delay(100);
}
void setup()
{

  Serial.begin(115200);
  Serial.println("Serial Begin");

  baroSetup();
  Serial.println("Barometric Sensor Setup Complete");
  Wire.begin(ADXL343_SDA, ADXL343_SCL);
  i2cScan();
  // IMU_BNO055setup();
  // Serial.println("BNO055 Attached");
  adxlSetup();
  IMU_BNO055setup();
  Serial.println("ADXL343 Attached");

  Serial.println("Ground Pressure " + (String)getGroundPressure());
  Serial.println("Ground Temperature " + (String)getGroundTemperature());
  lastAltitude = pressToAlt(getGroundPressure());
  lastAltitudeBuiltIn = getAltitude();

  sdSetup();
  openOpenSD();
  writeDataHeader();
  closeSD();
  openOpenSD();

  servoSetup();
  lastT = micros();
  Serial.println("start");

  pinMode(2, OUTPUT); // blue LED
  digitalWrite(2, HIGH);
  delay(1000);
  openOpenFlap();

  delay(1000);
  closeCloseFlap();
}

void downwardLogic()
{
  if (((float(DESIRED_FLIGHT_TIME - timeElapsed) / 1000) * PARACHUTE_TERM_VELOCITY) > getAltitude())
  { // main logic works!!!
    deployChute();
    parachuteDeployed = true;
  }
  if (getAltitude() < 20.)
  { // saftey (falling down and altitude less than 20)
    deployChute();
    parachuteDeployed = true;
  }
}
float accelVelo = 0;
float predAlt = 0;
unsigned long lastAirBrakeDeployTime = 0;
unsigned long lastAirBrakeRetractTime = 0;
int servoPowers[4] = {0,0,0,0};
void loop()
{
  timeStuff();
  baroDataRead();
  altitudeProcessing(deltaT);
  getADXLData();
  IMUdata(deltaT);
  altitudeAccel = -yAccel;//positive is upward and no gravity factored
  dragCoefficient = abs(altitudeAccel/pow(altitudeV580,2));
  
#ifdef DEBUG
  delay(1000); // you only want a delay because serial printing is gets bogged down
#endif

  // main control things
  switch (flightState)
  {
  case 0: // happy data printing mode
    // moveFlaps(72);//neutral postion
    // moveFlaps(85);//CCW
    // moveFlaps(59);//CW

    dataLogging();
    // openOpenFlap();
    // if (altitude580 > 0.4){
    //   closeSD();
    // }
    #pragma region 
    // dataLogging();
    //yRot
    error[0] = (xRotation*180.0/3.1415926)+90.0;
    error[1] = yRotation*180.0/3.1415926;
    error[2] = zRotation*180.0/3.1415926;
    porportionalPortion[0] = error[0] * P;
    porportionalPortion[1] = error[1] * P;
    porportionalPortion[2] = error[2] * P;

    integral[0] += error[0]*deltaT;
    integral[1] += error[1]*deltaT;
    integral[2] += error[2]*deltaT;

    integralPortion[0] = error[0] * integral[0] * I / 1000000.0;
    integralPortion[1] = error[1] * integral[1] * I / 1000000.0;
    integralPortion[2] = error[2] * integral[2] * I / 1000000.0;

    // if (integralPortion >3){integralPortion = 3;}
    // if (integralPortion <-3){integralPortion = -3;}

    // derivativePortion = error * (error - previousError)*deltaT/1000000.0;
    servoError[0] = porportionalPortion[0] + integralPortion[0];
    servoError[1] = porportionalPortion[1] + integralPortion[1];
    servoError[2] = porportionalPortion[2] + integralPortion[2];

    if (servoError[0] > 9){servoError[0] = 9;}
    if (servoError[0] < -9){servoError[0] = -9;}
    if (servoError[1] > 4){servoError[1] = 4;}
    if (servoError[1] < -4){servoError[1] = -4;}
    if (servoError[2] > 9.0){servoError[2] = 9.0;}
    if (servoError[2] < -9.0){servoError[2] = -9.0;}
    // moveFlaps(72 + servoError);//neutral postion
    // previousError[0] = error[0];
    // previousError[1] = error[1];
    // previousError[2] = error[2];

    // moveFlaps(0,0,0,0);
    // servoError[1] = 0;//no YAW CONTROl
    // servoError[1] = -servoError[1];
    moveFlaps(-servoError[0]+servoError[1],servoError[2]+servoError[1],servoError[0]+servoError[1],-servoError[2]+servoError[1]);
    Serial.print(">");
    // Serial.print("BMP390: ");
    // Serial.print(altitude390,DATAPRECISION);
    // Serial.print(", ");

    // Serial.print("BMP580: ");
    // Serial.print(altitude580,DATAPRECISION);
    // Serial.print(", ");

    // Serial.print("BMP390Velo: ");
    // Serial.print(altitudeV390,DATAPRECISION);
    // Serial.print(", ");

    // Serial.print("AccelZ: ");
    // Serial.print(-9.8-yAccel,DATAPRECISION);
    // Serial.print(", ");

    // Serial.print("AccelZTrue: ");
    // Serial.print(zGlobalAccel,DATAPRECISION);
    // Serial.print(", ");

    Serial.print("xRot: ");
    Serial.print((xRotation*180.0/3.1415926)+90,DATAPRECISION);
    Serial.print(", ");

    Serial.print("yRot: ");
    Serial.print(yRotation*180.0/3.1415926,DATAPRECISION);
    Serial.print(", ");

    Serial.print("zRot: ");
    Serial.print(zRotation*180.0/3.1415926,DATAPRECISION);
    Serial.print(", ");

    // Serial.print("P: ");
    // Serial.print(porportionalPortion,DATAPRECISION);
    // Serial.print(", ");
    // Serial.print("I: ");
    // Serial.print(integralPortion,DATAPRECISION);
    // Serial.print(", ");
    // Serial.print("D: ");
    // Serial.print(derivativePortion,DATAPRECISION);
    // Serial.print(", ");
    // Serial.print("PID: ");
    // Serial.print(servoError,DATAPRECISION);
    Serial.print(", ");
    Serial.print("servo1: ");
    Serial.print(servoError[0],DATAPRECISION);
    Serial.print(", ");
    Serial.print("servo2: ");
    Serial.print(servoError[1],DATAPRECISION);
    Serial.print(", ");
    Serial.print("servo3: ");
    Serial.print(servoError[2],DATAPRECISION);
    Serial.print(", ");
    // Serial.print("servo4: ");
    // Serial.print(servoError[2],DATAPRECISION);
    // Serial.print(", ");
    // Serial.print("BMP580Velo: ");
    // Serial.print(altitudeV580,DATAPRECISION);
    // Serial.print(",");

    // Serial.print("Accel: ");
    // Serial.print(altitudeAccel,DATAPRECISION);
    Serial.println();


    // Serial.println(deltaT);
    #pragma endregion
    break;
  
  case 1: // on the launch pad waiting to be ignited
    // do main rocket logic hereVVV
    Serial.println("waiting on launch pad");

    // check if rocket is off the ground 
    // VVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVVV
    #pragma region 
    if (altitude580 > 10)
    { // tune these thresholds and statements
      flightStateAdvancementTrigger++;
      if (flightStateAdvancementTrigger > 3)
      { // tune this thresholds
        startTimeStamp = millis(); // start the flight timer here
        flightState++;
      }
    }
    else
    {
      flightStateAdvancementTrigger = 0;
    }
    #pragma endregion
    // ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

    break;
  case 2:
    dataLogging();

    //checking if rocket's motor burned out
    //============================================================
    #pragma region 
    if ((altitudeAccel < 0)||(altitudeV580 < 0.5)){//rocket is going downwards
      //checking if rocket going down
      flightStateAdvancementTrigger++;
      if (flightStateAdvancementTrigger > 3){
        burnoutTimeStamp = millis();
        lastAirBrakeRetractTime = millis();

        flightStateAdvancementTrigger = 0;
        flightState ++;
      }
    }
    else{
      flightStateAdvancementTrigger = 0;
    }
    #pragma endregion
    //============================================================

    
  case 3: // flight
    dataLogging();

    if (altitudeV580 >= 0.5){//rocket is going upward
        //bread and butter
          
        if (timeElapsedSinceBurnout < 1000){
          
          closeCloseFlap();
          lastAirBrakeDeployTime = millis();
        }
        else if (timeElapsedSinceBurnout < 2000){
          openOpenFlap();
        }

        else{

        //safety vvv
        if ((altitude580 > DESIRED_APOGEE)){
          openOpenFlap();
        }
        // ^^^
        //cooked saftey
        if (predictApogeeIdeal(altitude580,altitudeV580) < DESIRED_APOGEE){
          closeCloseFlap();
        }

        //the best part
        else{ 
          if (predictApogee(altitude580,altitudeV580,airBrakeDragCoef.getData()) >= DESIRED_APOGEE){
            //moveFlaps(100);
            openOpenFlap();
          }
          else{
            closeCloseFlap();
          }
        }
        }
        if ((dragFlapDeployed == false)&&(lastAirBrakeRetractTime < (millis()-DRAG_FLAP_ARM_TIME))){
          noAirBrakeDragCoef.newData(dragCoefficient);
        }
        if ((dragFlapDeployed == true)&&(lastAirBrakeDeployTime < (millis()-DRAG_FLAP_ARM_TIME))){
          airBrakeDragCoef.newData(dragCoefficient);
        }

      }
        
        
      


    //checking if rocket is past apogee
    //============================================================
    #pragma region 
    if ((altitudeV580 < 0.5)){//rocket is going downwards
      //checking if rocket going down
      flightStateAdvancementTrigger++;
      if (flightStateAdvancementTrigger > 10){
        flightState ++;
        flightStateAdvancementTrigger = 0;
        closeSD();
        openOpenSD();
      }
    }
    else{
      flightStateAdvancementTrigger = 0;
    }
    #pragma endregion
    //============================================================
    break;
  case 4:
    closeSD();
    openOpenSD();
    dataLogging();

    closeCloseFlap();

    downwardLogic();
    
    //checking if rocket on the ground
    //============================================================
    #pragma region 
    if (((altitudeV580 > -1)&&(altitudeV580 < 1))||(timeElapsed > 100000)){//on the ground or 100 sec has passed
      timesTheRocketIsStill ++;
    }
    else{
      timesTheRocketIsStill = 0;
    }
    if (timesTheRocketIsStill > 30){
      flightState ++;
    }
    #pragma endregion
    //============================================================
  

    break;
  case 5:
    closeSD();

    Serial.println("We done");
    break; 
    
  }
}
// wow looks like the code is super neat < 200 lines woaw
/*
If u are reading this it looks like ur the 1 other person who has read the code
persons reading this count: 2
Heres a donut:
                       $@@@$$$######
                     $@@@@@@$$#**!=!!**##
                   #$$@@@@@$$$##!=:::;=!*###
                  *#$$$@@@@@$$$$#*=.~:;;!!*#$$$
                 =*##$$$$@@@@$$$$##*;,-:=!*#$$$@$#
                 =*###$$$$$$$$$$$$$$#*!-~=!*#$$@@@$#
                 ;!!*####$$$$$$$$$$$$$##*!==!*#$$$@$$*
                 ;=!**####$$$$$$$$$$$$$$###**!!*##$$$$#
                  ;=!!***######$$$$$$$$$$$$$############
                  ~;=!!!!**#*######$#$$$$$$$############*
                   ~:;=!!!*!***#*######################**=
                    -~;;=!!!!!********#############****!!=
                      -:;;;==!!!!!!**!****************!!=;
                       .-~::;;====!!!!!!*!!*!**!!!!!!==;;~
                         .--~::;;=;====!!=!==!!=!!===;;:~
                            .,-~~:::;:;;;;=;;==;;;;;::~-
                               ..,--~~~~::::::::::~--.
*/