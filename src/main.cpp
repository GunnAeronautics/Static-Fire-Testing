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
void setup()
{

  Serial.begin(115200);
  Serial.println("Serial Begin");

  baroSetup();
  Serial.println("Barometric Sensor Setup Complete");
  Wire.begin(ADXL343_SDA, ADXL343_SCL);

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
float error;
unsigned long lastAirBrakeDeployTime = 0;
unsigned long lastAirBrakeRetractTime = 0;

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
    dataLogging();
    // openOpenFlap();
    // if (altitude580 > 0.4){
    //   closeSD();
    // }
    #pragma region 
    // dataLogging();

    Serial.print(">");
    Serial.print("BMP390: ");
    Serial.print(altitude390,DATAPRECISION);
    Serial.print(", ");

    Serial.print("BMP580: ");
    Serial.print(altitude580,DATAPRECISION);
    Serial.print(", ");

    Serial.print("BMP390Velo: ");
    Serial.print(altitudeV390,DATAPRECISION);
    Serial.print(", ");

    Serial.print("AccelZ: ");
    Serial.print(-9.8-yAccel,DATAPRECISION);
    Serial.print(", ");

    Serial.print("AccelZTrue: ");
    Serial.print(zGlobalAccel,DATAPRECISION);
    Serial.print(", ");

    Serial.print("BMP580Velo: ");
    Serial.print(altitudeV580,DATAPRECISION);
    Serial.print(",");

    Serial.print("Accel: ");
    Serial.print(altitudeAccel,DATAPRECISION);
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