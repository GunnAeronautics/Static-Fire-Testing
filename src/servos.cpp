#include "headers/utils/servos.h"
#include "headers/config/config.h"

float minServo1 = 0;
float maxServo1 = 100;

#define SERVO1_PIN SERVO_K //13 // 45 is unarmed, 135 is release parachute
#define SERVO2_PIN SERVO_L //27
#define SERVO3_PIN SERVO_M //26
#define SERVO4_PIN SERVO_N //34

// #define MIN_FLAP_STATE 0  // angle for minimum flap
// #define MAX_FLAP_STATE 90 // angle for max flaps
Servo servo1; // create servo
Servo servo2; // create servo
Servo servo3; // create servo
Servo servo4; // create servo

int angleToBlink(double power){// scale of 0 to 90
    return 135 -(int)power;//tony rocket method
  }

void deployChute(){
    servo4.write(PARACHUTE_UNDEPLOYED_ANGLE);//for drag flaps
  }
void undeployChute(){
    servo4.write(PARACHUTE_DEPLOYED_ANGLE);
}
void moveFlaps(int power1, int power2, int power3, int power4){
    servo1.write(66+power1);  
    servo2.write(81+power2);//good
    servo3.write(72+power3);//good
    servo4.write(70+power4);//good
}
void servoSetup(){
    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);
    servo3.attach(SERVO3_PIN);
    servo4.attach(SERVO4_PIN);
  
    Serial.println("Servo Attached");


    // for (int i = 0; i < 180; i++)
    // {
    //   servo2.write(i);
    //   servo3.write(i);
    //   // servo4.write(i);
  
    //   delay(10);
    // }
    // for (int i = 180; i > 0; i--)
    // {
    //   servo2.write(i);
    //   servo3.write(i);
    //   // servo4.write(i);
    //   delay(10);
    // }
    // servo4.write(PARACHUTE_UNDEPLOYED_ANGLE);//for drag flaps

    // servo2.write(DRAG_FLAPS_UNDEPLOYED_ANGLE);
    // servo3.write(DRAG_FLAPS_UNDEPLOYED_ANGLE);
    // // servo4.write(DRAG_FLAPS_UNDEPLOYED_ANGLE);

    // Serial.println("Servo Test Done");

}
void openFlaps(){
    servo2.write(DRAG_FLAPS_DEPLOYED_ANGLE);
    servo3.write(DRAG_FLAPS_DEPLOYED_ANGLE);
    // servo4.write(DRAG_FLAPS_DEPLOYED_ANGLE);  
}
void closeFlaps(){
    servo2.write(DRAG_FLAPS_UNDEPLOYED_ANGLE);
    servo3.write(DRAG_FLAPS_UNDEPLOYED_ANGLE);
    // servo4.write(DRAG_FLAPS_UNDEPLOYED_ANGLE);  
}
