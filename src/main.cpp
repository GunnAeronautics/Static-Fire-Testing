#include "HX711.h"

// HX711 circuit wiring
const int CELL_1_DT_PIN = 16;
const int CELL_1_CLK_PIN = 27;
const int CELL_2_DT_PIN = 5;
const int CELL_2_CLK_PIN = 14;
const int CELL_3_DT_PIN = 18;
const int CELL_3_CLK_PIN = 12;
const int CELL_4_DT_PIN = 19;
const int CELL_4_CLK_PIN = 4;


unsigned long lastT0;
int deltaT0;
unsigned long lastT1;
int deltaT1;
int deltaT;
unsigned long lastT;

HX711 scale1;
HX711 scale2;
HX711 scale3;
HX711 scale4;
int offset1;
int offset2;
int offset3;
int offset4;

double force1;
double force2;
double force3;
double force4;
double scaleFactor1 = 0.0000346;
double scaleFactor2 = 0.0000298;
double scaleFactor3 = 0.0000767;
double scaleFactor4 = 0.0000848;
bool core1done = false;
bool core0done = false;

void TaskCore0(void *pvParameters) {
    deltaT0 = micros() - lastT0;
    lastT0 = micros();
    if (digitalRead(15) == LOW){
      offset1 = scale1.read_average(100);
      offset2 = scale2.read_average(100);

      Serial.println("TARE0");
    }
    if (digitalRead(CELL_1_DT_PIN) == LOW){
      force1 = (scale1.read() - offset1)*scaleFactor1;
    }
    if (digitalRead(CELL_2_DT_PIN) == LOW){
      force2 = (scale2.read() - offset2)*scaleFactor2;
    }
      // Serial.print(", DELTA T:  ");
      // Serial.print(deltaT0);
    // if (digitalRead(CELL_2_DT_PIN) == LOW);
    //   Serial.print(", SCALE2: ");
    //   Serial.print(scale2.read());
    //vTaskDelay(1000 / portTICK_PERIOD_MS); // delay 1 second
    core0done = true;

    vTaskDelete(NULL);

  }

void TaskCore1(void *pvParameters) {
    deltaT1 = micros() - lastT1;
    lastT1 = micros();
    if (digitalRead(15) == LOW){
      offset3 = scale3.read_average(100);
      offset4 = scale4.read_average(100);

      Serial.println("TARE0");
    }
    if (digitalRead(CELL_3_DT_PIN) == LOW){
      force3 = (scale3.read() - offset3)*scaleFactor3;
    }
    if (digitalRead(CELL_4_DT_PIN) == LOW){
      force4 = (scale4.read() - offset4)*scaleFactor4;
    }

  core1done = true;
  vTaskDelete(NULL);
}


void setup() {
  Serial.begin(115200);
  Serial.print("BEGIN SERIAL");

  scale1.begin(CELL_1_DT_PIN, CELL_1_CLK_PIN,64);
  scale2.begin(CELL_2_DT_PIN, CELL_2_CLK_PIN,64);
  scale3.begin(CELL_3_DT_PIN, CELL_3_CLK_PIN,64);
  scale4.begin(CELL_4_DT_PIN, CELL_4_CLK_PIN,64);

  delay(500);
  Serial.println("BEGIN");

  // Create task on Core 0
}


void loop() {
  deltaT = micros() - lastT1;
  lastT = micros();

  // Create task on Core 1
  core0done = false;
  core1done = false;
  xTaskCreatePinnedToCore(
    TaskCore0,          // Function
    "TaskCore0",        // Name
    10000,              // Stack size (bytes)
    NULL,               // Parameters
    1,                  // Priority
    NULL,               // Task handle
    0);                 // Core 0

  xTaskCreatePinnedToCore(
    TaskCore1,
    "TaskCore1",
    10000,
    NULL,
    1,
    NULL,
    1);                 // Core 1


  while (core0done == false){delay(5);int i = 1+1;};
  Serial.print(">");
  Serial.print("force1:");
  Serial.print(force1);
  Serial.print(",");
  Serial.print("force2:");
  Serial.print(force2);
  Serial.print(",");
  Serial.print("force3:");
  Serial.print(force3);
  Serial.print(",");
  Serial.print("force4:");
  Serial.print(force4);
  Serial.print(",");
  Serial.print("force:");
  Serial.print(force1+force2+force3+force4);
  Serial.print(",");
  Serial.print("deltaT:");
  Serial.print(deltaT);
  Serial.println();
  // if (digitalRead(CELL_3_DT_PIN) == LOW);
  //   Serial.print(", SCALE3: ");
  //   Serial.print(scale3.read());
  // if (digitalRead(CELL_4_DT_PIN) == LOW);
  //   Serial.print(", SCALE4: ");
  //   Serial.print(scale4.read());
  // // if (scale1.wait_ready_timeout(1000)) {
  //   // long reading = scale.read();
  //   // Serial.print("> HX711reading: ");
  //   // Serial.print(reading);
  //   // Serial.print(", deltaT: ");
  //   Serial.print(",");

  //   Serial.print(deltaT);
  //   Serial.println();
}