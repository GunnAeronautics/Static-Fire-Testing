#include "HX711.h"

// HX711 circuit wiring
const int CELL_1_DT_PIN = 16;
const int CELL_1_CLK_PIN = 27;
const int CELL_2_DT_PIN = 5;
const int CELL_2_CLK_PIN = 13;
const int CELL_3_DT_PIN = 18;
const int CELL_3_CLK_PIN = 14;
const int CELL_4_DT_PIN = 19;
const int CELL_4_CLK_PIN = 4;


unsigned long lastT0;
int deltaT0;
unsigned long lastT1;
int deltaT1;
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

void TaskCore0(void *pvParameters) {
  delay(1000);
  for (;;) {
    deltaT0 = micros() - lastT0;
    lastT0 = micros();
    if (digitalRead(15) == LOW){
      offset1 = scale1.read_average(100);
      offset2 = scale2.read_average(100);

      Serial.println("TARE0");
    }
    if (digitalRead(CELL_1_DT_PIN) == LOW);
      force1 = scale1.read() - offset1;
      Serial.println("1: " + (String)(force1) + " t: " +millis());
    if (digitalRead(CELL_2_DT_PIN) == LOW);
      force2 = scale2.read() - offset1;
      Serial.println("1: " + (String)(force2) + " t: " +millis());
    Serial.print("HI");
      // Serial.print(", DELTA T:  ");
      // Serial.print(deltaT0);
    // if (digitalRead(CELL_2_DT_PIN) == LOW);
    //   Serial.print(", SCALE2: ");
    //   Serial.print(scale2.read());
    //vTaskDelay(1000 / portTICK_PERIOD_MS); // delay 1 second
  
  }
}

void TaskCore1(void *pvParameters) {
  delay(1000);

  for (;;) {
    // deltaT1 = micros() - lastT1;
    // lastT1 = micros();

    // if (digitalRead(CELL_3_DT_PIN) == LOW);
    //   Serial.print(", SCALE3: ");
    //   Serial.print(scale3.read());
    // if (digitalRead(CELL_4_DT_PIN) == LOW);
    //   Serial.print(", SCALE4: ");
    //   Serial.print(scale4.read());
    //vTaskDelay(500 / portTICK_PERIOD_MS); // delay 0.5 seconds
  }
}


void setup() {
  Serial.begin(115200);
  Serial.print("BEGIN SERIAL");

  scale1.begin(CELL_1_DT_PIN, CELL_1_CLK_PIN,64);
  scale2.begin(CELL_2_DT_PIN, CELL_2_CLK_PIN,64);
  scale3.begin(CELL_3_DT_PIN, CELL_3_CLK_PIN,64);
  scale4.begin(CELL_4_DT_PIN, CELL_4_CLK_PIN,64);

  delay(500);
  scale1.tare();
  Serial.println("BEGIN");

  // Create task on Core 0
  xTaskCreatePinnedToCore(
    TaskCore0,          // Function
    "TaskCore0",        // Name
    10000,              // Stack size (bytes)
    NULL,               // Parameters
    1,                  // Priority
    NULL,               // Task handle
    0);                 // Core 0

  // Create task on Core 1
  xTaskCreatePinnedToCore(
    TaskCore1,
    "TaskCore1",
    100000,
    NULL,
    1,
    NULL,
    1);                 // Core 1
}


void loop() {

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