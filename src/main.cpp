#include <Arduino.h>


#include "Compass.h"
#include <SPI.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
//#include <Adafruit_BNO08x.h>
#include <Adafruit_MCP23X17.h>

//#define BNO08X_RESET -1
#define TIMEOUT_BOOT_BNO 100
//Adafruit_MCP23X17 mcp;

#define BNO08X_PS0    4   // WAKE / PS0
#define BNO08X_INT    5
#define BNO08X_RESET  6
#define BNO08X_CS     7

unsigned long millisOld;
const unsigned long vibrationDurationMillis = 200UL;
const unsigned long vibrationIntervalMillis = 1000UL;
const unsigned long serialKeepDurationMillis = 10UL * 1000UL;

int degree_shift;
long lastSerialRecv = -10000L;
float lastSerialHeading = 0.0f;

Compass compass;
/*Adafruit_BNO08x bno08x(BNO08X_RESET); */

BNO08x imu;

void waitForUser() {
  Serial.println("=== Waiting for user ===");
  Serial.println("Send any character to start setup");

  while (!Serial) { }  // wait for USB
  while (!Serial.available()) { }

  Serial.read(); // consume char
  Serial.println("=== Starting setup ===");
}



void sensorValueToDegree(int &degree_shift);

void setup() {


    Serial.begin(9600);
    Serial.println("Setup started");
    waitForUser(); 
    pinMode(BNO08X_PS0, OUTPUT);
    digitalWrite(BNO08X_PS0, LOW);   // PS0 LOW = SPI mode

    SPI.begin();

    delay(200);  // allow BNO085 boot

    if (!imu.beginSPI(BNO08X_CS, BNO08X_INT, BNO08X_PS0, BNO08X_RESET)) {
        Serial.println("BNO08x SPI not detected!");
        while (1);
    }

    Serial.println("BNO08x ready (SPI)");

    Compass::setReports(&imu,
                        SH2_ROTATION_VECTOR,
                        compass.getReportInterval());
}



void loop() {


    delay(10);


    float heading = compass.getHeading(&imu, degree_shift);
    Serial.println(heading);
    

}
