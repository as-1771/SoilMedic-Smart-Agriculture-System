#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <AccelStepper.h>
#include <HardwareSerial.h>
#include <OneWire.h>
#include <DallasTemperature.h>


// =================================================
// PIN DEFINITIONS
// =================================================

// ---------------- SOIL ----------------

#define SOIL_AO 34
#define SOIL_DO 27


// ---------------- RELAY / PUMP ----------------

#define RELAY_PIN 23


// ---------------- FOGGER RELAY ----------------

#define FOGGER_RELAY_PIN 18


// ---------------- MANUAL SWITCH ----------------

#define SWITCH_PIN 5


// ---------------- DHT22 ----------------

#define DHT_PIN 25
#define DHT_TYPE DHT22


// ---------------- DS18B20 ----------------

#define ONE_WIRE_BUS 33


// ---------------- 4 LDR ----------------

#define LDR1 32
#define LDR2 35
#define LDR3 36
#define LDR4 39


// ---------------- A4988 ----------------

#define STEP_PIN 26
#define DIR_PIN 4

#define MOTOR_INTERFACE_TYPE 1


// ---------------- RS485 / NPK ----------------

#define RS485_RX 16
#define RS485_TX 17

// GPIO 4 is already used by stepper DIR
// So DE and RE use GPIO 14
#define RS485_DE_RE 14

#define SENSOR_ID 1


// =================================================
// NPK REGISTER ADDRESSES
// =================================================

#define NITROGEN_REG   0x001E
#define PHOSPHORUS_REG 0x001F
#define POTASSIUM_REG  0x0020


// =================================================
// LCD
// =================================================

LiquidCrystal_I2C lcd(0x27, 16, 2);


// =================================================
// DHT22
// =================================================

DHT dht(DHT_PIN, DHT_TYPE);


// =================================================
// DS18B20
// =================================================

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);


// =================================================
// STEPPER
// =================================================

AccelStepper stepper(
  MOTOR_INTERFACE_TYPE,
  STEP_PIN,
  DIR_PIN
);


// =================================================
// RS485
// =================================================

HardwareSerial RS485Serial(2);


// =================================================
// SOIL CALIBRATION
// =================================================

const int DRY_VALUE = 4095;
const int WET_VALUE = 1200;


// =================================================
// NO SOIL
// =================================================

const int NO_SOIL_VALUE = 4094;


// =================================================
// PUMP THRESHOLDS
// =================================================

const int PUMP_ON_THRESHOLD = 3;
const int PUMP_OFF_THRESHOLD = 70;


// =================================================
// PUMP STATE
// =================================================

bool pumpState = false;


// =================================================
// FOGGER THRESHOLDS
// =================================================

const float FOGGER_ON_HUMIDITY = 60.0;
const float FOGGER_OFF_HUMIDITY = 70.0;


// =================================================
// FOGGER STATE
// =================================================

bool foggerState = false;


// =================================================
// LDR SETTINGS
// =================================================

const int LIGHT_DIFFERENCE = 150;
const int LDR_STEP_AMOUNT = 10;


// =================================================
// DHT VARIABLES
// =================================================

float humidity = 0.0;
float temperature = 0.0;

unsigned long lastDHTRead = 0;

const unsigned long DHT_INTERVAL = 2000;


// =================================================
// DS18B20 VARIABLES
// =================================================

float soilTemperature = 0.0;


// =================================================
// LCD VARIABLES
// =================================================

unsigned long lastLCDChange = 0;

const unsigned long LCD_INTERVAL = 2000;

int lcdScreen = 0;


// =================================================
// NPK VARIABLES
// =================================================

uint16_t nitrogen = 0;
uint16_t phosphorus = 0;
uint16_t potassium = 0;

bool nitrogenOK = false;
bool phosphorusOK = false;
bool potassiumOK = false;

unsigned long lastNPKRead = 0;

// Read NPK every 5 seconds
const unsigned long NPK_INTERVAL = 5000;


// =================================================
// MODBUS CRC
// =================================================

uint16_t calculateCRC(uint8_t *data, uint8_t length) {

  uint16_t crc = 0xFFFF;

  for (uint8_t i = 0; i < length; i++) {

    crc ^= data[i];

    for (uint8_t j = 0; j < 8; j++) {

      if (crc & 0x0001) {

        crc >>= 1;
        crc ^= 0xA001;
      }
      else {

        crc >>= 1;
      }
    }
  }

  return crc;
}


// =================================================
// READ ONE NPK REGISTER
// =================================================

bool readNPKRegister(uint16_t registerAddress, uint16_t &value) {

  uint8_t request[8];

  request[0] = SENSOR_ID;
  request[1] = 0x03;

  request[2] = (registerAddress >> 8) & 0xFF;
  request[3] = registerAddress & 0xFF;

  request[4] = 0x00;
  request[5] = 0x01;

  uint16_t crc = calculateCRC(request, 6);

  request[6] = crc & 0xFF;
  request[7] = (crc >> 8) & 0xFF;


  // ------------------------------------------------
  // CLEAR OLD DATA
  // ------------------------------------------------

  while (RS485Serial.available()) {
    RS485Serial.read();
  }


  // ------------------------------------------------
  // TRANSMIT MODE
  // ------------------------------------------------

  digitalWrite(RS485_DE_RE, HIGH);

  delay(2);

  RS485Serial.write(request, 8);

  RS485Serial.flush();


  // ------------------------------------------------
  // RECEIVE MODE
  // ------------------------------------------------

  digitalWrite(RS485_DE_RE, LOW);


  // ------------------------------------------------
  // RECEIVE RESPONSE
  // ------------------------------------------------

  uint8_t response[7];

  uint8_t index = 0;

  unsigned long startTime = millis();

  while (millis() - startTime < 1000) {

    if (RS485Serial.available()) {

      response[index] = RS485Serial.read();

      index++;

      if (index >= 7) {
        break;
      }
    }
  }


  // ------------------------------------------------
  // CHECK LENGTH
  // ------------------------------------------------

  if (index != 7) {

    return false;
  }


  // ------------------------------------------------
  // CHECK SENSOR ID
  // ------------------------------------------------

  if (response[0] != SENSOR_ID) {

    return false;
  }


  // ------------------------------------------------
  // CHECK FUNCTION
  // ------------------------------------------------

  if (response[1] != 0x03) {

    return false;
  }


  // ------------------------------------------------
  // CHECK BYTE COUNT
  // ------------------------------------------------

  if (response[2] != 0x02) {

    return false;
  }


  // ------------------------------------------------
  // CHECK CRC
  // ------------------------------------------------

  uint16_t receivedCRC =
      response[5] |
      ((uint16_t)response[6] << 8);

  uint16_t calculatedCRC =
      calculateCRC(response, 5);

  if (receivedCRC != calculatedCRC) {

    return false;
  }


  // ------------------------------------------------
  // GET VALUE
  // ------------------------------------------------

  value =
      ((uint16_t)response[3] << 8) |
      response[4];


  return true;
}


// =================================================
// READ ALL NPK VALUES
// =================================================

void readNPKSensor() {

  // ------------------------------------------------
  // NITROGEN
  // ------------------------------------------------

  nitrogenOK =
      readNPKRegister(
        NITROGEN_REG,
        nitrogen
      );

  delay(100);


  // ------------------------------------------------
  // PHOSPHORUS
  // ------------------------------------------------

  phosphorusOK =
      readNPKRegister(
        PHOSPHORUS_REG,
        phosphorus
      );

  delay(100);


  // ------------------------------------------------
  // POTASSIUM
  // ------------------------------------------------

  potassiumOK =
      readNPKRegister(
        POTASSIUM_REG,
        potassium
      );
}


// =================================================
// SETUP
// =================================================

void setup() {

  Serial.begin(115200);


  // =================================================
  // SOIL SENSOR
  // =================================================

  pinMode(SOIL_AO, INPUT);
  pinMode(SOIL_DO, INPUT);

  analogSetPinAttenuation(
    SOIL_AO,
    ADC_11db
  );


  // =================================================
  // RELAY
  // =================================================

  pinMode(RELAY_PIN, OUTPUT);

  // Active LOW relay
  // HIGH = OFF
  // LOW  = ON

  digitalWrite(RELAY_PIN, HIGH);

  pumpState = false;


  // =================================================
  // FOGGER RELAY
  // =================================================

  pinMode(FOGGER_RELAY_PIN, OUTPUT);

  // Active LOW relay
  // HIGH = OFF
  // LOW  = ON

  digitalWrite(
    FOGGER_RELAY_PIN,
    HIGH
  );

  foggerState = false;


  // =================================================
  // MANUAL SWITCH
  // =================================================

  pinMode(
    SWITCH_PIN,
    INPUT_PULLUP
  );


  // =================================================
  // DHT22
  // =================================================

  dht.begin();


  // =================================================
  // DS18B20
  // =================================================

  sensors.begin();

  Serial.println("DS18B20 Temperature Test");


  // =================================================
  // LDR
  // =================================================

  pinMode(LDR1, INPUT);
  pinMode(LDR2, INPUT);
  pinMode(LDR3, INPUT);
  pinMode(LDR4, INPUT);

  analogSetPinAttenuation(
    LDR1,
    ADC_11db
  );

  analogSetPinAttenuation(
    LDR2,
    ADC_11db
  );

  analogSetPinAttenuation(
    LDR3,
    ADC_11db
  );

  analogSetPinAttenuation(
    LDR4,
    ADC_11db
  );


  // =================================================
  // STEPPER
  // =================================================

  stepper.setMaxSpeed(500);

  stepper.setAcceleration(200);

  stepper.setCurrentPosition(0);


  // =================================================
  // RS485
  // =================================================

  pinMode(
    RS485_DE_RE,
    OUTPUT
  );

  // Start in receive mode

  digitalWrite(
    RS485_DE_RE,
    LOW
  );

  RS485Serial.begin(
    4800,
    SERIAL_8N1,
    RS485_RX,
    RS485_TX
  );


  // =================================================
  // LCD
  // =================================================

  lcd.init();
  lcd.backlight();

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("Smart Plant");

  lcd.setCursor(0, 1);
  lcd.print("Starting...");

  delay(2000);

  lcd.clear();


  // =================================================
  // SERIAL START MESSAGE
  // =================================================

  Serial.println("================================");
  Serial.println("SMART PLANT SYSTEM");
  Serial.println("================================");

  Serial.println("NPK RS485 Started");
  Serial.println("Baud: 4800");
  Serial.println("Sensor ID: 1");
  Serial.println("Fogger Relay: GPIO 18");
}


// =================================================
// LOOP
// =================================================

void loop() {


  // =================================================
  // READ MANUAL SWITCH
  // =================================================

  int switchState =
      digitalRead(SWITCH_PIN);


  // =================================================
  // READ SOIL
  // =================================================

  int analogValue =
      analogRead(SOIL_AO);


  // =================================================
  // READ 4 LDRs
  // =================================================

  int light1 =
      analogRead(LDR1);

  int light2 =
      analogRead(LDR2);

  int light3 =
      analogRead(LDR3);

  int light4 =
      analogRead(LDR4);


  // =================================================
  // DHT22
  // =================================================

  if (millis() - lastDHTRead >= DHT_INTERVAL) {

    lastDHTRead = millis();

    float newHumidity =
        dht.readHumidity();

    float newTemperature =
        dht.readTemperature();


    if (!isnan(newHumidity) &&
        !isnan(newTemperature)) {

      humidity = newHumidity;

      temperature = newTemperature;
    }
  }


  // =================================================
  // FOGGER CONTROL
  // =================================================

  if (humidity <= FOGGER_ON_HUMIDITY) {

    foggerState = true;

    // Active LOW relay
    // LOW = ON

    digitalWrite(
      FOGGER_RELAY_PIN,
      LOW
    );
  }

  else if (humidity >= FOGGER_OFF_HUMIDITY) {

    foggerState = false;

    // Active LOW relay
    // HIGH = OFF

    digitalWrite(
      FOGGER_RELAY_PIN,
      HIGH
    );
  }


  // =================================================
  // DS18B20
  // =================================================

  sensors.requestTemperatures();

  float newSoilTemperature =
      sensors.getTempCByIndex(0);

  if (newSoilTemperature == DEVICE_DISCONNECTED_C) {

    Serial.println("DS18B20 not detected!");
  }
  else {

    soilTemperature = newSoilTemperature;

    Serial.print("Soil Temperature: ");
    Serial.print(soilTemperature);
    Serial.println(" °C");
  }


  // =================================================
  // NPK
  // =================================================

  if (millis() - lastNPKRead >= NPK_INTERVAL) {

    lastNPKRead = millis();

    readNPKSensor();

    Serial.println();
    Serial.println("-------- NPK --------");

    if (nitrogenOK) {

      Serial.print("Nitrogen: ");
      Serial.print(nitrogen);
      Serial.println(" mg/kg");

    }
    else {

      Serial.println("Nitrogen: READ ERROR");
    }


    if (phosphorusOK) {

      Serial.print("Phosphorus: ");
      Serial.print(phosphorus);
      Serial.println(" mg/kg");

    }
    else {

      Serial.println("Phosphorus: READ ERROR");
    }


    if (potassiumOK) {

      Serial.print("Potassium: ");
      Serial.print(potassium);
      Serial.println(" mg/kg");

    }
    else {

      Serial.println("Potassium: READ ERROR");
    }

    Serial.println("--------------------");
  }


  // =================================================
  // SOIL / PUMP CONTROL
  // =================================================

  bool noSoil = false;


  if (analogValue >= NO_SOIL_VALUE) {

    // No soil

    noSoil = true;

    // Safety
    pumpState = false;

    digitalWrite(
      RELAY_PIN,
      HIGH
    );
  }


  else {

    // =================================================
    // CALCULATE MOISTURE
    // =================================================

    int moisturePercent =
        map(
          analogValue,
          DRY_VALUE,
          WET_VALUE,
          0,
          100
        );


    moisturePercent =
        constrain(
          moisturePercent,
          0,
          100
        );


    // =================================================
    // MANUAL OFF
    // =================================================

    if (switchState == LOW) {

      pumpState = false;

      digitalWrite(
        RELAY_PIN,
        HIGH
      );
    }


    // =================================================
    // AUTOMATIC PUMP
    // =================================================

    else {

      // ------------------------------------------------
      // PUMP OFF
      // ------------------------------------------------

      if (pumpState == false) {

        // Start watering at 3% or below

        if (moisturePercent <=
            PUMP_ON_THRESHOLD) {

          pumpState = true;

          digitalWrite(
            RELAY_PIN,
            LOW
          );
        }
      }


      // ------------------------------------------------
      // PUMP ON
      // ------------------------------------------------

      else {

        // Stop at 70% or above

        if (moisturePercent >=
            PUMP_OFF_THRESHOLD) {

          pumpState = false;

          digitalWrite(
            RELAY_PIN,
            HIGH
          );
        }

        else {

          // Keep pump ON

          digitalWrite(
            RELAY_PIN,
            LOW
          );
        }
      }
    }
  }


  // =================================================
  // FIND STRONGEST LDR
  // =================================================

  int highestLight = light1;

  int strongestLDR = 1;


  if (light2 > highestLight) {

    highestLight = light2;

    strongestLDR = 2;
  }


  if (light3 > highestLight) {

    highestLight = light3;

    strongestLDR = 3;
  }


  if (light4 > highestLight) {

    highestLight = light4;

    strongestLDR = 4;
  }


  // =================================================
  // FIND WEAKEST LDR
  // =================================================

  int lowestLight = light1;


  if (light2 < lowestLight) {

    lowestLight = light2;
  }


  if (light3 < lowestLight) {

    lowestLight = light3;
  }


  if (light4 < lowestLight) {

    lowestLight = light4;
  }


  // =================================================
  // LIGHT DIFFERENCE
  // =================================================

  int difference =
      highestLight - lowestLight;


  // =================================================
  // STEPPER CONTROL
  // =================================================

  if (difference >
      LIGHT_DIFFERENCE) {


    // ------------------------------------------------
    // Only move when previous movement is finished
    // ------------------------------------------------

    if (stepper.distanceToGo() == 0) {


      // ----------------------------------------------
      // LDR 1
      // ----------------------------------------------

      if (strongestLDR == 1) {

        Serial.println(
          "Moving toward LDR 1"
        );

        digitalWrite(
          DIR_PIN,
          HIGH
        );

        stepper.move(
          LDR_STEP_AMOUNT
        );
      }


      // ----------------------------------------------
      // LDR 2
      // ----------------------------------------------

      else if (strongestLDR == 2) {

        Serial.println(
          "Moving toward LDR 2"
        );

        digitalWrite(
          DIR_PIN,
          HIGH
        );

        stepper.move(
          LDR_STEP_AMOUNT
        );
      }


      // ----------------------------------------------
      // LDR 3
      // ----------------------------------------------

      else if (strongestLDR == 3) {

        Serial.println(
          "Moving toward LDR 3"
        );

        digitalWrite(
          DIR_PIN,
          LOW
        );

        stepper.move(
          LDR_STEP_AMOUNT
        );
      }


      // ----------------------------------------------
      // LDR 4
      // ----------------------------------------------

      else if (strongestLDR == 4) {

        Serial.println(
          "Moving toward LDR 4"
        );

        digitalWrite(
          DIR_PIN,
          LOW
        );

        stepper.move(
          LDR_STEP_AMOUNT
        );
      }
    }
  }


  // =================================================
  // RUN STEPPER
  // =================================================

  stepper.run();


  // =================================================
  // CALCULATE MOISTURE FOR LCD
  // =================================================

  int moisturePercent = 0;


  if (!noSoil) {

    moisturePercent =
        map(
          analogValue,
          DRY_VALUE,
          WET_VALUE,
          0,
          100
        );

    moisturePercent =
        constrain(
          moisturePercent,
          0,
          100
        );
  }


  // =================================================
  // LCD SCREEN CHANGE
  // =================================================

  if (millis() - lastLCDChange >=
      LCD_INTERVAL) {

    lastLCDChange = millis();

    lcdScreen++;

    // Now we have 4 screens

    if (lcdScreen > 3) {

      lcdScreen = 0;
    }

    lcd.clear();
  }


  // =================================================
  // LCD SCREEN 0
  // SOIL + PUMP
  // =================================================

  if (lcdScreen == 0) {

    if (noSoil) {

      lcd.setCursor(0, 0);

      lcd.print("Soil: NO SOIL  ");
    }

    else {

      lcd.setCursor(0, 0);

      lcd.print("Soil: ");

      lcd.print(moisturePercent);

      lcd.print("%      ");
    }


    lcd.setCursor(0, 1);

    lcd.print("Pump:");

    if (pumpState) {

      lcd.print("ON ");

    }
    else {

      lcd.print("OFF");
    }


    lcd.print(" M:");

    if (switchState == LOW) {

      lcd.print("OFF");

    }
    else {

      lcd.print("ON ");
    }
  }


  // =================================================
  // LCD SCREEN 1
  // HUMIDITY + TEMPERATURE
  // =================================================

  else if (lcdScreen == 1) {

    lcd.setCursor(0, 0);

    lcd.print("Hum: ");

    lcd.print(
      humidity,
      1
    );

    lcd.print("%      ");


    lcd.setCursor(0, 1);

    lcd.print("Temp: ");

    lcd.print(
      temperature,
      1
    );

    lcd.print("C      ");
  }


  // =================================================
  // LCD SCREEN 2
  // LDR
  // =================================================

  else if (lcdScreen == 2) {

    lcd.setCursor(0, 0);

    lcd.print("LDR");

    lcd.print(
      strongestLDR
    );

    lcd.print(":");

    lcd.print(
      highestLight
    );

    lcd.print("      ");


    lcd.setCursor(0, 1);

    lcd.print("Diff:");

    lcd.print(
      difference
    );


    if (difference >
        LIGHT_DIFFERENCE) {

      lcd.print(" Move");

    }
    else {

      lcd.print(" Stop");
    }
  }


  // =================================================
  // LCD SCREEN 3
  // NPK
  // =================================================

  else if (lcdScreen == 3) {

    lcd.setCursor(0, 0);

    lcd.print("N:");

    if (nitrogenOK) {

      lcd.print(nitrogen);

    }
    else {

      lcd.print("ERR");
    }


    lcd.print(" P:");

    if (phosphorusOK) {

      lcd.print(phosphorus);

    }
    else {

      lcd.print("ERR");
    }


    lcd.setCursor(0, 1);

    lcd.print("K:");

    if (potassiumOK) {

      lcd.print(potassium);

    }
    else {

      lcd.print("ERR");
    }

    lcd.print(" mg/kg");
  }


  // =================================================
  // SERIAL MONITOR
  // =================================================

  Serial.print("Soil Raw: ");
  Serial.print(analogValue);


  if (noSoil) {

    Serial.print(" | NO SOIL");
  }

  else {

    Serial.print(" | Soil: ");
    Serial.print(moisturePercent);
    Serial.print("%");
  }


  Serial.print(" | Humidity: ");
  Serial.print(humidity, 1);
  Serial.print("%");


  Serial.print(" | Temp: ");
  Serial.print(temperature, 1);
  Serial.print(" C");


  Serial.print(" | Soil Temp: ");
  Serial.print(soilTemperature, 1);
  Serial.print(" C");


  Serial.print(" | Fogger: ");

  if (foggerState) {

    Serial.print("ON");
  }
  else {

    Serial.print("OFF");
  }


  Serial.print(" | LDR1: ");
  Serial.print(light1);


  Serial.print(" | LDR2: ");
  Serial.print(light2);


  Serial.print(" | LDR3: ");
  Serial.print(light3);


  Serial.print(" | LDR4: ");
  Serial.print(light4);


  Serial.print(" | Strongest: LDR");
  Serial.print(strongestLDR);


  Serial.print(" | Difference: ");
  Serial.print(difference);


  Serial.print(" | N: ");

  if (nitrogenOK) {
    Serial.print(nitrogen);
  }
  else {
    Serial.print("ERR");
  }


  Serial.print(" | P: ");

  if (phosphorusOK) {
    Serial.print(phosphorus);
  }
  else {
    Serial.print("ERR");
  }


  Serial.print(" | K: ");

  if (potassiumOK) {
    Serial.print(potassium);
  }
  else {
    Serial.print("ERR");
  }


  Serial.print(" | Manual: ");

  if (switchState == LOW) {
    Serial.print("OFF");
  }
  else {
    Serial.print("ON");
  }


  Serial.print(" | Pump: ");

  if (pumpState) {
    Serial.println("ON");
  }
  else {
    Serial.println("OFF");
  }


  // -------------------------------------------------
  // Short delay
  // -------------------------------------------------

  delay(10);
}