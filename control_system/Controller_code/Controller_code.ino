
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "Encoder.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// USER SETTINGS

// MOTOR UART
const int MOTOR_RX = D0;
const int MOTOR_TX = D1;
const uint32_t MOTOR_BAUD = 921600;

const uint8_t GET_VALUES = 0x04;
const uint8_t SET_DUTY = 0x05;

const float MAX_DUTY = 0.10f;
const int STOP_REPEATS = 3;

// PID CONTROLLER
const uint32_t PERIOD_US = 14700UL;
const float Ts = PERIOD_US / 1000000.0f;

const float Kp = 42.5754f;
const float Ki = 50.9815f;
const float Kd = 1.5387f;
const float N = 100.0f;

const float V_IN = 24.0f;
const float MAX_OUTPUT_VOLTAGE = V_IN * MAX_DUTY;

// ELBOW LIMITS (radians)
const float MIN_ELBOW_ANGLE = 0.0f;
const float MAX_ELBOW_ANGLE = 2.44346f;

// MOTOR SAFETY
const float MAX_MOTOR_CURRENT_A = 3.0f;

const unsigned long MOTOR_FEEDBACK_PERIOD_MS = 20;
const unsigned long MOTOR_FEEDBACK_TIMEOUT_MS = 100;

const unsigned long REFERENCE_TIMEOUT_MS = 250;

const unsigned long FEEDBACK_IDLE_MS = 100;

// EMERGENCY STOP
const int ESTOP_PIN = 2;
const int ESTOP_ACTIVE_LEVEL = HIGH;

// BLE UUIDs
#define SERVICE_UUID \
"12345678-1234-1234-1234-1234567890AB"

#define REFERENCE_UUID \
"12345678-1234-1234-1234-1234567890AC"

#define FEEDBACK_UUID \
"12345678-1234-1234-1234-1234567890AD"

#define PAUSE_UUID \
"12345678-1234-1234-1234-1234567890AE"

const float PI_F = 3.14159265f;

// GLOBAL VARIABLES
// BLE
BLEServer *BLE_Server = NULL;

BLECharacteristic *BLE_Reference_Characteristic = NULL;
BLECharacteristic *BLE_Feedback_Characteristic = NULL;
BLECharacteristic *BLE_Pause_Characteristic = NULL;

volatile bool BLE_Connected = false;

portMUX_TYPE ReferenceMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE PauseMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool Has_Reference = false;

unsigned long Last_Reference_Time = 0;

float Reference_Angle = 0.0f;

volatile uint32_t ValidReferenceCount = 0;
volatile uint32_t InvalidReferenceCount = 0;

// PAUSE CONTROL
volatile bool PauseCommandPending = false;
volatile bool RequestedPauseState = false;

bool UserPaused = false;

// CONTROLLER
bool ControllerRunning = false;
bool FaultLatched = false;

volatile bool EmergencyStopTriggered = false;

float Encoder_Angle = 0.0f;
float Previous_Encoder_Angle = 0.0f;

float Error = 0.0f;

float P = 0.0f;
float I = 0.0f;
float D = 0.0f;

float Integral = 0.0f;
float FilterState = 0.0f;

float PID_Voltage = 0.0f;
float Limited_Voltage = 0.0f;

float Raw_Duty = 0.0f;
float Motor_Duty = 0.0f;

float Elbow_Velocity = 0.0f;

uint32_t NextControlTimeUs = 0;
uint32_t ControlCount = 0;

unsigned long LastLogTime = 0;
unsigned long LastBLEFeedbackTime = 0;
unsigned long LastMotorRequestTime = 0;

float ElapsedTime = 0.0f;

// ENCODER UNWRAPPING
float Encoder_Last_Raw = 0.0f;
float Encoder_Unwrapped = 0.0f;

bool Encoder_Initialized = false;

// MOTOR FEEDBACK
uint8_t rxBuffer[128];
size_t rxCount = 0;

bool Motor_Feedback_Seen = false;

unsigned long LastMotorFeedbackTime = 0;

float Motor_Current_A = 0.0f;
float Input_Current_A = 0.0f;

float Motor_Temperature = 0.0f;
float FET_Temperature = 0.0f;

float Motor_Feedback_Duty = 0.0f;
float Motor_Input_Voltage = 0.0f;

int32_t Motor_ERPM = 0;

uint8_t Motor_Fault = 0;

// MOTOR UART COMMUNICATION

uint16_t crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= (uint16_t)data[i] << 8;

        for (int bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x8000)
                ? (crc << 1) ^ 0x1021
                : (crc << 1);
        }
    }

    return crc;
}

void sendPacket(const uint8_t *payload, uint8_t length)
{
    uint16_t crc = crc16(payload, length);

    Serial1.write((uint8_t)0x02);
    Serial1.write(length);
    Serial1.write(payload, length);
    Serial1.write((uint8_t)(crc >> 8));
    Serial1.write((uint8_t)(crc & 0xFF));
    Serial1.write((uint8_t)0x03);
}

void sendInt32Cmd(uint8_t cmd, int32_t value)
{
    uint32_t raw = (uint32_t)value;

    uint8_t payload[5] =
    {
        cmd,
        (uint8_t)(raw >> 24),
        (uint8_t)(raw >> 16),
        (uint8_t)(raw >> 8),
        (uint8_t)raw
    };

    sendPacket(payload, sizeof(payload));
}

void Request_Motor_Feedback()
{
    uint8_t payload[] = {GET_VALUES};

    sendPacket(payload, sizeof(payload));
}

void Set_Motor_Duty(float duty)
{
    duty = constrain(duty, -MAX_DUTY, MAX_DUTY);

    sendInt32Cmd(
        SET_DUTY,
        (int32_t)(duty * 100000.0f)
    );
}

void Stop_Motor()
{
    Motor_Duty = 0.0f;

    for (int i = 0; i < STOP_REPEATS; i++)
    {
        Set_Motor_Duty(0.0f);
        delay(5);
    }
}

int16_t rdI16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

int32_t rdI32(const uint8_t *p)
{
    return (int32_t)(
        ((uint32_t)p[0] << 24) |
        ((uint32_t)p[1] << 16) |
        ((uint32_t)p[2] << 8) |
        (uint32_t)p[3]
    );
}

void Decode_Motor_Feedback(const uint8_t *p, uint8_t len)
{
    if (len < 54)
    {
        return;
    }

    FET_Temperature = rdI16(p + 1) / 10.0f;
    Motor_Temperature = rdI16(p + 3) / 10.0f;

    Motor_Current_A = rdI32(p + 5) / 100.0f;
    Input_Current_A = rdI32(p + 9) / 100.0f;

    Motor_Feedback_Duty = rdI16(p + 21) / 1000.0f;
    Motor_ERPM = rdI32(p + 23);

    Motor_Input_Voltage = rdI16(p + 27) / 10.0f;

    Motor_Fault = p[53];

    if (!isfinite(Motor_Current_A) ||
        !isfinite(Input_Current_A))
    {
        return;
    }

    Motor_Feedback_Seen = true;
    LastMotorFeedbackTime = millis();
}

void readMotorResponse()
{
    while (Serial1.available() > 0)
    {
        uint8_t incoming = Serial1.read();

        if (rxCount == 0 && incoming != 0x02)
        {
            continue;
        }

        if (rxCount >= sizeof(rxBuffer))
        {
            rxCount = 0;
            continue;
        }

        rxBuffer[rxCount++] = incoming;

        if (rxCount < 2)
        {
            continue;
        }

        size_t frameLength = (size_t)rxBuffer[1] + 5;

        if (frameLength > sizeof(rxBuffer))
        {
            rxCount = 0;
            continue;
        }

        if (rxCount == frameLength)
        {
            uint8_t payloadLength = rxBuffer[1];

            uint16_t receivedCRC =
                ((uint16_t)rxBuffer[2 + payloadLength] << 8) |
                rxBuffer[3 + payloadLength];

            uint16_t calculatedCRC =
                crc16(&rxBuffer[2], payloadLength);

            bool valid =
                rxBuffer[frameLength - 1] == 0x03 &&
                receivedCRC == calculatedCRC;

            if (valid && payloadLength >= 1)
            {
                if (rxBuffer[2] == GET_VALUES)
                {
                    Decode_Motor_Feedback(
                        &rxBuffer[2],
                        payloadLength
                    );
                }
            }

            rxCount = 0;
        }
    }
}

bool Motor_Feedback_Fresh()
{
    return Motor_Feedback_Seen &&
           millis() - LastMotorFeedbackTime <=
           MOTOR_FEEDBACK_TIMEOUT_MS;
}

// ENCODER

float Read_Encoder()
{
    float rawAngle = (float)getSensorAngle();

    if (!isfinite(rawAngle))
    {
        return rawAngle;
    }

    if (!Encoder_Initialized)
    {
        Encoder_Last_Raw = rawAngle;
        Encoder_Unwrapped = rawAngle;

        Encoder_Initialized = true;

        return Encoder_Unwrapped;
    }

    float deltaAngle = rawAngle - Encoder_Last_Raw;

    deltaAngle = atan2f(
        sinf(deltaAngle),
        cosf(deltaAngle)
    );

    Encoder_Unwrapped += deltaAngle;

    Encoder_Last_Raw = rawAngle;

    return Encoder_Unwrapped;
}

// BLE REFERENCE COMMUNICATION

class ReferenceCallbacks : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *pCharacteristic)
    {
        std::string received = pCharacteristic->getValue();

        if (received.empty())
        {
            return;
        }

        const char *input = received.c_str();

        char *endPtr;

        float newReference = strtof(input, &endPtr);

        while (*endPtr == ' ' ||
               *endPtr == '\n' ||
               *endPtr == '\r')
        {
            endPtr++;
        }

        if (endPtr == input ||
            *endPtr != '\0' ||
            !isfinite(newReference))
        {
            InvalidReferenceCount++;
            return;
        }

        if (newReference < MIN_ELBOW_ANGLE ||
            newReference > MAX_ELBOW_ANGLE)
        {
            InvalidReferenceCount++;
            return;
        }

        portENTER_CRITICAL(&ReferenceMux);

        Reference_Angle = newReference;
        Last_Reference_Time = millis();
        Has_Reference = true;
        ValidReferenceCount++;

        portEXIT_CRITICAL(&ReferenceMux);
    }
};

class PauseCallbacks : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *pCharacteristic)
    {
        std::string received = pCharacteristic->getValue();

        if (received.empty())
        {
            return;
        }

        char command = received[0];

        if (command != '0' && command != '1')
        {
            Serial.println("Invalid pause command.");
            return;
        }

        portENTER_CRITICAL(&PauseMux);

        RequestedPauseState = (command == '1');
        PauseCommandPending = true;

        portEXIT_CRITICAL(&PauseMux);
    }
};

class ServerCallbacks : public BLEServerCallbacks
{
    void onConnect(BLEServer *pServer)
    {
        BLE_Connected = true;

        Serial.println("App connected via BLE.");
    }

    void onDisconnect(BLEServer *pServer)
    {
        BLE_Connected = false;

        Serial.println("App disconnected from BLE.");

        BLEDevice::startAdvertising();
    }
};

void Initialize_BLE()
{
    BLEDevice::init("Exoskeleton_ESP32");

    BLE_Server = BLEDevice::createServer();

    BLE_Server->setCallbacks(new ServerCallbacks());

    BLEService *service =
        BLE_Server->createService(SERVICE_UUID);

    BLE_Reference_Characteristic =
        service->createCharacteristic(
            REFERENCE_UUID,
            BLECharacteristic::PROPERTY_WRITE |
            BLECharacteristic::PROPERTY_WRITE_NR
        );

    BLE_Reference_Characteristic->setCallbacks(
        new ReferenceCallbacks()
    );

    BLE_Feedback_Characteristic =
        service->createCharacteristic(
            FEEDBACK_UUID,
            BLECharacteristic::PROPERTY_NOTIFY
        );

    BLE_Feedback_Characteristic->addDescriptor(
        new BLE2902()
    );

    BLE_Pause_Characteristic =
        service->createCharacteristic(
            PAUSE_UUID,
            BLECharacteristic::PROPERTY_WRITE |
            BLECharacteristic::PROPERTY_WRITE_NR
        );

    BLE_Pause_Characteristic->setCallbacks(
        new PauseCallbacks()
    );

    service->start();

    BLEAdvertising *advertising =
        BLEDevice::getAdvertising();

    advertising->addServiceUUID(SERVICE_UUID);
    advertising->setScanResponse(true);

    BLEDevice::startAdvertising();

    Serial.println("BLE initialized.");
    Serial.println("Device: Exoskeleton_ESP32");
}

bool Get_Reference_Status(
    float &reference,
    unsigned long &lastTime
)
{
    bool hasReference;

    portENTER_CRITICAL(&ReferenceMux);

    reference = Reference_Angle;
    lastTime = Last_Reference_Time;
    hasReference = Has_Reference;

    portEXIT_CRITICAL(&ReferenceMux);

    return hasReference;
}

void Clear_Reference()
{
    portENTER_CRITICAL(&ReferenceMux);

    Has_Reference = false;

    portEXIT_CRITICAL(&ReferenceMux);
}

void Send_Encoder_Feedback(float angle)
{
    if (!BLE_Connected ||
        BLE_Feedback_Characteristic == NULL)
    {
        return;
    }

    BLE_Feedback_Characteristic->setValue(
        (uint8_t *)&angle,
        sizeof(angle)
    );

    BLE_Feedback_Characteristic->notify();
}

// PID CONTROLLER

void Reset_PID()
{
    Error = 0.0f;

    P = 0.0f;
    I = 0.0f;
    D = 0.0f;

    Integral = 0.0f;
    FilterState = 0.0f;

    PID_Voltage = 0.0f;
    Limited_Voltage = 0.0f;

    Raw_Duty = 0.0f;
    Motor_Duty = 0.0f;

    Elbow_Velocity = 0.0f;

    ControlCount = 0;
    ElapsedTime = 0.0f;
}

void CLStep()
{
    Elbow_Velocity =
        (Encoder_Angle - Previous_Encoder_Angle)
        / Ts * 180.0f / PI_F;

    Error = Reference_Angle - Encoder_Angle;

    P = Kp * Error;

    D = (Kd * Error - FilterState) *
        (N / (1.0f + N * Ts));

    FilterState += Ts * D;

    float candidateIntegral =
        Integral + Ki * Error * Ts;

    PID_Voltage = P + candidateIntegral + D;

    Limited_Voltage = constrain(
        PID_Voltage,
        -MAX_OUTPUT_VOLTAGE,
        MAX_OUTPUT_VOLTAGE
    );

    bool saturatingHigh =
        (PID_Voltage > MAX_OUTPUT_VOLTAGE) &&
        (Error > 0.0f);

    bool saturatingLow =
        (PID_Voltage < -MAX_OUTPUT_VOLTAGE) &&
        (Error < 0.0f);

    if (!saturatingHigh && !saturatingLow)
    {
        Integral = candidateIntegral;
    }

    I = Integral;

    Raw_Duty = Limited_Voltage / V_IN;

    Motor_Duty = constrain(
        Raw_Duty,
        -MAX_DUTY,
        MAX_DUTY
    );

    Previous_Encoder_Angle = Encoder_Angle;

    ControlCount++;
}

// CONTROLLER MANAGEMENT

void Stop_Controller()
{
    ControllerRunning = false;

    Stop_Motor();

    Reset_PID();

    Serial.println("Controller stopped.");
}

void Controller_Fault(const char *message)
{
    Serial.println();
    Serial.print("FAULT: ");
    Serial.println(message);

    FaultLatched = true;

    ControllerRunning = false;

    Stop_Motor();

    Reset_PID();
}

void Apply_Pause_Command()
{
    bool commandPending;
    bool requestedPause;

    portENTER_CRITICAL(&PauseMux);

    commandPending = PauseCommandPending;
    requestedPause = RequestedPauseState;

    PauseCommandPending = false;

    portEXIT_CRITICAL(&PauseMux);

    if (!commandPending)
    {
        return;
    }

    if (requestedPause)
    {
        if (!UserPaused)
        {
            UserPaused = true;

            ControllerRunning = false;

            Stop_Motor();

            Reset_PID();

            Clear_Reference();

            Serial.println();
            Serial.println("Trajectory paused by user.");
            Serial.println("Motor stopped. Waiting for resume.");
        }
    }
    else
    {
        if (UserPaused)
        {
            UserPaused = false;

            ControllerRunning = false;

            Stop_Motor();

            Reset_PID();

            Clear_Reference();

            Serial.println();
            Serial.println("Trajectory resumed by user.");
            Serial.println("Waiting for fresh reference.");
        }
    }
}

void Start_Controller()
{
    if (FaultLatched)
    {
        Serial.println("Cannot start: fault is latched.");
        return;
    }

    if (UserPaused)
    {
        return;
    }

    if (EmergencyStopTriggered ||
        digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_LEVEL)
    {
        Serial.println("Cannot start: emergency stop active.");
        return;
    }

    if (!BLE_Connected)
    {
        Serial.println("Cannot start: BLE disconnected.");
        return;
    }

    if (!Motor_Feedback_Fresh())
    {
        Serial.println("Cannot start: motor feedback unavailable.");
        return;
    }

    float reference;
    unsigned long lastTime;

    if (!Get_Reference_Status(reference, lastTime) ||
        millis() - lastTime > REFERENCE_TIMEOUT_MS)
    {
        Serial.println("Cannot start: no fresh reference.");
        return;
    }

    Encoder_Angle = Read_Encoder();

    if (!isfinite(Encoder_Angle))
    {
        Serial.println("Invalid encoder reading.");
        return;
    }

    if (Encoder_Angle < MIN_ELBOW_ANGLE ||
        Encoder_Angle > MAX_ELBOW_ANGLE)
    {
        Serial.println("Initial elbow position outside limits.");
        return;
    }

    Reset_PID();

    Previous_Encoder_Angle = Encoder_Angle;

    NextControlTimeUs = micros() + PERIOD_US;

    LastLogTime = millis();

    ControllerRunning = true;

    Serial.println();
    Serial.println("Trajectory controller started.");

    Serial.println(
        "Time,Reference,Angle,Error,P,I,D,PID_Voltage,"
        "Limited_Voltage,Duty,Motor_Current_A,Input_Current_A"
    );
}

void Check_Motor_Safety()
{
    if (!ControllerRunning)
    {
        return;
    }

    if (!Motor_Feedback_Fresh())
    {
        Controller_Fault("MOTOR FEEDBACK LOST");
        return;
    }

    if (fabsf(Motor_Current_A) >= MAX_MOTOR_CURRENT_A)
    {
        Controller_Fault("MOTOR OVERCURRENT");
        return;
    }

    if (Motor_Fault != 0)
    {
        Controller_Fault("MOTOR CONTROLLER FAULT");
        return;
    }
}

// EMERGENCY STOP

void IRAM_ATTR Emergency_Stop_ISR()
{
    EmergencyStopTriggered = true;
}

// SERIAL COMMANDS

void Process_Serial()
{
    while (Serial.available() > 0)
    {
        String command = Serial.readStringUntil('\n');

        command.trim();
        command.toUpperCase();

        if (command == "STOP")
        {
            UserPaused = true;

            Stop_Controller();

            Clear_Reference();

            Serial.println("Controller manually paused.");
        }
        else if (command == "STATUS")
        {
            float statusReference;
            unsigned long statusReferenceTime;
            bool statusHasReference = Get_Reference_Status(
                statusReference,
                statusReferenceTime
            );

            Serial.println();
            Serial.println("CONTROLLER STATUS");

            Serial.print("Running: ");
            Serial.println(ControllerRunning);

            Serial.print("User paused: ");
            Serial.println(UserPaused);

            Serial.print("Fault latched: ");
            Serial.println(FaultLatched);

            Serial.print("BLE connected: ");
            Serial.println(BLE_Connected);

            Serial.print("Motor feedback fresh: ");
            Serial.println(Motor_Feedback_Fresh());

            Serial.print("Reference received: ");
            Serial.println(statusHasReference);

            Serial.print("Reference (deg): ");
            Serial.println(statusReference * 180.0f / PI_F);

            Serial.print("Reference age (ms): ");
            Serial.println(
                statusHasReference
                    ? millis() - statusReferenceTime
                    : 0
            );

            Serial.print("Valid reference count: ");
            Serial.println(ValidReferenceCount);

            Serial.print("Invalid reference count: ");
            Serial.println(InvalidReferenceCount);

            Serial.print("Encoder (deg): ");
            Serial.println(Encoder_Angle * 180.0f / PI_F);

            Serial.print("Motor current (A): ");
            Serial.println(Motor_Current_A);

            Serial.print("Motor fault: ");
            Serial.println(Motor_Fault);

            Serial.print("Duty: ");
            Serial.println(Motor_Duty);
        }
        else if (command == "RESET")
        {
            if (ControllerRunning)
            {
                Serial.println("Stop controller before reset.");
            }
            else if (digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_LEVEL)
            {
                Serial.println("Release emergency stop first.");
            }
            else
            {
                EmergencyStopTriggered = false;
                FaultLatched = false;

                UserPaused = false;

                Clear_Reference();

                Reset_PID();

                Serial.println("Software fault reset.");
                Serial.println("Waiting for a fresh reference.");
            }
        }
        else if (command == "RESUME")
        {
            if (FaultLatched)
            {
                Serial.println("Cannot resume: reset fault first.");
            }
            else
            {
                UserPaused = false;

                Clear_Reference();

                Reset_PID();

                Serial.println("Resume requested.");
                Serial.println("Waiting for a fresh reference.");
            }
        }
        else if (command == "HELP")
        {
            Serial.println("STOP   - Pause and stop controller");
            Serial.println("RESUME - Resume after manual pause");
            Serial.println("STATUS - Print controller status");
            Serial.println("RESET  - Clear software fault");
            Serial.println("HELP   - Display commands");
        }
    }
}

// DATA LOGGING

void Log_Controller_Data()
{
    if (millis() - LastLogTime < 50)
    {
        return;
    }

    LastLogTime = millis();

    Serial.print(ElapsedTime, 3);
    Serial.print(",");

    Serial.print(Reference_Angle * 180.0f / PI_F, 3);
    Serial.print(",");

    Serial.print(Encoder_Angle * 180.0f / PI_F, 3);
    Serial.print(",");

    Serial.print(Error * 180.0f / PI_F, 3);
    Serial.print(",");

    Serial.print(P, 5);
    Serial.print(",");

    Serial.print(I, 5);
    Serial.print(",");

    Serial.print(D, 5);
    Serial.print(",");

    Serial.print(PID_Voltage, 5);
    Serial.print(",");

    Serial.print(Limited_Voltage, 5);
    Serial.print(",");

    Serial.print(Motor_Duty, 5);
    Serial.print(",");

    Serial.print(Motor_Current_A, 3);
    Serial.print(",");

    Serial.println(Input_Current_A, 3);
}

// SETUP

void setup()
{
    Serial.begin(115200);

    Serial1.begin(
        MOTOR_BAUD,
        SERIAL_8N1,
        MOTOR_RX,
        MOTOR_TX
    );

    delay(1000);

    Serial.println();
    Serial.println("ELBOW TRAJECTORY CONTROLLER");

    pinMode(ESTOP_PIN, INPUT_PULLDOWN);

    attachInterrupt(
        digitalPinToInterrupt(ESTOP_PIN),
        Emergency_Stop_ISR,
        RISING
    );

    Wire.begin();

    initializeEncoder();

    delay(100);

    Encoder_Angle = Read_Encoder();

    if (!isfinite(Encoder_Angle))
    {
        Serial.println("Encoder initialization failed!");

        while (true)
        {
            delay(1000);
        }
    }

    Serial.print("Initial encoder angle (deg): ");
    Serial.println(Encoder_Angle * 180.0f / PI_F, 3);

    Stop_Motor();

    Initialize_BLE();

    LastMotorRequestTime = millis();

    Request_Motor_Feedback();

    Serial.println();
    Serial.println("Waiting for app connection and reference trajectory.");

    Serial.print("Sampling period: ");
    Serial.print(Ts * 1000.0f, 2);
    Serial.println(" ms");

    Serial.print("Sampling frequency: ");
    Serial.print(1.0f / Ts, 2);
    Serial.println(" Hz");

    Serial.println("BLE feedback frequency: 50 Hz");

    Serial.println("Commands: STOP, RESUME, STATUS, RESET, HELP");
}

// MAIN LOOP

void loop()
{
    unsigned long now = millis();

    // READ MOTOR FEEDBACK

    readMotorResponse();

    unsigned long feedbackPeriod =
        ControllerRunning
        ? MOTOR_FEEDBACK_PERIOD_MS
        : FEEDBACK_IDLE_MS;

    if (now - LastMotorRequestTime >= feedbackPeriod)
    {
        Request_Motor_Feedback();

        LastMotorRequestTime = now;
    }

    // SERIAL COMMANDS

    Process_Serial();

    // APPLY APP PAUSE/RESUME COMMAND

    Apply_Pause_Command();

    // EMERGENCY STOP

    if (EmergencyStopTriggered ||
        digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_LEVEL)
    {
        if (ControllerRunning)
        {
            Controller_Fault("EMERGENCY STOP ACTIVATED");
        }
        else
        {
            Stop_Motor();
        }

        return;
    }

    // BLE DISCONNECTION

    if (ControllerRunning && !BLE_Connected)
    {
        Controller_Fault("BLE DISCONNECTED");
        Clear_Reference();
        return;
    }

    // SEND ACTUAL ENCODER ANGLE TO APP (50 Hz)

    if (BLE_Connected &&
        now - LastBLEFeedbackTime >= 20)
    {
        float measuredAngle = Read_Encoder();

        if (isfinite(measuredAngle))
        {
            Encoder_Angle = measuredAngle;

            Send_Encoder_Feedback(measuredAngle);
        }
        else if (ControllerRunning)
        {
            Controller_Fault("INVALID ENCODER READING");
            return;
        }

        LastBLEFeedbackTime = now;
    }

    // GET LATEST REFERENCE

    float reference;
    unsigned long lastReferenceTime;

    bool hasReference = Get_Reference_Status(
        reference,
        lastReferenceTime
    );

    unsigned long referenceCheckTime = millis();

    // PERIODIC STATUS OUTPUT

    static unsigned long LastStatusPrint = 0;

    if (now - LastStatusPrint >= 500)
    {
        LastStatusPrint = now;

//        Serial.print("BLE: ");
//        Serial.print(BLE_Connected);
//
//        Serial.print(" | Paused: ");
//        Serial.print(UserPaused);
//
//        Serial.print(" | Reference received: ");
//        Serial.print(hasReference);
//
//        Serial.print(" | Reference age: ");
//        Serial.print(
//            hasReference
//                ? referenceCheckTime - lastReferenceTime
//                : 0
//        );
//
//        Serial.print(" ms | Valid refs: ");
//        Serial.print(ValidReferenceCount);
//
//        Serial.print(" | Invalid refs: ");
//        Serial.print(InvalidReferenceCount);
//
//        Serial.print(" | Motor feedback fresh: ");
//        Serial.print(Motor_Feedback_Fresh());
//
//        Serial.print(" | Motor current: ");
//        Serial.print(Motor_Current_A);
//
//        Serial.print(" | Fault latched: ");
//        Serial.println(FaultLatched);
    }

    // DO NOT RUN WHILE USER HAS PAUSED

    if (UserPaused)
    {
        return;
    }

    // AUTOMATICALLY START TRAJECTORY CONTROL

    if (!ControllerRunning)
    {
        if (!FaultLatched &&
            BLE_Connected &&
            hasReference &&
            referenceCheckTime - lastReferenceTime <= REFERENCE_TIMEOUT_MS &&
            Motor_Feedback_Fresh())
        {
            Start_Controller();
        }

        if (!ControllerRunning)
        {
            return;
        }
    }

    // CHECK REFERENCE STREAM TIMEOUT

    if (!hasReference ||
        referenceCheckTime - lastReferenceTime > REFERENCE_TIMEOUT_MS)
    {
        Controller_Fault("REFERENCE STREAM LOST");

        Clear_Reference();

        return;
    }

    // CHECK MOTOR SAFETY

    Check_Motor_Safety();

    if (!ControllerRunning)
    {
        return;
    }

    // WAIT FOR FIXED CONTROL PERIOD

    uint32_t currentTimeUs = micros();

    if ((int32_t)(currentTimeUs - NextControlTimeUs) < 0)
    {
        return;
    }

    uint32_t lateness =
        currentTimeUs - NextControlTimeUs;

    if (lateness >= PERIOD_US)
    {
        Controller_Fault("CONTROL LOOP OVERRUN");
        return;
    }

    NextControlTimeUs += PERIOD_US;

    // UPDATE ENCODER

    Encoder_Angle = Read_Encoder();

    if (!isfinite(Encoder_Angle))
    {
        Controller_Fault("INVALID ENCODER READING");
        return;
    }

    // UPDATE REFERENCE

    Reference_Angle = reference;

    // RUN PID

    CLStep();

    // SEND MOTOR COMMAND

    Set_Motor_Duty(-Motor_Duty);

    // UPDATE ELAPSED TIME

    ElapsedTime = ControlCount * Ts;

    // LOG CONTROLLER DATA

    Log_Controller_Data();
}
