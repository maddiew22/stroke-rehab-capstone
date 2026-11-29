#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "Encoder.h"

// =====================================================
// MOTOR UART SETTINGS
// =====================================================

const int MOTOR_RX = D0;
const int MOTOR_TX = D1;
const uint32_t MOTOR_BAUD = 921600;

const uint8_t GET_VALUES = 0x04;
const uint8_t SET_DUTY = 0x05;

const float MAX_DUTY = 0.10f;
const int STOP_REPEATS = 3;

// =====================================================
// CONTROLLER SETTINGS
// =====================================================

const uint32_t PERIOD_US = 14700UL;
const float Ts = PERIOD_US / 1000000.0f;

const float Kp = 42.5754f;
const float Ki = 50.9815f;
const float Kd = 1.5387f;
const float N = 100.0f;

const float V_IN = 24.0f;
const float MAX_OUTPUT_VOLTAGE = V_IN * MAX_DUTY;

const float PI_F = 3.14159265f;

// Maximum permitted relative movement per command
const float MAX_RELATIVE_MOVE_DEG = 140.0f;

const float TEST_DURATION_SECONDS = 2.0f;

// =====================================================
// COMMUNICATION AND SAFETY SETTINGS
// =====================================================

const unsigned long FEEDBACK_IDLE_MS = 250;
const unsigned long FEEDBACK_RUN_MS = 100;
const unsigned long FEEDBACK_TIMEOUT_MS = 500;

const int ESTOP_PIN = 2;
const int ESTOP_ACTIVE_LEVEL = HIGH;

// =====================================================
// MOTOR FEEDBACK STATE
// =====================================================

uint8_t rxBuffer[128];
size_t rxCount = 0;

bool feedbackSeen = false;
unsigned long lastFeedbackTime = 0;
unsigned long lastRequestTime = 0;

float Motor_Current_A = 0.0f;
float Input_Current_A = 0.0f;
float Motor_Temperature = 0.0f;
float FET_Temperature = 0.0f;
float Motor_Feedback_Duty = 0.0f;
float Motor_Input_Voltage = 0.0f;

int32_t Motor_ERPM = 0;
uint8_t Motor_Fault = 0;

// =====================================================
// CONTROLLER STATE
// =====================================================

bool ControllerRunning = false;
bool FaultLatched = false;
volatile bool EmergencyStopTriggered = false;

float Reference_Angle = 0.0f;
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

unsigned long TestStartTime = 0;
unsigned long LastLogTime = 0;

float ElapsedTime = 0.0f;

// =====================================================
// ENCODER TRACKING STATE
// =====================================================

// Raw encoder readings are assumed to be in radians.
// Encoder_Unwrapped tracks the accumulated angle without
// discontinuities when the raw reading wraps around.

float Encoder_Last_Raw = 0.0f;
float Encoder_Unwrapped = 0.0f;
bool Encoder_Initialized = false;

// =====================================================
// SERIAL COMMAND BUFFER
// =====================================================

char CommandBuffer[64];
uint8_t CommandIndex = 0;

// =====================================================
// MOTOR UART FUNCTIONS
// =====================================================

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

void requestFeedback()
{
    uint8_t payload[] = {GET_VALUES};
    sendPacket(payload, sizeof(payload));
}

void setMotorDuty(float duty)
{
    duty = constrain(duty, -MAX_DUTY, MAX_DUTY);

    sendInt32Cmd(
        SET_DUTY,
        (int32_t)(duty * 100000.0f)
    );
}

void stopMotor()
{
    Motor_Duty = 0.0f;

    for (int i = 0; i < STOP_REPEATS; i++)
    {
        setMotorDuty(0.0f);
        delay(5);
    }
}

bool feedbackFresh()
{
    return feedbackSeen &&
           (millis() - lastFeedbackTime <= FEEDBACK_TIMEOUT_MS);
}

// =====================================================
// MOTOR FEEDBACK DECODING
// =====================================================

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

void decodeValues(const uint8_t *p, uint8_t len)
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
                    decodeValues(&rxBuffer[2], payloadLength);

                    feedbackSeen = true;
                    lastFeedbackTime = millis();
                }
            }

            rxCount = 0;
        }
    }
}

// =====================================================
// ENCODER
// =====================================================

float Read_Encoder()
{
    float rawAngle = (float)getSensorAngle();

    if (!isfinite(rawAngle))
    {
        return rawAngle;
    }

    // Initialize the unwrapped angle using the first reading.
    if (!Encoder_Initialized)
    {
        Encoder_Last_Raw = rawAngle;
        Encoder_Unwrapped = rawAngle;
        Encoder_Initialized = true;

        return Encoder_Unwrapped;
    }

    // Calculate the difference between consecutive readings.
    float deltaAngle = rawAngle - Encoder_Last_Raw;

    // Correct for wraparound at +/- PI.
    deltaAngle = atan2f(
        sinf(deltaAngle),
        cosf(deltaAngle)
    );

    // Accumulate the corrected difference.
    Encoder_Unwrapped += deltaAngle;

    Encoder_Last_Raw = rawAngle;

    return Encoder_Unwrapped;
}

void Print_Encoder_Reading()
{
    float rawAngle = (float)getSensorAngle();
    float currentAngle = Read_Encoder();

    Serial.println();
    Serial.println("ENCODER READING");
    Serial.println("----------------");

    Serial.print("Raw encoder angle: ");
    Serial.print(rawAngle, 5);
    Serial.println(" rad");

    Serial.print("Raw encoder angle: ");
    Serial.print(rawAngle * 180.0f / PI_F, 3);
    Serial.println(" deg");

    Serial.print("Unwrapped encoder angle: ");
    Serial.print(currentAngle, 5);
    Serial.println(" rad");

    Serial.print("Unwrapped encoder angle: ");
    Serial.print(currentAngle * 180.0f / PI_F, 3);
    Serial.println(" deg");

    Serial.println();
}

// =====================================================
// PID CONTROLLER
// =====================================================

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
        (PID_Voltage > MAX_OUTPUT_VOLTAGE) && (Error > 0.0f);

    bool saturatingLow =
        (PID_Voltage < -MAX_OUTPUT_VOLTAGE) && (Error < 0.0f);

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

// =====================================================
// CONTROLLER SAFETY AND MANAGEMENT
// =====================================================

void Stop_Controller()
{
    ControllerRunning = false;

    stopMotor();

    Serial.println("Controller stopped.");
}

void Controller_Fault(const char *message)
{
    Serial.println();
    Serial.print("FAULT: ");
    Serial.println(message);

    FaultLatched = true;
    ControllerRunning = false;

    stopMotor();
}

void Start_Controller()
{
    if (FaultLatched)
    {
        Serial.println("Cannot start: fault is latched.");
        return;
    }

    if (EmergencyStopTriggered ||
        digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_LEVEL)
    {
        Serial.println("Cannot start: emergency stop active.");
        return;
    }

    if (!feedbackFresh())
    {
        Serial.println("Cannot start: motor feedback is not fresh.");
        Serial.println("Wait for motor feedback and try again.");
        return;
    }

    Encoder_Angle = Read_Encoder();

    if (!isfinite(Encoder_Angle))
    {
        Serial.println("Cannot start: invalid encoder reading.");
        return;
    }

    Reset_PID();

    Previous_Encoder_Angle = Encoder_Angle;

    TestStartTime = millis();
    LastLogTime = millis();

    NextControlTimeUs = micros() + PERIOD_US;

    ControllerRunning = true;

    Serial.println();
    Serial.println("Controller started.");

    Serial.print("Reference: ");
    Serial.print(Reference_Angle * 180.0f / PI_F, 2);
    Serial.println(" degrees");

    Serial.print("Initial angle: ");
    Serial.print(Encoder_Angle * 180.0f / PI_F, 2);
    Serial.println(" degrees");

    Serial.println("Time,Reference,Angle,Error,P,I,D,PID_Voltage,Limited_Voltage,Duty,Motor_Current_A,Input_Current_A");
}

// =====================================================
// EMERGENCY STOP
// =====================================================

void IRAM_ATTR Emergency_Stop_ISR()
{
    EmergencyStopTriggered = true;
}

// =====================================================
// SERIAL COMMANDS
// =====================================================

void Print_Help()
{
    Serial.println();
    Serial.println("COMMANDS");
    Serial.println("--------");
    Serial.println("ANGLE 10  - Move 10 degrees from current position");
    Serial.println("ANGLE -10 - Move -10 degrees from current position");
    Serial.println("ENCODER   - Print current encoder reading");
    Serial.println("STOP      - Stop controller and motor");
    Serial.println("STATUS    - Print controller and motor status");
    Serial.println("RESET     - Clear software fault");
    Serial.println("HELP      - Display commands");
    Serial.println();
}

void Print_Status()
{
    Serial.println();
    Serial.println("CONTROLLER STATUS");
    Serial.println("-----------------");

    Serial.print("Controller running: ");
    Serial.println(ControllerRunning);

    Serial.print("Fault latched: ");
    Serial.println(FaultLatched);

    Serial.print("Feedback fresh: ");
    Serial.println(feedbackFresh());

    Serial.print("Encoder angle: ");
    Serial.println(Encoder_Angle * 180.0f / PI_F, 3);

    Serial.print("Reference angle: ");
    Serial.println(Reference_Angle * 180.0f / PI_F, 3);

    Serial.print("Error: ");
    Serial.println(Error * 180.0f / PI_F, 3);

    Serial.print("PID voltage: ");
    Serial.println(PID_Voltage, 4);

    Serial.print("Limited voltage: ");
    Serial.println(Limited_Voltage, 4);

    Serial.print("Motor duty: ");
    Serial.println(Motor_Duty, 5);

    Serial.print("Motor current: ");
    Serial.println(Motor_Current_A, 3);

    Serial.print("Motor ERPM: ");
    Serial.println(Motor_ERPM);

    Serial.print("Motor fault: ");
    Serial.println(Motor_Fault);

    Serial.println();
}

void Process_Command(char *command)
{
    for (int i = 0; command[i] != '\0'; i++)
    {
        command[i] = toupper((unsigned char)command[i]);
    }

    if (strcmp(command, "STOP") == 0)
    {
        Stop_Controller();
        return;
    }

    if (strcmp(command, "STATUS") == 0)
    {
        Encoder_Angle = Read_Encoder();
        Print_Status();
        return;
    }

    if (strcmp(command, "ENCODER") == 0)
    {
        Print_Encoder_Reading();
        return;
    }

    if (strcmp(command, "HELP") == 0)
    {
        Print_Help();
        return;
    }

    if (strcmp(command, "RESET") == 0)
    {
        if (ControllerRunning)
        {
            Serial.println("Stop controller before resetting.");
            return;
        }

        if (digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_LEVEL)
        {
            Serial.println("Release emergency stop first.");
            return;
        }

        EmergencyStopTriggered = false;
        FaultLatched = false;

        Serial.println("Software fault reset.");
        return;
    }

    if (strncmp(command, "ANGLE ", 6) == 0)
    {
        if (ControllerRunning)
        {
            Serial.println("Stop controller before changing target.");
            return;
        }

        char *endPtr;

        float angleDegrees = strtof(command + 6, &endPtr);

        while (*endPtr == ' ')
        {
            endPtr++;
        }

        if (endPtr == command + 6 ||
            *endPtr != '\0' ||
            !isfinite(angleDegrees) ||
            angleDegrees < -MAX_RELATIVE_MOVE_DEG ||
            angleDegrees > MAX_RELATIVE_MOVE_DEG)
        {
            Serial.println("Invalid movement. Enter a value from -140 to 140 degrees.");
            return;
        }

        // Read the current continuous encoder position.
        Encoder_Angle = Read_Encoder();

        if (!isfinite(Encoder_Angle))
        {
            Serial.println("Cannot set target: invalid encoder reading.");
            return;
        }

        // Calculate the target relative to the current position.
        Reference_Angle =
            Encoder_Angle + angleDegrees * PI_F / 180.0f;

        Serial.println();
        Serial.println("RELATIVE ANGLE COMMAND");
        Serial.println("----------------------");

        Serial.print("Current position: ");
        Serial.print(Encoder_Angle * 180.0f / PI_F, 3);
        Serial.println(" degrees");

        Serial.print("Requested movement: ");
        Serial.print(angleDegrees, 3);
        Serial.println(" degrees");

        Serial.print("Target position: ");
        Serial.print(Reference_Angle * 180.0f / PI_F, 3);
        Serial.println(" degrees");

        Start_Controller();
        return;
    }

    Serial.println("Unknown command. Type HELP.");
}

void Process_Serial()
{
    while (Serial.available() > 0)
    {
        char incoming = Serial.read();

        if (incoming == '\n' || incoming == '\r')
        {
            if (CommandIndex > 0)
            {
                CommandBuffer[CommandIndex] = '\0';

                Process_Command(CommandBuffer);

                CommandIndex = 0;
            }
        }
        else if (CommandIndex < sizeof(CommandBuffer) - 1)
        {
            CommandBuffer[CommandIndex++] = incoming;
        }
        else
        {
            CommandIndex = 0;
            Serial.println("Command too long.");
        }
    }
}

// =====================================================
// DATA LOGGING
// =====================================================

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

// =====================================================
// SETUP
// =====================================================

void setup()
{
    Serial.begin(115200);
    Serial1.begin(MOTOR_BAUD, SERIAL_8N1, MOTOR_RX, MOTOR_TX);

    delay(1000);

    Serial.println();
    Serial.println("ELBOW PID CONTROLLER");
    Serial.println("--------------------");

    pinMode(ESTOP_PIN, INPUT_PULLDOWN);

    attachInterrupt(
        digitalPinToInterrupt(ESTOP_PIN),
        Emergency_Stop_ISR,
        RISING
    );

    Wire.begin();
    initializeEncoder();

    delay(100);

    // First encoder read initializes the unwrapped angle tracker.
    Encoder_Angle = Read_Encoder();

    Serial.print("Initial encoder angle: ");
    Serial.println(Encoder_Angle * 180.0f / PI_F, 3);

    if (!isfinite(Encoder_Angle))
    {
        Serial.println("ERROR: Invalid encoder reading.");

        while (true)
        {
            delay(1000);
        }
    }

    stopMotor();

    requestFeedback();
    lastRequestTime = millis();

    Serial.println("Waiting for motor feedback...");
    Print_Help();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{
    unsigned long now = millis();

    readMotorResponse();

    unsigned long feedbackPeriod =
        ControllerRunning ? FEEDBACK_RUN_MS : FEEDBACK_IDLE_MS;

    if (now - lastRequestTime >= feedbackPeriod)
    {
        requestFeedback();
        lastRequestTime = now;
    }

    Process_Serial();

    if (EmergencyStopTriggered ||
        digitalRead(ESTOP_PIN) == ESTOP_ACTIVE_LEVEL)
    {
        if (ControllerRunning)
        {
            Controller_Fault("EMERGENCY STOP ACTIVATED");
        }

        return;
    }

    if (!ControllerRunning)
    {
        return;
    }

    if (!feedbackFresh())
    {
        Controller_Fault("MOTOR FEEDBACK LOST");
        return;
    }

    uint32_t currentTimeUs = micros();

    if ((int32_t)(currentTimeUs - NextControlTimeUs) < 0)
    {
        return;
    }

    uint32_t lateness = currentTimeUs - NextControlTimeUs;

    if (lateness >= PERIOD_US)
    {
        Controller_Fault("CONTROL LOOP OVERRUN");
        return;
    }

    NextControlTimeUs += PERIOD_US;

    Encoder_Angle = Read_Encoder();

    if (!isfinite(Encoder_Angle))
    {
        Controller_Fault("INVALID ENCODER READING");
        return;
    }

    CLStep();

    ElapsedTime = ControlCount * Ts;

    setMotorDuty(-Motor_Duty);

    Log_Controller_Data();

    if (ElapsedTime >= TEST_DURATION_SECONDS)
    {
        Serial.println();
        Serial.println("Step response test completed.");

        Stop_Controller();
    }
}
