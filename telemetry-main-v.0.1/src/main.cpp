#include <Arduino.h>
#include <MAVLink.h>
#include <math.h>
#include <stdint.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>


// Mount MPU
Adafruit_MPU6050 mpu;
bool imuReady = false; // track if mounted and ESP can see

// Initialize elrs
HardwareSerial& elrsSerial = Serial2;
float gyroBiasRadS[3]{}; // initialize 3 empty floats to hold corrective gyro offsets

// definining the different sample varibles used
// structs holding variables that correspond to a part of the mavlink message
struct ImuSample {
    float accelerationMps2[3];  // X, Y, Z acceleration in m/s²
    float angularRateRadS[3];    // X, Y, Z angular rate in rad/s
    float temperatureC;
    uint32_t acquiredMs;
    bool valid;
};

struct BarometerSample {
    float pressureHpa;
    float temperatureC;
    uint32_t acquiredMs;
    bool valid;
};

struct EscSample {
    float voltageV;
    float currentA;
    float mechanicalRpm;
    uint32_t acquiredMs;
    bool valid;
};

struct AttitudeSample {
    float rollRad;
    float pitchRad;
    float angularRateRadS[3];  // Roll, pitch, and yaw rates
    uint32_t acquiredMs;
};

// initialize the variables
ImuSample latestIMU{};
BarometerSample latestBaro{}, newBaro{};
EscSample latestEsc{}, newEsc{};
AttitudeSample estimateAttitude(const ImuSample& sample);


// put function declarations here:
// Function headers for main.cpp.
// Sample types will hold the measurements, acquisition time, and validity.

bool readImu(ImuSample& sample);
bool readBarometer(BarometerSample& sample);
bool pollEsc(EscSample& sample);

bool measureGyroBias();

void calibrateAndConvertImu(ImuSample& sample);
void calibrateAndConvertBarometer(BarometerSample& sample);
void convertEscReadings(EscSample& sample);

void updateSamples(uint32_t nowMs);
void serviceTelemetry(uint32_t nowMs);

void encodeImu(const ImuSample& sample, mavlink_message_t& message);
void encodeBarometer(const BarometerSample& sample,
                     mavlink_message_t& message);
void encodeBattery(const EscSample& sample, mavlink_message_t& message);
void encodeAttitude(const AttitudeSample& sample,
                    mavlink_message_t& message);

void checkUartLoopback();

void sendMavlink(Stream& uart, const mavlink_message_t& message);

AttitudeSample estimateAttitude(const ImuSample& sample) {
    const float ax = sample.accelerationMps2[0];
    const float ay = sample.accelerationMps2[1];
    const float az = sample.accelerationMps2[2];

    AttitudeSample attitude{};
    attitude.rollRad = atan2f(-ay, az);
    attitude.pitchRad = atan2f(ax, hypotf(ay, az));

    attitude.angularRateRadS[0] = sample.angularRateRadS[0];
    attitude.angularRateRadS[1] = -sample.angularRateRadS[1];
    attitude.angularRateRadS[2] = -sample.angularRateRadS[2];
    attitude.acquiredMs = sample.acquiredMs;
    return attitude;
}

void setup() {
    
    // Initialize I2C and configure the IMU and barometer.
    Serial.begin(115200);
    Wire.begin(21, 22); // pins for the I2C
    imuReady = mpu.begin(0x68) || mpu.begin(0x69); // ids for the MPU -- checks 8'h68 an 69

    if (!imuReady || !measureGyroBias()) {
        Serial.println("MPU initialization or gyro calibration failed.");
        imuReady = false;
    return;
    }

    // Start the ESC input UART and the ELRS output UART.
    // Set RX and TX pins for ERLS communication between reciever and esp32
    elrsSerial.begin(460800, SERIAL_8N1, 16, 17);  

    Serial.println("========BOOTING=========");
    delay(1000);
}

void loop() {

    // currently only reading MPU6050 -- reads, checks, calibrates, updates
    // millis() gives time
    // * currently set at 50 Hz read and 5 Hz send
    updateSamples(millis());
    serviceTelemetry(millis());
    checkUartLoopback();
   

}

// ________& -> labels the passed variable as a reference so it will be 
// updated by the function without returning it
// In each of these functions -- the sample is local to the function and holds
// whatever is passed into it
bool readImu(ImuSample& sample){
    if (!imuReady) {
        Serial.println("IMU not initialized");
        return false;
    }

    // sensors_event_t -- struct from adafruit lib
    sensors_event_t accel{}, gyro{}, temp{}; // declare the variables that will hold measurements
                                            // each is a sensor_event_t
    mpu.getEvent(&accel, &gyro, &temp);  // Reads the MPU-6050 over I²C.

    // each line assigns a differnet variable in the ImuSample struct
    // assigns the sample variables with the reads stored into accel, gyro, temp
    sample.accelerationMps2[0] = accel.acceleration.x;
    sample.accelerationMps2[1] = accel.acceleration.y;
    sample.accelerationMps2[2] = accel.acceleration.z;

    sample.angularRateRadS[0] = gyro.gyro.x;
    sample.angularRateRadS[1] = gyro.gyro.y;
    sample.angularRateRadS[2] = gyro.gyro.z;

    sample.temperatureC = temp.temperature;
    sample.acquiredMs = millis(); // time marker
    sample.valid = true;
    return true;
}

// called in the setup procedure. Takes 100 samples for each axis to calculate offset.
// several possible failure points -- readImu returns false, which will cause offset to be false
// will not finish setup if false
bool measureGyroBias() {
    constexpr int sampleCount = 100;
    float total[3]{}; // declare variable total as fixed sized array of 3 floats

    for (int i = 0; i < sampleCount; ++i) {
        ImuSample reading{};
        if (!readImu(reading)) {
            return false;
        }

        for (int axis = 0; axis < 3; ++axis) {
            total[axis] += reading.angularRateRadS[axis];
        }

        delay(10);  // About one second of samples during setup().
    }

    for (int axis = 0; axis < 3; ++axis) {
        gyroBiasRadS[axis] = total[axis] / sampleCount; // take average of all samples
    }

    return true;
}

void calibrateAndConvertImu(ImuSample& sample) {
    for (int axis = 0; axis < 3; ++axis) {
        sample.angularRateRadS[axis] -= gyroBiasRadS[axis];
    }
}

void updateSamples(uint32_t nowMs){
    static uint32_t lastReadMs = 0;

    if (nowMs - lastReadMs < 20) {
        return;
    }
    lastReadMs = nowMs;

    ImuSample newIMU{};
    if (readImu(newIMU)) {
        calibrateAndConvertImu(newIMU); // subtract offset every measurement
        latestIMU = newIMU;
    }
}

void serviceTelemetry(uint32_t nowMs) {
    static uint32_t lastSendMs = 0;
    // send every 200 milliseconds
    if (nowMs - lastSendMs < 200) {
        return;
    }

    if (!latestIMU.valid || nowMs - latestIMU.acquiredMs > 100) {
        return;
    }

   mavlink_message_t message{};

    encodeImu(latestIMU, message);
    sendMavlink(elrsSerial, message);

    const AttitudeSample attitude = estimateAttitude(latestIMU);
    encodeAttitude(attitude, message);
    sendMavlink(elrsSerial, message);

    lastSendMs = nowMs;
}

void encodeImu(const ImuSample& sample, mavlink_message_t& message) {
    mavlink_highres_imu_t imu{}; // declare the mavlink imu object

    // each below sets a part of the mavlink imu
    imu.time_usec = static_cast<uint64_t>(sample.acquiredMs) * 1000;

    imu.xacc = sample.accelerationMps2[0];
    imu.yacc = sample.accelerationMps2[1];
    imu.zacc = sample.accelerationMps2[2];

    imu.xgyro = sample.angularRateRadS[0];
    imu.ygyro = sample.angularRateRadS[1];
    imu.zgyro = sample.angularRateRadS[2];

    imu.temperature = sample.temperatureC;
    imu.xmag = imu.ymag = imu.zmag = NAN;
    imu.abs_pressure = imu.diff_pressure = imu.pressure_alt = NAN;

    imu.fields_updated = 0x103F;  // All six axes plus temperature.
    imu.id = 0;                  // First IMU.

    // ** mavlink_msg_MESSAGE_encode(system_id, component_id, &message, &data);
    // id = 1, component id = 200, 
    mavlink_msg_highres_imu_encode(1, 200, &message, &imu);
    
}

void encodeAttitude(const AttitudeSample& sample,
                    mavlink_message_t& message) {
    mavlink_attitude_t attitude{};
    attitude.time_boot_ms = sample.acquiredMs;
    attitude.roll = sample.rollRad;
    attitude.pitch = sample.pitchRad;
    attitude.yaw = 0.0f;  // Placeholder for this bench test
    attitude.rollspeed = sample.angularRateRadS[0];
    attitude.pitchspeed = sample.angularRateRadS[1];
    attitude.yawspeed = sample.angularRateRadS[2];

    mavlink_msg_attitude_encode(1, MAV_COMP_ID_AUTOPILOT1,
                                &message, &attitude);
}

void checkUartLoopback() {
    static mavlink_message_t received{};
    static mavlink_status_t status{};

    while (elrsSerial.available() > 0) {
        const uint8_t byte = static_cast<uint8_t>(elrsSerial.read());

        if (mavlink_parse_char(MAVLINK_COMM_1, byte, &received, &status) &&
            received.msgid == MAVLINK_MSG_ID_HIGHRES_IMU) {
            mavlink_highres_imu_t imu{};
            mavlink_msg_highres_imu_decode(&received, &imu);

            Serial.printf(
                "UART RX accel=%+.2f %+.2f %+.2f  gyro=%+.3f %+.3f %+.3f\n",
                imu.xacc, imu.yacc, imu.zacc,
                imu.xgyro, imu.ygyro, imu.zgyro);
        }
    }
}

void sendMavlink(Stream& uart, const mavlink_message_t& message) {
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
    uart.write(buffer, length);
}