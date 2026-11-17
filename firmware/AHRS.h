#pragma once

// SENSOR CALIBRATION
/*****************************************************************/
// How to calibrate? Read the tutorial at http://dev.qu.tu-berlin.de/projects/sf-razor-9dof-ahrs
// Put MIN/MAX and OFFSET readings for your board here!
// Accelerometer
// "accel x,y,z (min/max) = X_MIN/X_MAX  Y_MIN/Y_MAX  Z_MIN/Z_MAX"
// -259.91/269.59  -278.09/256.12  -388.37/157.56
#define ACCEL_X_MIN ((float)-17312.0)
#define ACCEL_X_MAX ((float)17184.00)
#define ACCEL_Y_MIN ((float)-16948.00)
#define ACCEL_Y_MAX ((float)17196.00)
#define ACCEL_Z_MIN ((float)-17856.00)
#define ACCEL_Z_MAX ((float)18224.00)
// #define DEBUG_DRIFT_CORRECTION

// Magnetometer (standard calibration)
// "magn x,y,z (min/max) = X_MIN/X_MAX  Y_MIN/Y_MAX  Z_MIN/Z_MAX"
// -682.27/263.36  -635.00/430.45  -533.18/493.36
#define MAGN_X_MIN ((float)-1240.00)
#define MAGN_X_MAX ((float)1571.00)
#define MAGN_Y_MIN ((float)-1135.00)
#define MAGN_Y_MAX ((float)1436.00)
#define MAGN_Z_MIN ((float)-1260.00)
#define MAGN_Z_MAX ((float)1293.00)

// Magnetometer (extended calibration)
// Uncommend to use extended magnetometer calibration (compensates hard & soft iron errors)
// #define CALIBRATION__MAGN_USE_EXTENDED
// const float magn_ellipsoid_center[3] = {0, 0, 0};
// const float magn_ellipsoid_transform[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};

// Gyroscope
// "gyro x,y,z (current/average) = .../OFFSET_X  .../OFFSET_Y  .../OFFSET_Z
// 17.07/16.51  100.62/99.85  -26.05/-25.94
#define GYRO_AVERAGE_OFFSET_X ((float)-212.60)
#define GYRO_AVERAGE_OFFSET_Y ((float)220.43)
#define GYRO_AVERAGE_OFFSET_Z ((float)-6.61)

// Sensor calibration scale and offset values
#define ACCEL_X_OFFSET ((ACCEL_X_MIN + ACCEL_X_MAX) / 2.0f)
#define ACCEL_Y_OFFSET ((ACCEL_Y_MIN + ACCEL_Y_MAX) / 2.0f)
#define ACCEL_Z_OFFSET ((ACCEL_Z_MIN + ACCEL_Z_MAX) / 2.0f)
#define ACCEL_X_SCALE (GRAVITY / (ACCEL_X_MAX - ACCEL_X_OFFSET))
#define ACCEL_Y_SCALE (GRAVITY / (ACCEL_Y_MAX - ACCEL_Y_OFFSET))
#define ACCEL_Z_SCALE (GRAVITY / (ACCEL_Z_MAX - ACCEL_Z_OFFSET))
#define MAGN_X_OFFSET ((MAGN_X_MIN + MAGN_X_MAX) / 2.0f)
#define MAGN_Y_OFFSET ((MAGN_Y_MIN + MAGN_Y_MAX) / 2.0f)
#define MAGN_Z_OFFSET ((MAGN_Z_MIN + MAGN_Z_MAX) / 2.0f)
#define MAGN_X_SCALE (100.0f / (MAGN_X_MAX - MAGN_X_OFFSET))
#define MAGN_Y_SCALE (100.0f / (MAGN_Y_MAX - MAGN_Y_OFFSET))
#define MAGN_Z_SCALE (100.0f / (MAGN_Z_MAX - MAGN_Z_OFFSET))
// Gain for gyroscope (MPU6050)
#define GYRO_GAIN 0.007634                         // Same gain on all axes(LSB_250)
#define GYRO_SCALED_RAD(x) (x * TO_RAD(GYRO_GAIN)) // Calculate the scaled gyro readings in radians per second
// DCM parameters
#define Kp_ROLLPITCH 0.0002f
#define Ki_ROLLPITCH 0.000000005f
#define Kp_YAW 2.0f
#define Ki_YAW 0.00000005f
// Stuff
#define GRAVITY 16384.0f              // "1G reference" used for DCM filter and accelerometer calibration(LSB_2G)
#define TO_RAD(x) (x * 0.01745329252) // *pi/180
#define TO_DEG(x) (x * 57.2957795131) // *180/pi

extern float yaw;
extern float pitch;
extern float roll;
extern float accel[3];
extern float gyro[3];
extern float magnetom[3];
extern float accel_min[3];
extern float accel_max[3];
extern float magnetom_min[3];
extern float magnetom_max[3];
extern float gyro_average[3];
extern int gyro_num_samples;
extern unsigned long timestamp;
extern unsigned long timestamp_old;
extern float G_Dt;

#ifdef __cplusplus
extern "C"
{
#endif
    void AHRS_init();
    void AHRS_run();
    // void __attribute__((weak)) read_sensors();
#ifdef __cplusplus
}
#endif
