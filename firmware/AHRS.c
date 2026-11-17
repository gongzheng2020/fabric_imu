#include "AHRS.h"
#include "math.h"
#include "stdlib.h"
#include "string.h"
#include "Arduino.h"

// Sensor variables
float accel[3]; // Actually stores the NEGATED acceleration (equals gravity, if board not moving).
float accel_min[3];
float accel_max[3];
float magnetom[3];
float magnetom_min[3];
float magnetom_max[3];
float magnetom_tmp[3];
float gyro[3];
float gyro_average[3];
int gyro_num_samples = 0;
// DCM variables
float MAG_Heading;
float Accel_Vector[3] = {0, 0, 0}; // Store the acceleration in a vector
float Gyro_Vector[3] = {0, 0, 0};  // Store the gyros turn rate in a vector
float Omega_Vector[3] = {0, 0, 0}; // Corrected Gyro_Vector data
float Omega_P[3] = {0, 0, 0};      // Omega Proportional correction
float Omega_I[3] = {0, 0, 0};      // Omega Integrator
float Omega[3] = {0, 0, 0};
float errorRollPitch[3] = {0, 0, 0};
float errorYaw[3] = {0, 0, 0};
float DCM_Matrix[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
float Update_Matrix[3][3] = {{0, 1, 2}, {3, 4, 5}, {6, 7, 8}};
float Temporary_Matrix[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
// DCM timing in the main loop
unsigned long timestamp;
unsigned long timestamp_old;
float G_Dt; // Integration time for DCM algorithm
// Euler angles
float yaw;
float pitch;
float roll;

void AHRS_init();
void AHRS_run();
void Compass_Heading();
void compensate_sensor_errors();
void Drift_correction(void);
void Euler_angles(void);
void init_rotation_matrix(float m[3][3], float yaw, float pitch, float roll);
void Matrix_Multiply(const float a[3][3], const float b[3][3], float out[3][3]);
void Matrix_update(void);
void Normalize(void);
void reset_sensor_fusion();
void Vector_Add(float out[3], const float v1[3], const float v2[3]);
void Vector_Cross_Product(float out[3], const float v1[3], const float v2[3]);
float Vector_Dot_Product(const float v1[3], const float v2[3]);
void Vector_Scale(float out[3], const float v[3], float scale);

void AHRS_init()
{
    // A fusion session can be stopped by BLE and started again later. Clear all
    // correction and matrix state so the next session starts from its first sample.
    MAG_Heading = 0;
    memset(Accel_Vector, 0, sizeof(Accel_Vector));
    memset(Gyro_Vector, 0, sizeof(Gyro_Vector));
    memset(Omega_Vector, 0, sizeof(Omega_Vector));
    memset(Omega_P, 0, sizeof(Omega_P));
    memset(Omega_I, 0, sizeof(Omega_I));
    memset(Omega, 0, sizeof(Omega));
    memset(errorRollPitch, 0, sizeof(errorRollPitch));
    memset(errorYaw, 0, sizeof(errorYaw));
    memset(DCM_Matrix, 0, sizeof(DCM_Matrix));
    memset(Update_Matrix, 0, sizeof(Update_Matrix));
    memset(Temporary_Matrix, 0, sizeof(Temporary_Matrix));
    DCM_Matrix[0][0] = 1.0f;
    DCM_Matrix[1][1] = 1.0f;
    DCM_Matrix[2][2] = 1.0f;
    yaw = 0;
    pitch = 0;
    roll = 0;
    timestamp = 0;
    timestamp_old = 0;
    G_Dt = 0;
    reset_sensor_fusion();
}

void AHRS_run()
{
    // Update sensor readings
    // read_sensors();
    // Apply sensor calibration
    compensate_sensor_errors();
    // Run DCM algorithm
    Compass_Heading(); // Calculate magnetic heading
    Matrix_update();
    Normalize();
    Drift_correction();
    Euler_angles();
}

// void __attribute__((weak)) read_sensors()
// {
//     // redef read func firistly
// }

// Read every sensor and record a time stamp
// Init DCM with unfiltered orientation
// TODO re-init global vars?
void reset_sensor_fusion()
{
    float temp1[3];
    float temp2[3];
    float xAxis[] = {1.0f, 0.0f, 0.0f};

    // read_sensors();

    // GET PITCH
    // Using y-z-plane-component/x-component of gravity vector
    pitch = -atan2(accel[0], sqrt(accel[1] * accel[1] + accel[2] * accel[2]));

    // GET ROLL
    // Compensate pitch of gravity vector
    Vector_Cross_Product(temp1, accel, xAxis);
    Vector_Cross_Product(temp2, xAxis, temp1);
    // Normally using x-z-plane-component/y-component of compensated gravity vector
    // roll = atan2(temp2[1], sqrt(temp2[0] * temp2[0] + temp2[2] * temp2[2]));
    // Since we compensated for pitch, x-z-plane-component equals z-component:
    roll = atan2(temp2[1], temp2[2]);

    // GET YAW
    Compass_Heading();
    yaw = MAG_Heading;

    // Init rotation matrix
    init_rotation_matrix(DCM_Matrix, yaw, pitch, roll);
}

// Apply calibration to raw sensor readings
void compensate_sensor_errors()
{
    // Compensate accelerometer error
    accel[0] = (accel[0] - ACCEL_X_OFFSET) * ACCEL_X_SCALE;
    accel[1] = (accel[1] - ACCEL_Y_OFFSET) * ACCEL_Y_SCALE;
    accel[2] = (accel[2] - ACCEL_Z_OFFSET) * ACCEL_Z_SCALE;

    // Compensate magnetometer error
#ifdef CALIBRATION__MAGN_USE_EXTENDED
    for (int i = 0; i < 3; i++)
        magnetom_tmp[i] = magnetom[i] - magn_ellipsoid_center[i];
    Matrix_Vector_Multiply(magn_ellipsoid_transform, magnetom_tmp, magnetom);
#else
    magnetom[0] = (magnetom[0] - MAGN_X_OFFSET) * MAGN_X_SCALE;
    magnetom[1] = (magnetom[1] - MAGN_Y_OFFSET) * MAGN_Y_SCALE;
    magnetom[2] = (magnetom[2] - MAGN_Z_OFFSET) * MAGN_Z_SCALE;
#endif

    // Compensate gyroscope error
    gyro[0] -= GYRO_AVERAGE_OFFSET_X;
    gyro[1] -= GYRO_AVERAGE_OFFSET_Y;
    gyro[2] -= GYRO_AVERAGE_OFFSET_Z;
}

void Compass_Heading()
{
    float mag_x;
    float mag_y;
    float cos_roll;
    float sin_roll;
    float cos_pitch;
    float sin_pitch;

    cos_roll = cos(roll);
    sin_roll = sin(roll);
    cos_pitch = cos(pitch);
    sin_pitch = sin(pitch);

    // Tilt compensated magnetic field X
    mag_x = magnetom[0] * cos_pitch + magnetom[1] * sin_roll * sin_pitch + magnetom[2] * cos_roll * sin_pitch;
    // Tilt compensated magnetic field Y
    mag_y = magnetom[1] * cos_roll - magnetom[2] * sin_roll;
    // Magnetic Heading
    MAG_Heading = atan2(-mag_y, mag_x);
}

void Normalize(void)
{
    float error = 0;
    float temporary[3][3];
    float renorm = 0;

    error = -Vector_Dot_Product(&DCM_Matrix[0][0], &DCM_Matrix[1][0]) * .5; // eq.19

    Vector_Scale(&temporary[0][0], &DCM_Matrix[1][0], error); // eq.19
    Vector_Scale(&temporary[1][0], &DCM_Matrix[0][0], error); // eq.19

    Vector_Add(&temporary[0][0], &temporary[0][0], &DCM_Matrix[0][0]); // eq.19
    Vector_Add(&temporary[1][0], &temporary[1][0], &DCM_Matrix[1][0]); // eq.19

    Vector_Cross_Product(&temporary[2][0], &temporary[0][0], &temporary[1][0]); // c= a x b //eq.20

    renorm = .5 * (3 - Vector_Dot_Product(&temporary[0][0], &temporary[0][0])); // eq.21
    Vector_Scale(&DCM_Matrix[0][0], &temporary[0][0], renorm);

    renorm = .5 * (3 - Vector_Dot_Product(&temporary[1][0], &temporary[1][0])); // eq.21
    Vector_Scale(&DCM_Matrix[1][0], &temporary[1][0], renorm);

    renorm = .5 * (3 - Vector_Dot_Product(&temporary[2][0], &temporary[2][0])); // eq.21
    Vector_Scale(&DCM_Matrix[2][0], &temporary[2][0], renorm);
}

void Drift_correction(void)
{
    float mag_heading_x;
    float mag_heading_y;
    float errorCourse;
    // Compensation the Roll, Pitch and Yaw drift.
    static float Scaled_Omega_P[3];
    static float Scaled_Omega_I[3];
    float Accel_magnitude;
    float Accel_weight;

    //*****Roll and Pitch***************

    // Calculate the magnitude of the accelerometer vector
    Accel_magnitude = sqrt(Accel_Vector[0] * Accel_Vector[0] + Accel_Vector[1] * Accel_Vector[1] + Accel_Vector[2] * Accel_Vector[2]);
    Accel_magnitude = Accel_magnitude / GRAVITY; // Scale to gravity.
    // Dynamic weighting of accelerometer info (reliability filter)
    // Weight for accelerometer info (<0.5G = 0.0, 1G = 1.0 , >1.5G = 0.0)
    Accel_weight = constrain(1 - 2 * abs(1 - Accel_magnitude), 0, 1); //

    Vector_Cross_Product(&errorRollPitch[0], &Accel_Vector[0], &DCM_Matrix[2][0]); // adjust the ground of reference
    Vector_Scale(&Omega_P[0], &errorRollPitch[0], Kp_ROLLPITCH * Accel_weight);

    Vector_Scale(&Scaled_Omega_I[0], &errorRollPitch[0], Ki_ROLLPITCH * Accel_weight);
    Vector_Add(Omega_I, Omega_I, Scaled_Omega_I);

    //*****YAW***************
    // We make the gyro YAW drift correction based on compass magnetic heading

    mag_heading_x = cos(MAG_Heading);
    mag_heading_y = sin(MAG_Heading);
    errorCourse = (DCM_Matrix[0][0] * mag_heading_y) - (DCM_Matrix[1][0] * mag_heading_x); // Calculating YAW error
    Vector_Scale(errorYaw, &DCM_Matrix[2][0], errorCourse);                                // Applys the yaw correction to the XYZ rotation of the aircraft, depeding the position.

    Vector_Scale(&Scaled_Omega_P[0], &errorYaw[0], Kp_YAW); //.01proportional of YAW.
    Vector_Add(Omega_P, Omega_P, Scaled_Omega_P);           // Adding  Proportional.

    Vector_Scale(&Scaled_Omega_I[0], &errorYaw[0], Ki_YAW); //.00001Integrator
    Vector_Add(Omega_I, Omega_I, Scaled_Omega_I);           // adding integrator to the Omega_I
}

void Matrix_update(void)
{
    Gyro_Vector[0] = GYRO_SCALED_RAD(gyro[0]); // gyro x roll
    Gyro_Vector[1] = GYRO_SCALED_RAD(gyro[1]); // gyro y pitch
    Gyro_Vector[2] = GYRO_SCALED_RAD(gyro[2]); // gyro z yaw

    Accel_Vector[0] = accel[0];
    Accel_Vector[1] = accel[1];
    Accel_Vector[2] = accel[2];

    Vector_Add(&Omega[0], &Gyro_Vector[0], &Omega_I[0]);  // adding proportional term
    Vector_Add(&Omega_Vector[0], &Omega[0], &Omega_P[0]); // adding Integrator term

#if DEBUG_DRIFT_CORRECTION // Do not use drift correction
    Update_Matrix[0][0] = 0;
    Update_Matrix[0][1] = -G_Dt * Gyro_Vector[2]; //-z
    Update_Matrix[0][2] = G_Dt * Gyro_Vector[1];  // y
    Update_Matrix[1][0] = G_Dt * Gyro_Vector[2];  // z
    Update_Matrix[1][1] = 0;
    Update_Matrix[1][2] = -G_Dt * Gyro_Vector[0];
    Update_Matrix[2][0] = -G_Dt * Gyro_Vector[1];
    Update_Matrix[2][1] = G_Dt * Gyro_Vector[0];
    Update_Matrix[2][2] = 0;
#else // Use drift correction
    Update_Matrix[0][0] = 0;
    Update_Matrix[0][1] = -G_Dt * Omega_Vector[2]; //-z
    Update_Matrix[0][2] = G_Dt * Omega_Vector[1];  // y
    Update_Matrix[1][0] = G_Dt * Omega_Vector[2];  // z
    Update_Matrix[1][1] = 0;
    Update_Matrix[1][2] = -G_Dt * Omega_Vector[0]; //-x
    Update_Matrix[2][0] = -G_Dt * Omega_Vector[1]; //-y
    Update_Matrix[2][1] = G_Dt * Omega_Vector[0];  // x
    Update_Matrix[2][2] = 0;
#endif

    Matrix_Multiply(DCM_Matrix, Update_Matrix, Temporary_Matrix); // a*b=c

    for (int x = 0; x < 3; x++) // Matrix Addition (update)
    {
        for (int y = 0; y < 3; y++)
        {
            DCM_Matrix[x][y] += Temporary_Matrix[x][y];
        }
    }
}

void Euler_angles(void)
{
    pitch = -asin(DCM_Matrix[2][0]);
    roll = atan2(DCM_Matrix[2][1], DCM_Matrix[2][2]);
    yaw = atan2(DCM_Matrix[1][0], DCM_Matrix[0][0]);
}

float Vector_Dot_Product(const float v1[3], const float v2[3])
{
    float result = 0;

    for (int c = 0; c < 3; c++)
    {
        result += v1[c] * v2[c];
    }

    return result;
}

// Computes the cross product of two vectors
// out has to different from v1 and v2 (no in-place)!
void Vector_Cross_Product(float out[3], const float v1[3], const float v2[3])
{
    out[0] = (v1[1] * v2[2]) - (v1[2] * v2[1]);
    out[1] = (v1[2] * v2[0]) - (v1[0] * v2[2]);
    out[2] = (v1[0] * v2[1]) - (v1[1] * v2[0]);
}

// Multiply the vector by a scalar
void Vector_Scale(float out[3], const float v[3], float scale)
{
    for (int c = 0; c < 3; c++)
    {
        out[c] = v[c] * scale;
    }
}

// Adds two vectors
void Vector_Add(float out[3], const float v1[3], const float v2[3])
{
    for (int c = 0; c < 3; c++)
    {
        out[c] = v1[c] + v2[c];
    }
}

// Multiply two 3x3 matrices: out = a * b
// out has to different from a and b (no in-place)!
void Matrix_Multiply(const float a[3][3], const float b[3][3], float out[3][3])
{
    for (int x = 0; x < 3; x++) // rows
    {
        for (int y = 0; y < 3; y++) // columns
        {
            out[x][y] = a[x][0] * b[0][y] + a[x][1] * b[1][y] + a[x][2] * b[2][y];
        }
    }
}

// Multiply 3x3 matrix with vector: out = a * b
// out has to different from b (no in-place)!
void Matrix_Vector_Multiply(const float a[3][3], const float b[3], float out[3])
{
    for (int x = 0; x < 3; x++)
    {
        out[x] = a[x][0] * b[0] + a[x][1] * b[1] + a[x][2] * b[2];
    }
}

// Init rotation matrix using euler angles
void init_rotation_matrix(float m[3][3], float yaw, float pitch, float roll)
{
    float c1 = cos(roll);
    float s1 = sin(roll);
    float c2 = cos(pitch);
    float s2 = sin(pitch);
    float c3 = cos(yaw);
    float s3 = sin(yaw);

    // Euler angles, right-handed, intrinsic, XYZ convention
    // (which means: rotate around body axes Z, Y', X'')
    m[0][0] = c2 * c3;
    m[0][1] = c3 * s1 * s2 - c1 * s3;
    m[0][2] = s1 * s3 + c1 * c3 * s2;

    m[1][0] = c2 * s3;
    m[1][1] = c1 * c3 + s1 * s2 * s3;
    m[1][2] = c1 * s2 * s3 - c3 * s1;

    m[2][0] = -s2;
    m[2][1] = c2 * s1;
    m[2][2] = c1 * c2;
}
