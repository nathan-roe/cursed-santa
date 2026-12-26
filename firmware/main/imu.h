#pragma once

/*
 * MPU-6050 accelerometer task: samples the IMU over I2C and feeds the
 * throw detector (throw_detect.c). On a detected throw it requests
 * three motor spins. If no sensor answers (not fitted), the task
 * logs a warning and exits — tracking/tones/clips are unaffected.
 */
void imu_start(void);
