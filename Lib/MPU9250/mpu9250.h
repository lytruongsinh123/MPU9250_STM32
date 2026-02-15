#ifndef MPU9250_H
#define MPU9250_H
#include "main.h"
/*=================== ADDRESS =================*/
#define MPU9250_ADDR (0x68 << 1) // Gyro + Gia tốc
#define AK8963_ADDR (0x0C << 1)  // Từ kế
/*=================== REG MPU =================*/
#define WHO_AM_I 0x75
#define PWR_MGMT_1 0x6B
#define SMPLRT_DIV 0x19
#define CONFIG 0x1A
#define GYRO_CONFIG 0x1B
#define GYRO_XOUT_H 0x43
#define ACCEL_CONFIG 0x1C
#define ACCEL_XOUT_H 0x3B

/*=================== REG MAG =================*/
#define AK8963_ST1 0x02
#define AK8963_CNTL1 0x0A
#define AK8963_HX_L 0x03
/*=================== STRUCT =================*/
typedef struct {
  int16_t AX_RAW, AY_RAW, AZ_RAW;
  int16_t GX_RAW, GY_RAW, GZ_RAW;
  int16_t MX_RAW, MY_RAW, MZ_RAW;
  double Ax, Ay, Az;
  double Gx, Gy, Gz;
  double Mx, My, Mz;
  float Temp;
  double Pitch;
  double Roll;
  double Yaw;
} MPU9250_Type;
typedef struct {
  double Q_angle;
  double Q_bias;
  double R_measure;
  double angle;
  double bias;
  double P[2][2];
} Kalman_Type;
/*=================== API =================*/
void MPU9250_Init(I2C_HandleTypeDef *I2Cx);
void MPU9250_Calibrate(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu, uint16_t samples);
void MPU9250_Read_Accel(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu);
void MPU9250_Read_Gyro(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu);
void MPU9250_Roll_Pitch_Yaw(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu);
double Kalman_Getangle(Kalman_Type *Kalman, double newAngle, double newRate, double dt);
#endif