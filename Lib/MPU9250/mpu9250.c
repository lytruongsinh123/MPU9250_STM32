#include "mpu9250.h"
#include "math.h"
#include <stdint.h>

#define RAD_TO_DEGREE 57.295779513082320876798154814105

/*=======================VARIABLE=======================*/
Kalman_Type KalmanX = {.Q_angle = 0.001f, .Q_bias = 0.003f, .R_measure = 0.03f};
Kalman_Type KalmanY = {.Q_angle = 0.001f, .Q_bias = 0.003f, .R_measure = 0.03f};
uint32_t timer;
static double ax_bias = 0.0, ay_bias = 0.0, az_bias = 0.0;
static double gx_bias = 0.0, gy_bias = 0.0, gz_bias = 0.0;
static uint8_t is_calibrated = 0;

/*=======================FUNCTION=======================*/
void MPU9250_Init(I2C_HandleTypeDef *I2Cx) {
  uint8_t data;
  uint8_t check;
  HAL_I2C_Mem_Read(I2Cx, MPU9250_ADDR, WHO_AM_I, 1, &check, 1, 100);
  if (check == 0x71) {
    // Kích hoạt
    data = 0x00;
    HAL_I2C_Mem_Write(I2Cx, MPU9250_ADDR, PWR_MGMT_1, 1, &data, 1, 100);
    // Cấu hình thời gian lấy mẫu
    data = 0x07;
    HAL_I2C_Mem_Write(I2Cx, MPU9250_ADDR, SMPLRT_DIV, 1, &data, 1, 100);
    // Cấu hình Acc lệch +- 2g
    data = 0x00;
    HAL_I2C_Mem_Write(I2Cx, MPU9250_ADDR, ACCEL_CONFIG, 1, &data, 1, 100);
    // Cấu hình Gyr lệch +- 250 độ/s
    data = 0x00;
    HAL_I2C_Mem_Write(I2Cx, MPU9250_ADDR, GYRO_CONFIG, 1, &data, 1, 100);
    // Cấu hình Bypass Mode để truy cập AK8963
    data = 0x02;
    HAL_I2C_Mem_Write(I2Cx, MPU9250_ADDR, 0x37, 1, &data, 1, 100);
  } else {
    return;
  }
}

void MPU9250_Calibrate(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu,
                       uint16_t samples) {
  double ax = 0, ay = 0, az = 0;
  double gx = 0, gy = 0, gz = 0;
  for (uint16_t i = 0; i < samples; i++) {
    ax += mpu->Ax;
    ay += mpu->Ay;
    az += mpu->Az;

    gx += mpu->Gx;
    gy += mpu->Gy;
    gz += mpu->Gz;
    HAL_Delay(2);
  }
  ax /= samples;
  ay /= samples;
  az /= samples;
  gx /= samples;
  gy /= samples;
  gz /= samples;

  // Mục tiêu khi đặt phẳng: ax=0, ay=0, az=+1g
  ax_bias = ax;
  ay_bias = ay;
  az_bias = az - 1.0;
  // Gyro đứng yên: 0 dps
  gx_bias = gx;
  gy_bias = gy;
  gz_bias = gz;
  // init Kalman angle theo góc accel hiện tại (sau calib)
  double axc = mpu->Ax - ax_bias;
  double ayc = mpu->Ay - ay_bias;
  double azc = mpu->Az - az_bias;
  // normalize accel
  double n = sqrt(axc * axc + ayc * ayc + azc * azc);
  if (n > 1e-9) {
    axc /= n;
    ayc /= n;
    azc /= n;
  }
  // Công thức accel ít coupling
  double roll0 = atan2(ayc, azc) * RAD_TO_DEGREE;
  double pitch0 = atan2(-axc, sqrt(ayc * ayc + azc * azc)) * RAD_TO_DEGREE;
  KalmanX.angle = roll0;
  KalmanY.angle = pitch0;
  is_calibrated = 1;
}

double Kalman_Getangle(Kalman_Type *Kalman, double accAngle, double gyroRate,
                       double dt) {
  double rate = gyroRate - Kalman->bias;
  Kalman->angle += dt * rate;

  Kalman->P[0][0] += dt * (dt * Kalman->P[1][1] - Kalman->P[0][1] -
                           Kalman->P[1][0] + Kalman->Q_angle);
  Kalman->P[0][1] -= dt * Kalman->P[1][1];
  Kalman->P[1][0] -= dt * Kalman->P[1][1];
  Kalman->P[1][1] += Kalman->Q_bias * dt;

  double S = Kalman->P[0][0] + Kalman->R_measure;
  double K[2];
  K[0] = Kalman->P[0][0] / S;
  K[1] = Kalman->P[1][0] / S;

  double y = accAngle - Kalman->angle;
  Kalman->angle += K[0] * y;
  Kalman->bias += K[1] * y;

  double P00_temp = Kalman->P[0][0];
  double P01_temp = Kalman->P[0][1];

  Kalman->P[0][0] -= K[0] * P00_temp;
  Kalman->P[0][1] -= K[0] * P01_temp;
  Kalman->P[1][0] -= K[1] * P00_temp;
  Kalman->P[1][1] -= K[1] * P01_temp;

  return Kalman->angle;
}
void MPU9250_Read_Accel(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu) {
  uint8_t Rec_Data[6];
  HAL_I2C_Mem_Read(I2Cx, MPU9250_ADDR, ACCEL_XOUT_H, 1, Rec_Data, 6, 1000);
  // dãy AXH AXL AYH AYL AZH AZL mỗi cái là 8bit
  // và có 6 giá trị
  // AX = AXH + AXL
  // AY = AYH + AYL
  // AZ = AZH + AZL
  mpu->AX_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
  mpu->AY_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
  mpu->AZ_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
  mpu->Ax = mpu->AX_RAW / 16384.0;
  mpu->Ay = mpu->AY_RAW / 16384.0;
  mpu->Az = mpu->AZ_RAW / 16384.0;
}
void MPU9250_Read_Gyro(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu) {
  uint8_t Rec_Data[6];
  HAL_I2C_Mem_Read(I2Cx, MPU9250_ADDR, GYRO_XOUT_H, 1, Rec_Data, 6, 1000);
  mpu->GX_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
  mpu->GY_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
  mpu->GZ_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
  mpu->Gx = mpu->GX_RAW / 131.0;
  mpu->Gy = mpu->GY_RAW / 131.0;
  mpu->Gz = mpu->GZ_RAW / 131.0;
}
void MPU9250_Roll_Pitch_Yaw(I2C_HandleTypeDef *I2Cx, MPU9250_Type *mpu) {
  MPU9250_Read_Accel(I2Cx, mpu);
  MPU9250_Read_Gyro(I2Cx, mpu);

  double dt = (double)(HAL_GetTick() - timer) / 1000.0;
  timer = HAL_GetTick();
  if (dt <= 0.0)
    dt = 0.001;

  // Nếu chưa calib thì dùng tạm bias = 0 (nhưng bạn nên calib)
  double ax = mpu->Ax - (is_calibrated ? ax_bias : 0.0);
  double ay = mpu->Ay - (is_calibrated ? ay_bias : 0.0);
  double az = mpu->Az - (is_calibrated ? az_bias : 0.0);

  double gx = mpu->Gx - (is_calibrated ? gx_bias : 0.0); // deg/s
  double gy = mpu->Gy - (is_calibrated ? gy_bias : 0.0); // deg/s

  // Normalize accel để giảm ảnh hưởng rung + scale lệch
  double norm = sqrt(ax * ax + ay * ay + az * az);
  if (norm > 1e-9) {
    ax /= norm;
    ay /= norm;
    az /= norm;
  }

  // Công thức accel "ít roll kéo pitch"
  // Roll = atan2(ay, az)
  // Pitch = atan2(-ax, sqrt(ay^2 + az^2))
  double roll_acc = atan2(ay, az) * RAD_TO_DEGREE;
  double pitch_acc = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEGREE;

  // ---- Wrap handling cho Pitch (tránh nhảy góc qua ±90) ----
  if ((pitch_acc < -90.0 && KalmanY.angle > 90.0) ||
      (pitch_acc > 90.0 && KalmanY.angle < -90.0)) {
    KalmanY.angle = pitch_acc;
    mpu->Pitch = pitch_acc;
  } else {
    mpu->Pitch = Kalman_Getangle(&KalmanY, pitch_acc, gy, dt);
  }

  // Nếu pitch vượt 90 độ -> đảo dấu gyro X để roll update đúng chiều
  if (fabs(mpu->Pitch) > 90.0)
    gx = -gx;

  // Update roll
  mpu->Roll = Kalman_Getangle(&KalmanX, roll_acc, gx, dt);
}
