#ifndef _BMI088_H_
#define _BMI088_H_




#define BMI_ACC_CS PAout(4)
#define BMI_GYR_CS PBout(0)

//BMI088传感器
#define BMI088_ACCEL_3G_SEN 0.0008974358974f    										//这个数字我也不知道哪来的
#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f    //这个数字我也不知道哪来的


extern float BMI088_accelerometer[3];
extern float BMI088_gyro[3];
extern float quat[4];
extern float Pitch;
extern float Roll;
extern float Yaw;

void BMI088_initial(void);
void BMI088_Callback(void);
void BMI088_Callback(void);









#endif




