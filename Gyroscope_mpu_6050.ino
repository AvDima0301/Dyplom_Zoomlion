#include <Wire.h>                            // I2C зв'язок
#include "I2Cdev.h"                          // Бібліотека для роботи з I2C пристроями
#include "MPU6050_6Axis_MotionApps20.h"      // DMP-функціонал для MPU6050
#include <SoftwareSerial.h>                  // Програмний UART для RS485

SoftwareSerial RS485Serial(4, 3);            // Створення порту RS485 (RX, TX)

MPU6050 mpu;                                 // Об'єкт сенсора
volatile bool mpuFlag = false;               // Прапор готовності даних (переривання)
uint8_t fifoBuffer[45];                      // Буфер для пакетів DMP
unsigned long timer = 0;                     // Таймер для інтервалів відправки
float tiltAngle_deg = 0;                     // Кут у градусах
float tiltAngle_rad = 0;                     // Кут у радіанах

void dmpReady() {                            // Обробник переривання від MPU
  mpuFlag = true;
}

void setup() {
  Wire.begin();
  Serial.begin(9600);
  RS485Serial.begin(9600);

  mpu.initialize();                          // Ініціалізація датчика
  
  // Калібрування: зміщення для акселерометра та гіроскопа
  mpu.setXAccelOffset(-28); mpu.setYAccelOffset(-570); mpu.setZAccelOffset(814);
  mpu.setXGyroOffset(178);  mpu.setYGyroOffset(-19);   mpu.setZGyroOffset(-7);
  
  mpu.dmpInitialize();                       // Запуск процесора DMP
  mpu.setDMPEnabled(true);                   // Активація DMP
  attachInterrupt(0, dmpReady, RISING);      // Прив'язка переривання до піна D2 (INT0)
}

void loop() {
  // Обробка даних з сенсора за готовністю
  if (mpuFlag && mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) { 
    Quaternion q;                            // Кватерніон орієнтації
    VectorFloat gravity;                     // Вектор сили тяжіння
    
    mpu.dmpGetQuaternion(&q, fifoBuffer);    // Отримання орієнтації
    mpu.dmpGetGravity(&gravity, &q);         // Розрахунок впливу гравітації
    
    tiltAngle_rad = atan2(gravity.x, gravity.y);      // Кут нахилу (радіани)
    tiltAngle_deg = tiltAngle_rad * 180.0 / M_PI;    // Кут нахилу (градуси)
    
    mpuFlag = false;                         // Скидання прапора
  }

  // Передача даних у шину RS485 кожні 300 мс
  if ((millis() - timer) > 300) {
    timer = millis();
    RS485Serial.print("$");                  // Стартовий символ
    RS485Serial.print(tiltAngle_deg, 2);     // Кут у градусах (2 знаки після коми)
    RS485Serial.print(",");
    RS485Serial.print(tiltAngle_rad, 4);     // Кут у радіанах (4 знаки після коми)
    RS485Serial.print(";");                  // Стоп-символ
  }
}