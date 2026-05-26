#include <Wire.h>
#include <GyverTimers.h>

// --- ПРИЗНАЧЕННЯ КЛАПАНІВ ---
// Джойстик 1: Поворот та Стріла
int valve_TurnLeft = 0, valve_TurnRight = 0;   // Поворот (Вісь X1)
int valve_BoomUp = 0, valve_BoomDown = 0;      // Підйом/Опускання стріли (Вісь Y1)
int mainValve_Joy1 = 0;                        // Головний клапан секції 1

// Джойстик 2: Телескоп та Лебідка
int valve_WinchUp = 0, valve_WinchDown = 0;    // Лебідка (Вісь X2)
int valve_TeleOut = 0, valve_TeleIn = 0;       // Клапани телескопа
int mainValve_Joy2 = 0;                        // Головний клапан секції 2

int speedPWM_Joy2 = 0;                         // Регулятор швидкості (ШІМ)

volatile int lockStatus = 0; // Стан від ОГП: 0-ОК, 1-Перевищення радіусу, 2-Вага

void receiveEvent(int howMany) {
  while (Wire.available()) {
    lockStatus = Wire.read(); 
  }
}

void setup() {
  for (int i = 2; i <= 10; i++) pinMode(i, OUTPUT);
  
  pinMode(A7, INPUT); // Кнопка безпеки джойстика 2
  pinMode(A6, INPUT); // Кнопка безпеки джойстика 1
  pinMode(13, INPUT); // Аварійна кнопка / Байпас

  Wire.begin(2); 
  Wire.onReceive(receiveEvent);
  
  Timer2.setFrequency(40000); // 40 кГц для плавного керування
  Timer2.enableISR();
}

void loop() {
  // Зчитування джойстиків
  int rawWinch = analogRead(A1);   // Лебідка (вісь Y джойстика 2)
  int rawTelescope = analogRead(A0) // Висув  (вісь X джойстка 2 )
  int rawBoom = analogRead(A3);    // Стріла (вісь Y джойстика 1)
  int rawTurn = analogRead(A2);    // Поворот (вісь X джойстика 1)
  

  int activeJ1 = digitalRead(12);
  int activeJ2 = digitalRead(11);
  int bypass = digitalRead(13);

  // --- ЛОГІКА ДЖОЙСТИКА 1 (Поворот та Стріла) ---
  
  // 1. Поворот (X1) - зазвичай не блокується системою ваги
  if (rawTurn > 540 && activeJ1) valve_TurnRight = map(rawTurn, 540, 1000, 0, 300); else valve_TurnRight = 0;
  if (rawTurn < 500 && activeJ1) valve_TurnLeft = map(rawTurn, 500, 100, 0, 300); else valve_TurnLeft = 0;
  if ((rawTurn > 540 || rawTurn < 500) && activeJ1) mainValve_Joy1 = 300; else mainValve_Joy1 = 0;

  // 2. Підйом стріли (Y1)
  // ПІДЙОМ (Up) дозволений завжди (це зменшує перекидання)
  if (rawBoom > 540 && activeJ1) valve_BoomUp = map(rawBoom, 540, 1000, 0, 300); else valve_BoomUp = 0;
  
  // ОПУСКАННЯ (Down) блокується, якщо є перевантаження (lockStatus > 0)
  if (rawBoom < 500 && activeJ1) {
    if (lockStatus == 0 || bypass) valve_BoomDown = map(rawBoom, 500, 100, 0, 300);
    else valve_BoomDown = 0; // БЛОКУВАННЯ
  } else valve_BoomDown = 0;


  // --- ЛОГІКА ДЖОЙСТИКА 2 (Лебідка та Висув) ---
  
  // 3. Лебідка (Y2)
  if (rawWinch > 540 && activeJ2) {
    if (lockStatus == 0 || bypass) { // Блокуємо підйом вантажу при перевантаженні
        valve_WinchUp = 300; 
        speedPWM_Joy2 = map(rawWinch, 540, 1000, 0, 50);
    }
  } else { valve_WinchUp = 0; }
  
  if (rawWinch < 500 && activeJ2) {
    valve_WinchDown = 300; // Опускати можна завжди
    speedPWM_Joy2 = map(rawWinch, 500, 100, 0, 50);
  } else { valve_WinchDown = 0; }

  if (rawTelescope > 540 && activeJ2) {
    // ВИСУВ (Out) - блокується при перевантаженні
    if (lockStatus == 0 || bypass) valve_TeleOut = 300; 
    else valve_TeleOut = 0;
  } else { valve_TeleOut = 0; }

  if (rawTelescope < 500 && activeJ2) {
    // ЗАСУВАННЯ (In) - дозволено завжди
    valve_TeleIn = 300;
  } else { valve_TeleIn = 0; }
  
  if ((rawTelescope > 540 || rawTelescope < 500) && activeJ2) {
      mainValve_Joy2 = 300;
  }

  // Головний клапан секції 2
  if ((rawWinch > 540 || rawWinch < 500) && activeJ2) {
    mainValve_Joy2 = 300;
  } else if (bypass) {
    mainValve_Joy2 = 300; speedPWM_Joy2 = 0;
  } else {
    mainValve_Joy2 = 0; speedPWM_Joy2 = 0;
  }
}

// Програмний ШІМ для керування котушками клапанів
void pwmTick() {
  static volatile uint8_t counter = 0;
  if (counter == 0) {
    if (valve_TurnRight > 0)  digitalWrite(5, HIGH);
    if (valve_TurnLeft > 0)   digitalWrite(6, HIGH);
    if (mainValve_Joy1 > 0)   digitalWrite(9, HIGH);
    if (valve_BoomUp > 0)     digitalWrite(7, HIGH);
    if (valve_BoomDown > 0)   digitalWrite(8, HIGH);
    if (valve_WinchUp > 0)    digitalWrite(3, HIGH);
    if (valve_WinchDown > 0)  digitalWrite(4, HIGH);
    if (mainValve_Joy2 > 0)   digitalWrite(10, HIGH);
    if (valve_TeleIn > 0)    digitalWrite(11, HIGH);
    if (valve_TeleOut > 0)    digitalWrite(12, HIGH);
    if (speedPWM_Joy2 > 0)    digitalWrite(2, HIGH);
  }
  
  if (counter == valve_TurnRight)  digitalWrite(5, LOW);
  if (counter == valve_TurnLeft)   digitalWrite(6, LOW);
  if (counter == mainValve_Joy1)  digitalWrite(9, LOW);
  if (counter == valve_BoomUp)     digitalWrite(7, LOW);
  if (counter == valve_BoomDown)   digitalWrite(8, LOW);
  if (counter == valve_WinchUp)    digitalWrite(3, LOW);
  if (counter == valve_WinchDown)  digitalWrite(4, LOW);
  if (counter == mainValve_Joy2)  digitalWrite(10, LOW);
  if (counter == valve_TeleIn)  digitalWrite(11, LOW);
  if (counter == valve_TeleOut)   digitalWrite(12, LOW);
  if (counter == speedPWM_Joy2)   digitalWrite(2, LOW);

  counter++;
}

ISR(TIMER2_A) {
  pwmTick();
}