#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>
#include <INA226.h>

// Ініціалізація екранів
LiquidCrystal_I2C lcd1(0x27, 16, 2);
LiquidCrystal_I2C lcd2(0x26, 16, 2);

// --- ДАТЧИКИ НАПРУГИ ---
INA226 ina(0x40);
INA226 ina2(0x41);
INA226 ina3(0x44);

// Глобальні змінні для розрахунків
float deg = 0; 
float rad = 0;
float boom_len = 0;
float distans = 0;
float weight = 0;
int lock = 0;
unsigned long screenTimer = 0;
unsigned long safetyTimer = 0;
uint16_t maxWeight = 0;

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// --- ФУНКЦІЇ РОЗРАХУНКУ ---
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * Універсальна функція лінійної інтерполяції/екстраполяції.
 * @param x_target - значення, для якого шукаємо результат (наприклад, поточний кут або радіус)
 * @param x_data   - масив відомих координат X (точки входу з таблиці)
 * @param y_data   - масив відомих координат Y (відповідні значення ваги/датчика)
 * @param n        - кількість точок у масивах
 */
float interpolate(float x_target, const float* x_data, const float* y_data, int n) {
  
  // Перевірка на коректність даних: для лінії потрібно мінімум дві точки
  if (n < 2) return NAN;

  // Проходимо циклом по всіх інтервалах між точками масиву 
  for (int i = 0; i < n - 1; i++) {
    
    // Перевіряємо, чи входить цільове значення x_target у поточний відрізок [i] та [i+1].
    // Логічна умова враховує обидва напрямки масиву:
    // 1. Коли дані спадають
    // 2. Коли дані зростають
    if ((x_target <= x_data[i] && x_target >= x_data[i + 1]) || 
        (x_target >= x_data[i] && x_target <= x_data[i + 1])) {
      
      // Якщо знайшли потрібний інтервал, обчислюємо пропорційне значення Y через mapFloat 
      return mapFloat(x_target, x_data[i], x_data[i + 1], y_data[i], y_data[i + 1]);
    }
  }

  // --- БЛОК ЕКСТРАПОЛЯЦІЇ (якщо x_target знаходиться поза межами таблиці) ---
  // Якщо цільове значення більше за першу точку масиву, будуємо прогноз на основі перших двох точок
  if (x_target > x_data[0]) {
    return mapFloat(x_target, x_data[0], x_data[1], y_data[0], y_data[1]);
  } 
  // Якщо цільове значення менше за останню точку, прогнозуємо на основі двох останніх точок масиву
  else {
    return mapFloat(x_target, x_data[n - 2], x_data[n - 1], y_data[n - 2], y_data[n - 1]);
  }
}

/**
 * Отримує еталонне значення датчика для заданого кута та довжини стріли.
 * @param angle    - поточний кут нахилу стріли
 * @param boom_len - поточна довжина вильоту стріли
 * @param configs  - вказівник на масив структур з табличними даними 
 * @param count    - кількість таблиць у наборі (наприклад, COUNT_HEAVY) 
 * @param type     - 0 для порожнього крана (NoLoad), 1 для крана з вантажем (WithLoad)
 */
float getValueFromConfigs(float angle, float boom_len, CraneConfig* configs, int count, int type) {
  
  // --- ОБРОБКА ГРАНИЧНИХ ЗНАЧЕНЬ (КРАЇВ) ---
  
  // Якщо стріла коротша за найменшу в таблиці — беремо дані з першої доступної таблиці 
  if (boom_len <= configs[0].length) {
    if (type == 0) return interpolate(angle, configs[0].angles, configs[0].sens_no_load, configs[0].points); 
    else return interpolate(angle, configs[0].angles, configs[0].sens_with_load, configs[0].points); 
  }
  
  // Якщо стріла довша за найбільшу в таблиці — беремо дані з останньої таблиці 
  if (boom_len >= configs[count - 1].length) {
    if (type == 0) return interpolate(angle, configs[count - 1].angles, configs[count - 1].sens_no_load, configs[count - 1].points); 
    else return interpolate(angle, configs[count - 1].angles, configs[count - 1].sens_with_load, configs[count - 1].points); 
  }

  // --- ОСНОВНИЙ ПРОЦЕС: ІНТЕРПОЛЯЦІЯ МІЖ ТАБЛИЦЯМИ ---
  
  // Шукаємо, між якими двома таблицями (за довжиною) знаходиться наша стріла 
  for (int i = 0; i < count - 1; i++) {
    if (boom_len >= configs[i].length && boom_len <= configs[i + 1].length) {
      float val_low, val_high;
      
      if (type == 0) {
        // Отримуємо значення за кутом для таблиці "меншої" довжини
        val_low = interpolate(angle, configs[i].angles, configs[i].sens_no_load, configs[i].points); 
        // Отримуємо значення за кутом для таблиці "більшої" довжини
        val_high = interpolate(angle, configs[i + 1].angles, configs[i + 1].sens_no_load, configs[i + 1].points); 
      } else {
        // Те саме, але для режиму з вантажем
        val_low = interpolate(angle, configs[i].angles, configs[i].sens_with_load, configs[i].points); 
        val_high = interpolate(angle, configs[i + 1].angles, configs[i + 1].sens_with_load, configs[i + 1].points); 
      }
      
      // Фінальний крок: інтерполюємо між двома отриманими значеннями відповідно до точної довжини стріли 
      return mapFloat(boom_len, configs[i].length, configs[i + 1].length, val_low, val_high);
    }
  }
  
  return 0.0; // Якщо нічого не знайдено 
}

/**
 * Головна функція розрахунку ваги вантажу.
 * @param current_sensor - поточне значення з датчика тиску/зусилля
 * @param angle          - поточний кут стріли
 * @param boom_len       - поточна довжина стріли
 * @param radius         - поточний виліт (відстань від осі)
 * @param isWBI          - прапорець режиму "без великої вставки"
 */
float calculateHybridWeight(float current_sensor, float angle, float boom_len, float radius, bool isWBI) {
  
  // --- РЕЖИМ WBI (БЕЗ ВЕЛИКОЇ ВСТАВКИ) ---
  if (isWBI) {
    // Отримуємо еталонні сигнали для порожнього та завантаженого (4625 кг) крана
    float noLoad_WBI = getValueFromConfigs(angle, boom_len, CONFIGS_HEAVY_WBI, COUNT_HEAVY_WBI, 0);
    float predictedLoaded_WBI = getValueFromConfigs(angle, boom_len, CONFIGS_HEAVY_WBI, COUNT_HEAVY_WBI, 1);
    
    float span = predictedLoaded_WBI - noLoad_WBI; // Різниця сигналів між 0 та 4625 кг
    if (abs(span) < 0.1) return 0.0;               // Захист від ділення на нуль
    
    // Розрахунок ваги за лінійною пропорцією
    float w = WEIGHT_HEAVY * (current_sensor - noLoad_WBI) / span;
    return (w < 0) ? 0 : w;
  }

  // --- СТАНДАРТНА ЛОГІКА (ГІБРИДНА) ---
  
  // Отримуємо значення "нуля" (без вантажу) для важкої та легкої конфігурацій
  float noLoad_Heavy = getValueFromConfigs(angle, boom_len, CONFIGS_HEAVY, COUNT_HEAVY, 0);
  float noLoad_Light = getValueFromConfigs(angle, boom_len, CONFIGS_LIGHT, COUNT_LIGHT, 0);

  // Визначаємо середній "нуль". Якщо стріла дуже довга — беремо лише легкий нуль
  float avgNoLoad;
  if (boom_len <= CONFIGS_HEAVY[COUNT_HEAVY - 1].length + 0.5) {
    avgNoLoad = (noLoad_Heavy + noLoad_Light) / 2.0;
  } else {
    avgNoLoad = noLoad_Light;
  }

  float targetWeight;     // Еталонна вага для калібрування
  float predictedLoaded;  // Прогнозований сигнал для цієї ваги

  // Вибір таблиці залежно від вильоту (радіуса) та довжини стріли
  // Якщо радіус малий (до 16м) — використовуємо "важкі" таблиці (4625 кг)
  if (radius <= RADIUS_THRESHOLD && boom_len <= CONFIGS_HEAVY[COUNT_HEAVY - 1].length + 0.5) {
    targetWeight = WEIGHT_HEAVY;
    predictedLoaded = getValueFromConfigs(angle, boom_len, CONFIGS_HEAVY, COUNT_HEAVY, 1);
  } else {
    // На великих вильотах використовуємо "легкі" таблиці (900 кг)
    targetWeight = WEIGHT_LIGHT; 
    predictedLoaded = getValueFromConfigs(angle, boom_len, CONFIGS_LIGHT, COUNT_LIGHT, 1);
  }

  // Розрахунок підсумкової ваги
  float span = predictedLoaded - avgNoLoad;
  if (abs(span) < 0.1) return 0.0;
  
  float weight = targetWeight * (current_sensor - avgNoLoad) / span;
  return (weight < 0) ? 0 : weight; // Відсікаємо від'ємні значення
}

// Функція мапінгу для дробових значень
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Функція відстані вантажу від точки кріплення стріли
float getDistance(float angle_rad, float boom_lenght) {
  return (boom_lenght * cos(angle_rad)) - 1;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// --- ФУНКЦІЇ РОЗРАХУНКУ ЛІМІТІВ БЕЗПЕКИ ---
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * Отримує ліміт вантажопідйомності з конкретної колонки таблиці (для фіксованої довжини).
 * @param radius - поточний виліт (радіус) від осі крана
 * @param col    - структура, що містить дані про радіуси та ліміти ваги
 */
float getLimitForColumn(float radius, LoadColumn col) {
  // Якщо радіус менший за мінімальний у таблиці — беремо максимальну вантажопідйомність
  if (radius <= col.radii[0]) return col.loads[0];
  
  // Якщо радіус більший за максимально допустимий — повертаємо 0 (робота заборонена)
  if (radius > col.radii[col.pointsCount - 1]) return 0.0;  

  // Шукаємо в якому інтервалі радіусів ми знаходимося
  for (int i = 0; i < col.pointsCount - 1; i++) {
    if (radius >= col.radii[i] && radius <= col.radii[i + 1]) {
      // Інтерполюємо допустиму вагу між двома точками радіусу
      return mapFloat(radius, col.radii[i], col.radii[i + 1], col.loads[i], col.loads[i + 1]);
    }
  }
  return 0.0;
}

/**
 * Головна функція визначення безпечного ліміту ваги (Safe Working Load).
 * Виконує двовимірний пошук: спочатку за радіусом, потім за довжиною стріли.
 */
float getSafeLoadLimit(float currentLen, float currentRad, bool isWBI) {
  // Вибір потрібного набору таблиць залежно від режиму (з великою вставкою чи без)
  LoadColumn* currentChart = isWBI ? CHART_WBI : CHART;
  int currentCols = isWBI ? CHART_COLS_WBI : CHART_COLS;

  // 1. ОБРОБКА МЕЖ ДОВЖИНИ СТРІЛИ
  // Якщо стріла коротша за першу таблицю — використовуємо ліміти першої таблиці
  if (currentLen < currentChart[0].boomLength) return getLimitForColumn(currentRad, currentChart[0]);
  // Якщо стріла довша за останню таблицю — використовуємо ліміти останньої таблиці
  if (currentLen > currentChart[currentCols - 1].boomLength) return getLimitForColumn(currentRad, currentChart[currentCols - 1]);
  
  // 2. ІНТЕРПОЛЯЦІЯ МІЖ ТАБЛИЦЯМИ РІЗНИХ ДОВЖИН
  for (int i = 0; i < currentCols - 1; i++) {
    // Шукаємо інтервал між двома довжинами стріл з таблиці
    if (currentLen >= currentChart[i].boomLength && currentLen <= currentChart[i + 1].boomLength) {
      // Отримуємо ліміт ваги для поточного радіусу в обох таблицях
      float limLow = getLimitForColumn(currentRad, currentChart[i]);
      float limHigh = getLimitForColumn(currentRad, currentChart[i + 1]);

      // СПЕЦІАЛЬНА ПЕРЕВІРКА:
      // Якщо в коротшій таблиці радіус вже "заборонений" (0), а в довшій ще ні
      if (limLow == 0 && limHigh > 0) return limHigh;
      
      // Якщо хоча б в одній таблиці ліміт 0 (небезпечна зона) — блокуємо роботу (повертаємо 0)
      if (limLow == 0 || limHigh == 0) return 0.0;

      // Лінійна інтерполяція ліміту ваги між двома таблицями довжин
      return mapFloat(currentLen, currentChart[i].boomLength, currentChart[i + 1].boomLength, limLow, limHigh);
    }
  }
  return 0.0;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// --- ЧИТАННЯ ДАНИХ З ДАТЧИКІВ
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// Функція читання I2C датчиків (INA226)
uint16_t readRegister16(uint8_t deviceAddress, uint8_t reg) {
  Wire.beginTransmission(deviceAddress);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom((uint8_t)deviceAddress, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  uint16_t value = Wire.read();
  value <<= 8;
  value |= Wire.read();
  return value;
}

void setup() {
  Wire.begin();                // Ініціалізація шини I2C
  Wire.setClock(10000);        // Зниження швидкості I2C до 10 кГц для стабільності на довгих лініях
  Serial.begin(9600);          // Зв'язок з ПК для відладки
  
  // Ініціалізація апаратного порту Serial1 (піни 18 TX, 19 RX на Mega) для RS485
  Serial1.begin(9600); 

  // --- Налаштування моніторів ---
  lcd1.init(); lcd1.backlight(); // Перший дисплей (адреса за замовчуванням)
  lcd2.init(); lcd2.backlight(); // Другий дисплей

  // --- Налаштування датчиків INA226 (Вольтметри/Амперметри) ---
  
  // Датчик 1 (Адреса 0x40)
  if (!ina.begin()) Serial.println("Помилка! Датчик 1 (0x40) не знайдено.");
  ina.setMaxCurrentShunt(1.0, 0.1);    // Налаштування шунта
  ina.setAverage(3);                  // Усереднення по 4 вимірам (3 = 4 samples)
  ina.setBusVoltageConversionTime(4); // Час конверсії напруги (4 = 1.1ms)
  ina.setShuntVoltageConversionTime(4);

  // Датчик 2 (Адреса 0x41)
  if (!ina2.begin()) Serial.println("Помилка! Датчик 2 (0x41) не знайдено.");
  ina2.setMaxCurrentShunt(1.0, 0.1);
  ina2.setAverage(3);
  ina2.setBusVoltageConversionTime(4);
  ina2.setShuntVoltageConversionTime(4);

  // Датчик 3 (Адреса 0x44)
  if (!ina3.begin()) Serial.println("Помилка! Датчик 3 (0x44) не знайдено.");
  ina3.setMaxCurrentShunt(1.0, 0.1);
  ina3.setAverage(3);
  ina3.setBusVoltageConversionTime(4);
  ina3.setShuntVoltageConversionTime(4);
}

void loop() {
  // --- 1. ПРИЙОМ ДАНИХ З ГІРОСКОПА (RS485/Serial1) ---
  if (Serial1.available() > 0) {
    if (Serial1.find("$")) { // Початок пакета
      String packet = Serial1.readStringUntil(';');
      if (packet.length() > 3 && packet.length() < 20) {
        int commaIndex = packet.indexOf(',');
        if (commaIndex > 0) {
          float tempDeg = packet.substring(0, commaIndex).toFloat();
          float tempRad = packet.substring(commaIndex + 1).toFloat();
          
          // Валідація даних: перевірка діапазонів та відповідності градусів радіанам
          if (abs(tempDeg) <= 360.0 && abs(tempRad) <= 6.3) {
            if (abs(tempDeg - (tempRad * 57.296)) < 5.0) {
              deg = 92.5 - tempDeg; // Корекція кута під установку датчика
              rad = 1.614 - tempRad;
            }
          }
        }
      }
    }
  }

  // --- 2. ЧИТАННЯ ДАТЧИКІВ ТИСКУ ТА ДОВЖИНИ (INA226) ---
  uint16_t rawValue1 = readRegister16(0x40, 0x02); // Тиск (вага)
  uint16_t rawValue2 = readRegister16(0x41, 0x02); // Загальна довжина стріли
  uint16_t rawValue3 = readRegister16(0x44, 0x02); // Висування великої вставки

  // --- 3. ФІЗИЧНІ РОЗРАХУНКИ ---
  boom_len = mapFloat(rawValue2, 115, 3500, 11.7, 44); // Переклад сигналу в метри
  distans = getDistance(rad, boom_len);               // Розрахунок поточного вильоту (радіусу)
  
  float big_insert_len = mapFloat(rawValue3, 115, 3500, 0.0, 6.0);
  bool isWBI = (big_insert_len <= 1.0); // Якщо вставка засунута — режим WBI

  // Обчислення поточної ваги на гаку
  weight = calculateHybridWeight(rawValue1, deg, boom_len, distans, isWBI);

  // --- 4. СИСТЕМА БЕЗПЕКИ ТА БЛОКУВАННЯ ---
  float RADIUS_EXTENSION = 1.0; // Допуск +1м до табличного радіусу
  float WEIGHT_BONUS = 1.10;    // Допуск +10% до табличної ваги

  // Отримання ліміту ваги (з урахуванням бонусного метра, якщо ми на межі)
  float base_limit = getSafeLoadLimit(boom_len, distans, isWBI);
  if (base_limit == 0) {
    base_limit = getSafeLoadLimit(boom_len, distans - RADIUS_EXTENSION, isWBI);
  }

  float max_allowed_weight = base_limit * WEIGHT_BONUS;

  // ЛОГІКА ЗАМКІВ:
  int lock_weight = (base_limit > 0 && weight <= max_allowed_weight) ? 1 : 0; // Перевірка ваги
  int lock_radius = (getSafeLoadLimit(boom_len, distans - RADIUS_EXTENSION, isWBI) > 0) ? 1 : 0; // Перевірка вильоту

  // Визначення коду помилки/блокування
  if (lock_weight == 1 && lock_radius == 1) lock = 0;      // Все в нормі
  else if (lock_radius == 0) lock = 1;                     // Перевищено радіус
  else if (lock_weight == 0) lock = 2;                     // Перевантаження
  else lock = 3;

  // --- 5. ПЕРЕДАЧА ДАНИХ (Екрани та ШІМ-контролер) ---
  if (millis() - screenTimer > 500) { // Оновлення LCD раз на 0.5 сек
    screenTimer = millis();
     // Екран 1
    lcd1.setCursor(0, 0); lcd1.print(deg, 1); 
    lcd1.setCursor(0, 1); lcd1.print(rawValue3, 1); 
    lcd1.setCursor(9, 1); lcd1.print(rawValue1, 1); 

    // Екран 2
    lcd2.setCursor(0, 0); lcd2.print((int)weight);
    lcd2.setCursor(0, 1); lcd2.print(distans, 1);
    lcd2.setCursor(9, 1); lcd2.print(boom_len, 1);
  }

  if (millis() - safetyTimer > 200) { // Передача команди блокування на іншу плату по I2C
    safetyTimer = millis();
    Wire.beginTransmission(2); 
    Wire.write(lock);
    Wire.endTransmission();
  }
}
  
  