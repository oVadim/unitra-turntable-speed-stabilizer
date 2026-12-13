/*
 * Стабилизатор скорости вращения диска ЭПУ Unitra G1001 — Arduino Nano
 * ====================================================================
 *
 * Назначение:
 *   Удерживает скорость диска 33⅓ и 45 об/мин при изменении нагрузки
 *   (трение, пассик, температура). Мотор питается от ШИМ через MOSFET
 *   и RC-фильтр, скорость измеряется оптопарой на валу двигателя.
 *   Внешние библиотеки не используются.
 *
 * Принцип работы:
 *   - Такт регулирования — каждый импульс таходатчика: 80 Гц на 33⅓,
 *     ~109 Гц на 45. Измеряется период между импульсами (micros()),
 *     пересчитывается в имп/мин, ПИ-регулятор выдаёт новое значение ШИМ.
 *     Регулятор синхронен с вращением, вся его математика — в единицах
 *     ШИМ, в одном месте (блок обработки импульса).
 *   - Программного сглаживания нет: колебания вала мотора фильтрует сам
 *     тяжёлый диск, а выход сглаживают ограничитель скорости изменения
 *     ШИМ (MAX_SLEW) и RC-фильтр 15 Ом / 100 мкФ после MOSFET.
 *   - Интеграл копится только в рабочей зоне |ошибка| < GATE_I (вне
 *     разгона и выбега), с реальным dt между импульсами, и ограничен
 *     сразу в единицах ШИМ (I_CLAMP). Ни дрейфа, ни windup.
 *   - Переходы 33<->45 сглаживает MAX_SLEW; в разгоне выход дополнительно
 *     ограничен ACCEL_PWM_CAP — выброс скорости при 33->45 падает с +9%
 *     до ~+2-3%. Порог сброса интеграла 500: срабатывает только на
 *     переключение 33<->45, движения trim-потенциометра (макс ±3% ≈
 *     ±145..196 имп/мин) интеграл не сбрасывают.
 *
 * Индикация:
 *   - Стробоскоп — индикатор захвата скорости: плавно (~0.5 с) зажигается
 *     только когда |ошибка| < LED_ERR_THRESHOLD, гаснет при потере
 *     захвата. Пока строб не вспыхнул, метки на диске не подсвечены —
 *     сверять скорость по ним можно только на захваченной скорости.
 *     Плавность реализована ступенчатым изменением длительности импульса
 *     (OCR1B); сама ступенчатость заодно сглаживает дрожание на границе
 *     порога.
 *   - D4 зелёный — захват (дублирует строб на панели), D5 жёлтый —
 *     отклонение. Крайние положения trim: <50 — строб и LED выключены,
 *     >973 — строб разрешён, панельные LED выключены.
 *
 * Распиновка:
 *   Датчик:      оптопара D2 (INT0, спад) Фотодиод ФД-263-01 анодом на землю
 *   Мотор:       ШИМ D3 → MOSFET IRL540 → сток на RC 15 Ом / 100 мкФ на землю
 *   Кнопка:      D7, LOW = 45 об/мин, HIGH = 33 об/мин
 *   Стробоскоп:  D10, 100 Гц, импульс 0..1.5 мс (Timer1 CTC, prescaler 8;
 *                длительность импульса OCR1B — её ведёт плавное зажигание)
 *   Подстройка:  A0, ±3% (края диапазона: <50 — стробоскоп+LED выкл,
 *                >973 — стробоскоп включен, LED выкл)
 *   Индикация:   D4 зелёный — захват, D5 жёлтый — отклонение
 *
 * Отладка (UART 115200, раз в 500 мс):
 *   PWM        текущая ШИМ 0..255 (после ограничителя)
 *   freq       измеренная частота вала, имп/мин
 *   setpoint   рабочая уставка (цель × trim), имп/мин
 *   trimRaw    положение потенциометра, 0..1023
 *   integral   вклад интегратора, ед.ШИМ; в норме плато ~35 на 33-й
 *              и ~50 на 45-й, рост без плато — неверная настройка
 *   error      setpoint - freq, имп/мин
 *
 * License: Apache-2.0
 */

#define DEBUG_UART 0   // 1 — телеметрия в Serial (115200), 0 — без вывода
#define USE_TRIM 1

// --- Пины ---
#define OPTO_PIN     2
#define MOTOR_PIN    3
#define BUTTON_PIN   7
#define STROBE_PIN  10
#define TRIM_PIN    A0

// --- LED (порт D, прямая запись — быстрое переключение без digitalWrite) ---
#define LED_GREEN_PIN  PD4
#define LED_YELLOW_PIN PD5
#define LED_GREEN_ON()   (PORTD |=  (1 << LED_GREEN_PIN))
#define LED_GREEN_OFF()  (PORTD &= ~(1 << LED_GREEN_PIN))
#define LED_YELLOW_ON()  (PORTD |=  (1 << LED_YELLOW_PIN))
#define LED_YELLOW_OFF() (PORTD &= ~(1 << LED_YELLOW_PIN))

// --- Стробоскоп ---
// Timer1 CTC, prescaler 8: OCR1A = 19999 → период 10 мс → 100 Гц.
// Длительность импульса задаёт OCR1B, максимум STROBE_PULSE = 3000
// тиков (счётчик 2 МГц) = 1.5 мс. Плавное зажигание: OCR1B ступенями
// идёт от 0 к STROBE_PULSE и обратно — яркость строба ~ скважности.
const uint16_t STROBE_WRAP  = 19999;
const uint16_t STROBE_PULSE = 3000;
const uint16_t STROBE_FADE_STEP = 150;  // ступень уровня: 3000/150 = 20 ступеней
const uint16_t STROBE_FADE_MS   = 25;   // мс на ступень: 20×25 = 0.5 с полной шкалы
volatile uint16_t strobeLevel = 0;      // текущая длительность импульса, тики 2 МГц
unsigned long strobeStepMs = 0;

// --- Уставки (имп/мин вала двигателя; подобраны по стробоскопу) ---
const float TARGET_33 = 4819.0;
const float TARGET_45 = 6520.8;

// --- ПИ-регулятор ---
const float KP_NORMAL  = 3.5;    // ед.ШИМ на 1 imp/min ошибки
const float KI_PWM     = 0.3;    // скорость интегрирования, (ед.ШИМ/с)/imp [0.2–0.6]
const float I_CLAMP    = 80.0;   // предел вклада интеграла, ед.ШИМ (нагрузка ~35 на 33-й, ~56 на 45-й)
const float GATE_I     = 150.0;  // |ошибка| больше — разгон/выбег, интеграл заморожен
float integralPWM = 0.0;         // вклад интеграла, ед.ШИМ
unsigned long lastPidUs = 0;

// --- Выход ---
const int   MIN_PWM  = 0;        // нижний порог ШИМ при вращении (0 = защита от остановки выключена)
const float FREQ_MIN = 100.0;
const int   MAX_SLEW = 2;        // макс. изменение ШИМ за один импульс датчика
const int   ACCEL_PWM_CAP = 200; // потолок ШИМ в разгоне, убирает выброс +9% при 33->45 (0 = выключить)
int prevPWM = 0;

// --- Смена уставки ---
const float SETPOINT_DELTA_THRESHOLD = 500.0;  // сброс интеграла только при 33<->45
double setpoint     = TARGET_33;
double lastSetpoint = 0;

// --- Измерение периода ---
volatile unsigned long lastPulseTime = 0;
volatile unsigned long pulsePeriod   = 0;
volatile bool          newPulse      = false;

double currentFreq = 0;

// --- Подстройка потенциометром ---
#if USE_TRIM
const float TRIM_RANGE  = 0.03;      // ±3%
const float TRIM_CENTER = 512.0;
const int   TRIM_LOW    = 50;        // ниже — строб и LED выключены
const int   TRIM_HIGH   = 973;       // выше — строб по захвату, LED выключены
const unsigned int TRIM_PERIOD = 500;  // опрос раз в 500 проходов loop()

float trimFactor = 1.0;
int   trimRaw    = 512;
bool  strobeOn   = true;             // строб разрешён (крайние положения trim его запрещают)
bool  ledOn      = true;
unsigned int trimCounter = 0;
#else
bool strobeOn = true;
bool ledOn    = true;
#endif

// --- Индикация ---
const long LED_ERR_THRESHOLD = 80;   // порог захвата: |ошибка| меньше — строб и зелёный LED
unsigned int ledCounter = 0;
const unsigned int LED_PERIOD = 500; // обновление LED раз в 500 проходов loop()

// --- UART ---
#if DEBUG_UART
unsigned long lastPrint = 0;
const unsigned long PRINT_PERIOD = 500;
#endif

// ============================================================================
// Инициализация
// ============================================================================
void setup() {
  pinMode(OPTO_PIN,   INPUT_PULLUP);
  pinMode(MOTOR_PIN,  OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(STROBE_PIN, OUTPUT);

#if USE_TRIM
  pinMode(TRIM_PIN, INPUT);
#endif

  DDRD |= (1 << LED_GREEN_PIN) | (1 << LED_YELLOW_PIN);
  LED_GREEN_OFF();
  LED_YELLOW_OFF();

  attachInterrupt(digitalPinToInterrupt(OPTO_PIN), opto_ISR, FALLING);

  // Начальный толчок мотора: ШИМ обновляется только по импульсам датчика,
  // поэтому стоящий мотор без толчка не запустится никогда. Если мотор
  // не схватывается — поднять до 100–120.
  prevPWM = 120;
  analogWrite(MOTOR_PIN, prevPWM);

  digitalWrite(STROBE_PIN, LOW);   // строб стартует погашенным, ведёт его strobeUpdate()

  // Timer1: стробоскоп 100 Гц, CTC, prescaler 8
  // OCR1A = 19999 → период 10 мс → 100 Гц; OCR1B = длительность импульса
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);
  OCR1A  = STROBE_WRAP;
  OCR1B  = STROBE_PULSE;
  TCNT1  = 0;
  TIMSK1 |= (1 << OCIE1A) | (1 << OCIE1B);
  interrupts();

#if DEBUG_UART
  Serial.begin(115200);
#endif
}

// ============================================================================
// Основной цикл
// ============================================================================
void loop() {

  // 1. Опрос потенциометра (раз в TRIM_PERIOD проходов). Здесь задаётся
  //    только РАЗРЕШЕНИЕ строба и LED — сам выход ведёт strobeUpdate().
#if USE_TRIM
  if (++trimCounter >= TRIM_PERIOD) {
    trimCounter = 0;
    trimRaw = analogRead(TRIM_PIN);

    if (trimRaw < TRIM_LOW) {
      strobeOn = false;                  // строб запрещён целиком
      ledOn    = false;
      trimFactor = 1.0;
    } else if (trimRaw > TRIM_HIGH) {
      strobeOn = true;                   // строб разрешён (по захвату)
      ledOn    = false;                  // панельные LED погашены
      trimFactor = 1.0;
    } else {
      strobeOn = true;
      ledOn    = true;
      trimFactor = 1.0 + ((trimRaw - TRIM_CENTER) / 512.0) * TRIM_RANGE;
    }
  }
#endif

  // 2. Уставка с учётом кнопки и подстройки
#if USE_TRIM
  float targetBase = (digitalRead(BUTTON_PIN) == LOW) ? TARGET_45 : TARGET_33;
  setpoint = targetBase * trimFactor;
#else
  setpoint = (digitalRead(BUTTON_PIN) == LOW) ? TARGET_45 : TARGET_33;
#endif

  // 3. Смена уставки 33<->45 — сброс интеграла.
  //    Порог 500: trim-подстройка (±3% = до ±196) интеграл не сбрасывает.
  {
    float d = setpoint - lastSetpoint;
    if (d < 0) d = -d;
    if (d > SETPOINT_DELTA_THRESHOLD) integralPWM = 0.0;
    lastSetpoint = setpoint;
  }

  // 4. Обработка импульса таходатчика. ПИ вызывается ТОЛЬКО здесь —
  //    синхронно с частотой поступления информации о скорости.
  if (newPulse) {
    noInterrupts();
    unsigned long period = pulsePeriod;
    newPulse = false;
    interrupts();

    if (period > 0) {
      unsigned long nowUs = micros();
      float dt = (nowUs - lastPidUs) * 0.000001;   // реальное время с прошлого такта
      lastPidUs = nowUs;
      if (dt <= 0.0 || dt > 0.5) dt = 0.0125;      // пауза/рестарт/первый такт

      currentFreq = 60000000.0 / period;
      float error = setpoint - currentFreq;

      // Интеграл: только в рабочей зоне, реальный dt, зажат в ед. ШИМ.
      // В разгоне (ошибка >> 0) и на выбеге (<< 0) — заморожен.
      if (error > -GATE_I && error < GATE_I) {
        integralPWM += KI_PWM * error * dt;
        if (integralPWM >  I_CLAMP) integralPWM =  I_CLAMP;
        if (integralPWM < -I_CLAMP) integralPWM = -I_CLAMP;
      }

      float pwmF = KP_NORMAL * error + integralPWM;
      int motorPWM = (int)(pwmF + (pwmF >= 0 ? 0.5 : -0.5));
      if (motorPWM < 0)   motorPWM = 0;
      if (motorPWM > 255) motorPWM = 255;

      // Потолок в разгоне — без него перелёт скорости при 33->45 (+9%)
      if (ACCEL_PWM_CAP > 0 && error > GATE_I && motorPWM > ACCEL_PWM_CAP) {
        motorPWM = ACCEL_PWM_CAP;
      }

      // Минимальный ШИМ при вращении (защита от остановки)
      if (currentFreq > FREQ_MIN && motorPWM < MIN_PWM) motorPWM = MIN_PWM;

      // Ограничение скорости изменения ШИМ — основной сглаживатель выхода
      if (motorPWM > prevPWM + MAX_SLEW) motorPWM = prevPWM + MAX_SLEW;
      if (motorPWM < prevPWM - MAX_SLEW) motorPWM = prevPWM - MAX_SLEW;
      prevPWM = motorPWM;

      analogWrite(MOTOR_PIN, motorPWM);
    }
  }

  // 5. Таймаут: импульсов нет дольше 1 с — считаем мотор стоящим.
  //    lastPulseTime читаем атомарно (32 бита, обновляется в ISR).
  {
    noInterrupts();
    unsigned long lpt = lastPulseTime;
    interrupts();
    if (micros() - lpt > 1000000UL) currentFreq = 0;
  }

  // 6. LED-индикация
  if (ledOn) {
    if (++ledCounter >= LED_PERIOD) {
      ledCounter = 0;
      updateLed();
    }
  } else {
    LED_GREEN_OFF();
    LED_YELLOW_OFF();
    ledCounter = 0;
  }

  // 7. Стробоскоп — индикатор захвата. Вызывается каждый проход:
  //    темп изменения ограничен внутри (STROBE_FADE_MS на ступень).
  strobeUpdate();

  // 8. Отладочный вывод
#if DEBUG_UART
  if (millis() - lastPrint >= PRINT_PERIOD) {
    lastPrint = millis();

    static bool headerPrinted = false;
    if (!headerPrinted) {
      Serial.println(F("PWM\tfreq\tsetpoint\ttrimRaw\tintegral\terror"));
      headerPrinted = true;
    }

    Serial.print(prevPWM);           Serial.print('\t');
    Serial.print(currentFreq, 1);    Serial.print('\t');
    Serial.print(setpoint, 1);       Serial.print('\t');
#if USE_TRIM
    Serial.print(trimRaw);
#else
    Serial.print(0);
#endif
    Serial.print('\t');
    Serial.print(integralPWM, 1);
    Serial.print('\t');
    Serial.println(setpoint - currentFreq, 1);
  }
#endif
}

// ============================================================================
// Прерывания
// ============================================================================

// Timer1 Compare A — начало импульса стробоскопа. strobeLevel == 0 —
// индикатор погашен, выход не поднимаем.
ISR(TIMER1_COMPA_vect) {
  if (strobeLevel != 0) {
    PORTB |= (1 << PB2);
  }
}

// Timer1 Compare B — конец импульса (длительность OCR1B ведёт strobeUpdate)
ISR(TIMER1_COMPB_vect) {
  PORTB &= ~(1 << PB2);
}

// ============================================================================
// Вспомогательные функции
// ============================================================================

// Скорость захвачена: уставка осмысленна и |ошибка| меньше порога.
// Единый источник истины для зелёного LED и для стробоскопа.
bool speedCaptured() {
  if (setpoint < 100.0) return false;
  long diff = (long)currentFreq - (long)setpoint;
  if (diff < 0) diff = -diff;
  return diff < LED_ERR_THRESHOLD;
}

// Зелёный LED — скорость захвачена, жёлтый — отклонение
void updateLed() {
  if (setpoint < 100.0) {
    LED_GREEN_OFF();
    LED_YELLOW_OFF();
    return;
  }
  if (speedCaptured()) {
    LED_GREEN_ON();
    LED_YELLOW_OFF();
  } else {
    LED_GREEN_OFF();
    LED_YELLOW_ON();
  }
}

// Стробоскоп — индикатор захвата: цель = полная длительность импульса,
// пока (строб разрешён trim И скорость захвачена), иначе 0. Уровень
// движется к цели ступенями STROBE_FADE_STEP раз в STROBE_FADE_MS
// (~0.5 с на всю шкалу) — плавное зажигание и гашение.
void strobeUpdate() {
  uint16_t goal = (strobeOn && speedCaptured()) ? STROBE_PULSE : 0;
  if (strobeLevel == goal) return;

  unsigned long now = millis();
  if (now - strobeStepMs < STROBE_FADE_MS) return;
  strobeStepMs = now;

  if (strobeLevel < goal) {
    strobeLevel += STROBE_FADE_STEP;
    if (strobeLevel > goal) strobeLevel = goal;
  } else {
    strobeLevel = (strobeLevel > STROBE_FADE_STEP) ? (uint16_t)(strobeLevel - STROBE_FADE_STEP) : 0;
  }

  noInterrupts();
  OCR1B = strobeLevel;   // новая длительность импульса — со следующего цикла Timer1
  interrupts();
}

// Прерывание таходатчика: измерение периода между фронтами
void opto_ISR() {
  unsigned long now    = micros();
  unsigned long period = now - lastPulseTime;

  // Первый импульс игнорируем (нет предыдущей точки отсчёта),
  // но время сохраняем для следующего измерения.
  if (lastPulseTime != 0 && period > 100 && period < 100000) {
    pulsePeriod = period;
    newPulse    = true;
  }
  lastPulseTime = now;
}
