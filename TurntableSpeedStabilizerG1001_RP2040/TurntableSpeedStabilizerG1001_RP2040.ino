/*
 * Стабилизатор скорости вращения диска ЭПУ Unitra G1001 — Raspberry Pi Pico (RP2040)
 * ===================================================================================
 *
 * Аппаратная часть:
 *   - Фотодиод ФД-263-01 (анодом на землю, экранированным проводом, подтяжка внутри RP2040)
 *     и белый светодиод через резистор 200 Ом на 5 В.
 *   - ШИМ мотора 50 кГц: пульсации тока сглаживает собственная индуктивность
 *     двигателя — внешний RC-фильтр не нужен.
 *     Схема ключа: GP15 → затвор IRL540 (150 Ом последовательно, 7.5 кОм на землю),
 *     сток → мотор, исток → GND. Обратный диод 1N5819 параллельно мотору.
 *   - Стробоскоп: аппаратный ШИМ RP2040, 100 Гц, длительность импульса 0..1.5 мс
 *     (плавное зажигание индикатора). GP13 → затвор IRL540 (через 150 Ом, 7.5 кОм на землю),
 *     исток → GND, со стока на каждую пару светодиодов резистор 10 Ом, светодиоды анодом на 5 В.
 *   - Питание силовой части: 5 В (блокировочные конденсаторы 2 × 100 мкФ у мотора
 *     и у стробоскопа). Потенциометр подстройки подключается верхним выводом 
 *     обязательно к 3.3 В на плате RP2040. Автостоп в разрыв питания 5 В и Vin RP2040.
 *
 * Настройка Arduino IDE:
 *   - Ядро: Raspberry Pi Pico / RP2040 by Earle F. Philhower
 *     (https://github.com/earlephilhower/arduino-pico)
 *   - Плата: Generic RP2040
 *   - Boot Stage 2: W25Q080 QSPI /2
 *   - Flash Size: 16MB (no FS) или по объёму флеш-памяти платы
 *   - Телеметрия: USB CDC, 115200 бод (активируется при наличии сигнала DTR от терминала)
 *
 * Назначение и принцип работы:
 *   - Удерживает скорость диска 33⅓ и 45 об/мин при изменении нагрузки.
 *   - Скорость измеряется оптопарой на валу двигателя (6 шторок).
 *   - Такт регулирования синхронен с импульсами таходатчика (~80.4 Гц на 33⅓,
 *     ~108.8 Гц на 45). Период измеряется через micros(), пересчитывается в имп/мин,
 *     ПИ-регулятор обновляет скважность ШИМ (0..255).
 *   - Плавность хода обеспечивают инерция тяжёлого диска, индуктивность обмоток
 *     двигателя на 50 кГц и ограничитель скорости нарастания ШИМ (MAX_SLEW).
 *   - Интегратор работает только в зоне захвата |ошибка| < GATE_I с реальным dt
 *     и ограничен в единицах ШИМ (I_CLAMP). При разгоне 33→45 выход ограничен
 *     потолком ACCEL_PWM_CAP для устранения перерегулирования.
 *
 * Индикация:
 *   - Стробоскоп (GP13): плавно (~0.5 с) зажигается при |ошибка| < LED_ERR_THRESHOLD,
 *     гаснет при потере захвата скорости.
 *   - GP5 (зелёный): скорость захвачена; GP6 (жёлтый): отклонение скорости. Можно не ставить.
 *   - Крайние положения trim-потенциометра: < 50 — стробоскоп и LED (захват) отключены;
 *     > 973 — стробоскоп работает, LED (захват) отключены.
 *
 * Распиновка (GPn — номер GPIO, в скобках — физический контакт RP2040):
 *   Датчик оборотов: оптопара GP2 (4), прерывание по спаду
 *   Мотор:           ШИМ GP15 (20), 50 кГц -> затвор IRL540
 *   Кнопка 33/45:    GP4 (6), LOW = 45 об/мин, HIGH = 33 1/3 об/мин
 *   Стробоскоп:      GP13 (17), 100 Гц, импульс 0..1.5 мс
 *   Подстройка ±3%:  GP26 / A0 (31) — средний вывод потенциометра (крайние на 3V3 и GND)
 *   Индикация:       GP5 зелёный (7) — захват, GP6 жёлтый (8) — отклонение
 *   Питание:         5 В на Vin и GND (38)
 *   Питание логики:  внутреннее 3V3 OUT (36) и GND (3, 38)
 *   Примечание для клонов типа YD-RP2040: перемычка VREF на плате должна быть запаяна.
 *
 * Формат телеметрии (USB 115200, каждые 500 мс при активном DTR):
 *   PWM       текущий ШИМ 0..255
 *   freq      измеренная частота вала, имп/мин
 *   setpoint  рабочая уставка (цель * trim), имп/мин
 *   trimRaw   значение АЦП потенциометра, 0..1023
 *   integral  вклад интегратора, ед. ШИМ (~112 на 33 1/3 и ~140 на 45 об/мин)
 *   error     ошибка регулирования (setpoint - freq), имп/мин
 *
 * License: Apache-2.0
 */

#include <hardware/pwm.h>
#include <hardware/clocks.h>

#define DEBUG_UART 1
#define USE_TRIM   1

#define OPTO_PIN        2
#define BUTTON_PIN      4
#define LED_GREEN_PIN   5
#define LED_YELLOW_PIN  6
#define STROBE_PIN     13
#define MOTOR_PIN      15
#define TRIM_PIN       26

#define LED_GREEN_ON()   digitalWrite(LED_GREEN_PIN, HIGH)
#define LED_GREEN_OFF()  digitalWrite(LED_GREEN_PIN, LOW)
#define LED_YELLOW_ON()  digitalWrite(LED_YELLOW_PIN, HIGH)
#define LED_YELLOW_OFF() digitalWrite(LED_YELLOW_PIN, LOW)

const uint32_t MOTOR_PWM_FREQ = 50000;

const float    STROBE_COUNTER_HZ = 2000000.0f;
const uint16_t STROBE_WRAP       = 19999;
const uint16_t STROBE_PULSE      = 3000;
const uint16_t STROBE_FADE_STEP  = 150;
const uint16_t STROBE_FADE_MS    = 25;
uint16_t strobeLevel = 0;
unsigned long strobeStepMs = 0;

const float TARGET_33 = 4823.1f;
const float TARGET_45 = 6526.3f;

const float KP_NORMAL = 1.6f;
const float KI_PWM    = 0.4f;
const float I_CLAMP   = 190.0f;
const float GATE_I    = 150.0f;
float integralPWM = 0.0f;
unsigned long lastPidUs = 0;

const int   MIN_PWM       = 0;
const float FREQ_MIN      = 100.0f;
const int   MAX_SLEW      = 2;
const int   ACCEL_PWM_CAP = 200;
int prevPWM = 0;

const float SETPOINT_DELTA_THRESHOLD = 500.0f;
double setpoint     = TARGET_33;
double lastSetpoint = 0.0;

volatile unsigned long lastPulseTime = 0;
volatile unsigned long pulsePeriod   = 0;
volatile bool          newPulse      = false;
double currentFreq = 0.0;

#if USE_TRIM
const float TRIM_RANGE         = 0.03f;
const float TRIM_CENTER        = 512.0f;
const int   TRIM_LOW           = 50;
const int   TRIM_HIGH          = 973;
const unsigned int TRIM_PERIOD = 500;

float trimFactor = 1.0f;
int   trimRaw    = 512;
bool  strobeOn   = true;
bool  ledOn      = true;
unsigned int trimCounter = 0;
#else
bool strobeOn = true;
bool ledOn    = true;
#endif

const long LED_ERR_THRESHOLD  = 80;
const unsigned int LED_PERIOD = 500;
unsigned int ledCounter = 0;

#if DEBUG_UART
unsigned long lastPrint = 0;
const unsigned long PRINT_PERIOD = 500;
#endif

bool speedCaptured();
void updateLed();
void strobeUpdate();
void opto_ISR();

void setup() {
  pinMode(OPTO_PIN,       INPUT_PULLUP);
  pinMode(MOTOR_PIN,      OUTPUT);
  pinMode(BUTTON_PIN,     INPUT_PULLUP);
  pinMode(LED_GREEN_PIN,  OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  LED_GREEN_OFF();
  LED_YELLOW_OFF();

  attachInterrupt(digitalPinToInterrupt(OPTO_PIN), opto_ISR, FALLING);

  analogWriteResolution(8);
  analogWriteFreq(MOTOR_PWM_FREQ);
  prevPWM = 110;
  analogWrite(MOTOR_PIN, prevPWM);

  gpio_set_function(STROBE_PIN, GPIO_FUNC_PWM);
  pwm_config cfg = pwm_get_default_config();
  pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / STROBE_COUNTER_HZ);
  pwm_config_set_wrap(&cfg, STROBE_WRAP);
  pwm_set_gpio_level(STROBE_PIN, 0);
  pwm_init(pwm_gpio_to_slice_num(STROBE_PIN), &cfg, true);

#if DEBUG_UART
  Serial.begin(115200);
#endif
}
void loop() {
#if USE_TRIM
  if (++trimCounter >= TRIM_PERIOD) {
    trimCounter = 0;

    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) {
      sum += analogRead(TRIM_PIN);
    }
    trimRaw = sum >> 3;

    if (trimRaw < TRIM_LOW) {
      strobeOn   = false;
      ledOn      = false;
      trimFactor = 1.0f;
    } else if (trimRaw > TRIM_HIGH) {
      strobeOn   = true;
      ledOn      = false;
      trimFactor = 1.0f;
    } else {
      strobeOn   = true;
      ledOn      = true;
      trimFactor = 1.0f + ((trimRaw - TRIM_CENTER) / 512.0f) * TRIM_RANGE;
    }
  }
#endif

#if USE_TRIM
  float targetBase = (digitalRead(BUTTON_PIN) == LOW) ? TARGET_45 : TARGET_33;
  setpoint = targetBase * trimFactor;
#else
  setpoint = (digitalRead(BUTTON_PIN) == LOW) ? TARGET_45 : TARGET_33;
#endif

  {
    float d = setpoint - lastSetpoint;
    if (d < 0.0f) d = -d;
    if (d > SETPOINT_DELTA_THRESHOLD) integralPWM = 0.0f;
    lastSetpoint = setpoint;
  }

  if (newPulse) {
    noInterrupts();
    unsigned long period = pulsePeriod;
    newPulse = false;
    interrupts();

    if (period > 0) {
      unsigned long nowUs = micros();
      float dt = (nowUs - lastPidUs) * 0.000001f;
      lastPidUs = nowUs;
      if (dt <= 0.0f || dt > 0.5f) dt = 0.0125f;

      currentFreq = 60000000.0 / period;
      float error = setpoint - currentFreq;

      if (error > -GATE_I && error < GATE_I) {
        integralPWM += KI_PWM * error * dt;
        if (integralPWM >  I_CLAMP) integralPWM =  I_CLAMP;
        if (integralPWM < -I_CLAMP) integralPWM = -I_CLAMP;
      }

      float pwmF = KP_NORMAL * error + integralPWM;
      int motorPWM = (int)(pwmF + (pwmF >= 0.0f ? 0.5f : -0.5f));
      if (motorPWM < 0)   motorPWM = 0;
      if (motorPWM > 255) motorPWM = 255;

      if (ACCEL_PWM_CAP > 0 && error > GATE_I && motorPWM > ACCEL_PWM_CAP) {
        motorPWM = ACCEL_PWM_CAP;
      }

      if (currentFreq > FREQ_MIN && motorPWM < MIN_PWM) motorPWM = MIN_PWM;

      if (motorPWM > prevPWM + MAX_SLEW) motorPWM = prevPWM + MAX_SLEW;
      if (motorPWM < prevPWM - MAX_SLEW) motorPWM = prevPWM - MAX_SLEW;
      prevPWM = motorPWM;

      analogWrite(MOTOR_PIN, motorPWM);
    }
  }

  {
    noInterrupts();
    unsigned long lpt = lastPulseTime;
    interrupts();
    if (micros() - lpt > 1000000UL) currentFreq = 0.0;
  }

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

  strobeUpdate();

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

bool speedCaptured() {
  if (setpoint < 100.0) return false;
  long diff = (long)currentFreq - (long)setpoint;
  if (diff < 0) diff = -diff;
  return diff < LED_ERR_THRESHOLD;
}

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

  pwm_set_gpio_level(STROBE_PIN, strobeLevel);
}

void opto_ISR() {
  unsigned long now    = micros();
  unsigned long period = now - lastPulseTime;

  if (lastPulseTime != 0 && period > 100 && period < 100000) {
    pulsePeriod = period;
    newPulse    = true;
  }
  lastPulseTime = now;
}
