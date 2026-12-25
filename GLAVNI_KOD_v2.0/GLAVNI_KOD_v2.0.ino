#include <Wire.h>
#include <SPI.h>
#include <GyverOLED.h>
#include <MFRC522.h>
#include <Servo.h>

// ================= ПОДКЛЮЧЕНИЕ =================

#define RFID_SS_PIN   10
#define RFID_RST_PIN  9
#define SERVO_PIN     5

#define ENTRY_TRIG    2
#define ENTRY_ECHO    3

#define EXIT_TRIG     6
#define EXIT_ECHO     7

// ================= НАСТРОЙКИ =================

// Разрешённые карты (4-байтные UID).
const byte UID_SIZE = 4;
const byte ALLOWED_UIDS[][UID_SIZE] = {
  {0xB4, 0xBA, 0xFB, 0x2E},
  // {0x12, 0x34, 0x56, 0x78}, // Можно добавить ещё карты
};
const byte ALLOWED_COUNT = sizeof(ALLOWED_UIDS) / sizeof(ALLOWED_UIDS[0]);

// --- Настройки УЗ-датчиков ---
const int DETECT_ON_CM = 25;              // Машина обнаружена (ближе или равно)
const int DETECT_OFF_CM = 33;             // Машина уехала (дальше или равно) — гистерезис
const int MAX_RANGE_CM = 300;             // Рабочий предел измерения (см)
const unsigned long SONAR_TIMEOUT_US = 20000UL; // ~3.4 м, быстрее чем 30000UL
const unsigned long SONAR_GAP_MS = 40;    // Пауза между замерами датчиков (против перекрёстных помех)

const byte CONFIRM_COUNT = 2;             // Подряд подтверждённых медиан для смены статуса
const byte NO_ECHO_CLEAR_STREAK = 5;      // Сколько подряд "нет эха" считать за свободный путь (~400 мс)
// true  — если перед датчиком открытое пространство (>3 м), отсутствие эха = свободно.
// false — строгий режим (если напротив датчика всегда есть стена/столб).
const bool TREAT_NO_ECHO_AS_CLEAR = true;

// --- Настройки шлагбаума и таймеров ---
const byte OPEN_ANGLE = 90;
const byte CLOSED_ANGLE = 0;
const byte SERVO_STEP_DEG = 2;            // Шаг плавного хода (градусы)
const unsigned long SERVO_STEP_MS = 16;   // Период шага (мс)

const unsigned long CLEAR_DELAY_MS = 800;     // Задержка перед закрытием после освобождения зоны
const unsigned long OPEN_TIMEOUT_MS = 12000;  // Общий тайм-аут ожидания проезда (12 с)
const unsigned long ABANDON_TIMEOUT_MS = 5000;// Закрыть быстрее, если авто сдало назад и не проехало (5 с)

const unsigned long DISPLAY_PERIOD_MS = 180;
const unsigned long MESSAGE_TIME_MS = 2200;

const int NO_ECHO_VAL = 999;

// ================= УСТРОЙСТВА =================

GyverOLED<SSD1306_128x64, OLED_BUFFER> oled(0x3C);
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);
Servo barrier;

// ================= СТРУКТУРЫ И СОСТОЯНИЯ =================

struct SonarSensor {
  byte trigPin;
  byte echoPin;

  int samples[3];
  byte sampleIdx;

  int distanceCm;       // -1 = нет эха (> MAX_RANGE_CM)
  byte noEchoStreak;
  byte onStreak;
  byte offStreak;
  bool present;
  bool echoStuck;
};

enum BarrierState {
  STATE_CLOSED,
  STATE_OPENING,
  STATE_OPEN,
  STATE_PASSING,
  STATE_CLOSING
};

enum Notice {
  NOTICE_NONE,
  NOTICE_GRANTED,
  NOTICE_DENIED,
  NOTICE_NO_CAR
};

SonarSensor entrySensor = {ENTRY_TRIG, ENTRY_ECHO, {NO_ECHO_VAL, NO_ECHO_VAL, NO_ECHO_VAL}, 0, -1, 0, 0, 0, false, false};
SonarSensor exitSensor  = {EXIT_TRIG,  EXIT_ECHO,  {NO_ECHO_VAL, NO_ECHO_VAL, NO_ECHO_VAL}, 0, -1, 0, 0, 0, false, false};

BarrierState state = STATE_CLOSED;
Notice notice = NOTICE_NONE;

byte currentAngle = CLOSED_ANGLE;
byte targetAngle = CLOSED_ANGLE;

bool clearTimerRunning = false;
bool passCompleted = false;
bool pollEntryNext = true;

unsigned long lastSonarAt = 0;
unsigned long lastServoStepAt = 0;
unsigned long openedAt = 0;
unsigned long entryLeftAt = 0;
unsigned long clearAt = 0;
unsigned long lastDisplayAt = 0;
unsigned long noticeAt = 0;

unsigned int passCount = 0;
char lastUidStr[12] = "";

// ================= ВСПОМОГАТЕЛЬНЫЕ =================

int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

void showNotice(Notice newNotice) {
  notice = newNotice;
  noticeAt = millis();
}

// ================= ДАТЧИКИ =================

int pingRawCm(byte trigPin, byte echoPin, bool &stuck) {
  if (digitalRead(echoPin) == HIGH) {
    stuck = true;
    return NO_ECHO_VAL;
  }
  stuck = false;

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, SONAR_TIMEOUT_US);
  if (duration == 0) {
    return NO_ECHO_VAL;
  }

  int cm = (int)(duration / 58UL);
  if (cm < 2 || cm > MAX_RANGE_CM) {
    return NO_ECHO_VAL;
  }
  return cm;
}

void updateSonar(SonarSensor &s) {
  bool stuck = false;
  int raw = pingRawCm(s.trigPin, s.echoPin, stuck);
  s.echoStuck = stuck;

  if (stuck) {
    return;
  }

  s.samples[s.sampleIdx] = raw;
  s.sampleIdx = (s.sampleIdx + 1) % 3;

  int med = median3(s.samples[0], s.samples[1], s.samples[2]);

  if (med == NO_ECHO_VAL) {
    s.distanceCm = -1;
    if (s.noEchoStreak < 255) s.noEchoStreak++;
  } else {
    s.distanceCm = med;
    s.noEchoStreak = 0;
  }

  // Дебаунс + гистерезис присутствия автомобиля
  if (!s.present) {
    if (s.distanceCm > 0 && s.distanceCm <= DETECT_ON_CM) {
      if (s.onStreak < 255) s.onStreak++;
      if (s.onStreak >= CONFIRM_COUNT) {
        s.present = true;
        s.offStreak = 0;
      }
    } else {
      s.onStreak = 0;
    }
  } else {
    bool isOffByDist = (s.distanceCm >= DETECT_OFF_CM);
    bool isOffByNoEcho = (s.distanceCm < 0 && TREAT_NO_ECHO_AS_CLEAR && s.noEchoStreak >= NO_ECHO_CLEAR_STREAK);

    if (isOffByDist || isOffByNoEcho) {
      if (s.offStreak < 255) s.offStreak++;
      if (s.offStreak >= CONFIRM_COUNT) {
        s.present = false;
        s.onStreak = 0;
      }
    } else {
      s.offStreak = 0;
    }
  }
}

void pollSonars() {
  if (millis() - lastSonarAt < SONAR_GAP_MS) {
    return;
  }
  lastSonarAt = millis();

  if (pollEntryNext) {
    updateSonar(entrySensor);
  } else {
    updateSonar(exitSensor);
  }
  pollEntryNext = !pollEntryNext;
}

bool isPassageSafeAndClear() {
  if (entrySensor.echoStuck || exitSensor.echoStuck) {
    return false;
  }
  if (!TREAT_NO_ECHO_AS_CLEAR && (entrySensor.distanceCm < 0 || exitSensor.distanceCm < 0)) {
    return false;
  }
  return !entrySensor.present && !exitSensor.present;
}

// ================= RFID =================

bool cardAllowed() {
  if (rfid.uid.size != UID_SIZE) {
    return false;
  }
  for (byte c = 0; c < ALLOWED_COUNT; c++) {
    bool match = true;
    for (byte i = 0; i < UID_SIZE; i++) {
      if (rfid.uid.uidByte[i] != ALLOWED_UIDS[c][i]) {
        match = false;
        break;
      }
    }
    if (match) return true;
  }
  return false;
}

void formatCardUID() {
  byte pos = 0;
  byte limit = rfid.uid.size < 4 ? rfid.uid.size : 4;
  for (byte i = 0; i < limit; i++) {
    byte b = rfid.uid.uidByte[i];
    byte hi = (b >> 4) & 0x0F;
    byte lo = b & 0x0F;
    lastUidStr[pos++] = hi < 10 ? ('0' + hi) : ('A' + hi - 10);
    lastUidStr[pos++] = lo < 10 ? ('0' + lo) : ('A' + lo - 10);
  }
  lastUidStr[pos] = '\0';
}

// ================= ШЛАГБАУМ =================

void startOpening(bool withNotice) {
  targetAngle = OPEN_ANGLE;
  state = STATE_OPENING;
  clearTimerRunning = false;
  entryLeftAt = 0;
  passCompleted = false;

  if (withNotice) {
    showNotice(NOTICE_GRANTED);
  }
  Serial.println(F("Доступ разрешён. Открытие шлагбаума."));
}

void startClosing() {
  targetAngle = CLOSED_ANGLE;
  state = STATE_CLOSING;
  clearTimerRunning = false;
  Serial.println(F("Закрытие шлагбаума."));
}

unsigned long getRemainingOpenMs() {
  unsigned long elapsedOpen = millis() - openedAt;
  unsigned long remOpen = (elapsedOpen >= OPEN_TIMEOUT_MS) ? 0 : (OPEN_TIMEOUT_MS - elapsedOpen);

  if (entryLeftAt == 0) {
    return remOpen;
  }

  unsigned long elapsedAbandon = millis() - entryLeftAt;
  unsigned long remAbandon = (elapsedAbandon >= ABANDON_TIMEOUT_MS) ? 0 : (ABANDON_TIMEOUT_MS - elapsedAbandon);

  return (remAbandon < remOpen) ? remAbandon : remOpen;
}

void handleCard() {
  if (!rfid.PICC_IsNewCardPresent()) return;
  if (!rfid.PICC_ReadCardSerial()) return;

  formatCardUID();
  Serial.print(F("UID карты: "));
  Serial.println(lastUidStr);

  bool allowed = cardAllowed();

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  if (!allowed) {
    showNotice(NOTICE_DENIED);
    Serial.println(F("Доступ запрещён."));
    return;
  }

  // Если шлагбаум уже закрывался — экстренно открываем обратно
  if (state == STATE_CLOSING) {
    startOpening(true);
    return;
  }

  if (state != STATE_CLOSED) {
    return;
  }

  if (!entrySensor.present) {
    showNotice(NOTICE_NO_CAR);
    Serial.println(F("Карта верная, но машины у въезда нет."));
    return;
  }

  startOpening(true);
}

void updateServo() {
  if (currentAngle == targetAngle) {
    return;
  }
  if (millis() - lastServoStepAt < SERVO_STEP_MS) {
    return;
  }
  lastServoStepAt = millis();

  if (currentAngle < targetAngle) {
    byte diff = targetAngle - currentAngle;
    currentAngle += (diff > SERVO_STEP_DEG) ? SERVO_STEP_DEG : diff;
  } else {
    byte diff = currentAngle - targetAngle;
    currentAngle -= (diff > SERVO_STEP_DEG) ? SERVO_STEP_DEG : diff;
  }
  barrier.write(currentAngle);
}

void updateBarrier() {
  updateServo();

  switch (state) {
    case STATE_CLOSED:
      break;

    case STATE_OPENING:
      if (currentAngle == OPEN_ANGLE) {
        state = STATE_OPEN;
        openedAt = millis();
        entryLeftAt = entrySensor.present ? 0 : millis();
        Serial.println(F("Шлагбаум открыт."));
      }
      break;

    case STATE_OPEN:
      if (exitSensor.present) {
        state = STATE_PASSING;
        passCompleted = true;
        clearTimerRunning = false;
        Serial.println(F("Машина на выезде, ожидаю освобождение."));
        break;
      }

      // Фиксируем момент, когда машина уехала со въезда (или передумала ехать)
      if (!entrySensor.present) {
        if (entryLeftAt == 0) entryLeftAt = millis();
      } else {
        entryLeftAt = 0;
      }

      if (getRemainingOpenMs() == 0 && isPassageSafeAndClear()) {
        if (!clearTimerRunning) {
          clearTimerRunning = true;
          clearAt = millis();
        }
        if (millis() - clearAt >= CLEAR_DELAY_MS) {
          Serial.println(F("Тайм-аут: никто не проехал."));
          startClosing();
        }
      } else {
        clearTimerRunning = false;
      }
      break;

    case STATE_PASSING:
      if (isPassageSafeAndClear()) {
        if (!clearTimerRunning) {
          clearTimerRunning = true;
          clearAt = millis();
        }
        if (millis() - clearAt >= CLEAR_DELAY_MS) {
          startClosing();
        }
      } else {
        clearTimerRunning = false;
      }
      break;

    case STATE_CLOSING:
      // Защита: если во время закрытия в зоне появилась машина — открываем обратно!
      if (entrySensor.present || exitSensor.present) {
        Serial.println(F("Препятствие при закрытии! Повторное открытие."));
        startOpening(false);
        break;
      }
      if (currentAngle == CLOSED_ANGLE) {
        state = STATE_CLOSED;
        if (passCompleted) {
          passCount++;
          passCompleted = false;
        }
        Serial.println(F("Шлагбаум закрыт."));
      }
      break;
  }
}

// ================= ЭКРАН =================

void drawBarrierIcon() {
  // Основание шлагбаума
  oled.rect(2, 23, 6, 28, OLED_FILL);

  if (currentAngle <= CLOSED_ANGLE + 15) {
    oled.fastLineH(24, 6, 22);
    oled.fastLineH(25, 6, 22);
  } else if (currentAngle >= OPEN_ANGLE - 15) {
    oled.fastLineV(4, 13, 23);
    oled.fastLineV(5, 13, 23);
  } else {
    oled.line(5, 24, 18, 15);
    oled.line(6, 24, 19, 15);
  }
}

void drawSensorRow(byte y, const __FlashStringHelper* label, const SonarSensor &s) {
  oled.rect(1, y + 1, 6, y + 6, s.present ? OLED_FILL : OLED_STROKE);
  oled.setCursorXY(10, y);
  oled.print(label);

  oled.setCursorXY(50, y);
  if (s.echoStuck) {
    oled.print(F("ОШИБКА"));
  } else if (s.distanceCm < 0) {
    oled.print(F(">3м   "));
  } else {
    oled.print(s.distanceCm);
    oled.print(F(" см"));
  }

  oled.setCursorXY(96, y);
  if (s.echoStuck) {
    oled.print(F("ПИН!"));
  } else if (s.present) {
    oled.print(F("АВТО"));
  } else {
    oled.print(F("СВОБ"));
  }
}

void updateDisplay() {
  if (millis() - lastDisplayAt < DISPLAY_PERIOD_MS) {
    return;
  }
  lastDisplayAt = millis();

  if (notice != NOTICE_NONE && millis() - noticeAt >= MESSAGE_TIME_MS) {
    notice = NOTICE_NONE;
  }

  oled.clear();
  oled.setScale(1);
  oled.invertText(false);

  // 1. Верхняя шапка (Y: 0..11)
  oled.rect(0, 0, 127, 11, OLED_FILL);
  oled.invertText(true);
  oled.setCursorXY(3, 2);
  oled.print(F("УМНЫЙ ДВОР"));
  oled.setCursorXY(84, 2);
  oled.print(F("Пр:"));
  oled.print(passCount);
  oled.invertText(false);

  // 2. Иконка + статус шлагбаума (Y: 14..28)
  drawBarrierIcon();
  oled.setCursorXY(27, 17);

  unsigned long remMs = 0;
  if (state == STATE_CLOSED) {
    oled.print(F("Статус: ЗАКРЫТ"));
  } else if (state == STATE_OPENING) {
    oled.print(F("Открытие..."));
  } else if (state == STATE_CLOSING) {
    oled.print(F("Закрытие..."));
  } else if (state == STATE_PASSING) {
    oled.print(F("Проезд авто"));
  } else {
    remMs = getRemainingOpenMs();
    if (remMs > 0) {
      byte sec = (byte)((remMs + 999UL) / 1000UL);
      oled.print(F("ОТКРЫТ  ("));
      oled.print(sec);
      oled.print(F(" с)"));
    } else {
      oled.print(F("ОТКРЫТ (занят!)"));
    }
  }

  // 3. Прогресс-бар (Y: 29..31)
  if (state == STATE_OPEN) {
    oled.rect(0, 29, 127, 31, OLED_STROKE);
    byte w = (byte)map((long)remMs, 0L, (long)OPEN_TIMEOUT_MS, 0L, 125L);
    if (w > 0) oled.fastLineH(30, 1, 1 + w);
  } else if (state == STATE_OPENING || state == STATE_CLOSING) {
    oled.rect(0, 29, 127, 31, OLED_STROKE);
    byte w = (byte)map((long)currentAngle, (long)CLOSED_ANGLE, (long)OPEN_ANGLE, 0L, 125L);
    if (w > 0) oled.fastLineH(30, 1, 1 + w);
  }

  // 4. Информационная строка / уведомление (Y: 33..44)
  if (notice == NOTICE_DENIED) {
    oled.rect(0, 33, 127, 44, OLED_FILL);
    oled.invertText(true);
    oled.setCursorXY(4, 35);
    oled.print(F("ОТКАЗ: "));
    oled.print(lastUidStr);
    oled.invertText(false);
  } else if (notice == NOTICE_NO_CAR) {
    oled.rect(0, 33, 127, 44, OLED_FILL);
    oled.invertText(true);
    oled.setCursorXY(12, 35);
    oled.print(F("ПОДЪЕДЬТЕ БЛИЖЕ!"));
    oled.invertText(false);
  } else if (notice == NOTICE_GRANTED) {
    oled.rect(0, 33, 127, 44, OLED_STROKE);
    oled.setCursorXY(15, 35);
    oled.print(F("ДОСТУП РАЗРЕШЕН"));
  } else {
    oled.setCursorXY(2, 35);
    if (entrySensor.echoStuck || exitSensor.echoStuck) {
      oled.print(F("Проверьте датчик!"));
    } else if (state == STATE_CLOSED) {
      if (entrySensor.present) {
        oled.print(F("Приложите карту ->"));
      } else {
        oled.print(F("Ожидание машины..."));
      }
    } else if (state == STATE_OPENING) {
      oled.print(F("Поднимаю стрелу..."));
    } else if (state == STATE_OPEN) {
      if (remMs == 0) {
        oled.print(F("Освободите проезд!"));
      } else {
        oled.print(F("Проезжайте аккуратно"));
      }
    } else if (state == STATE_PASSING) {
      oled.print(F("Жду выезд из зоны"));
    } else {
      oled.print(F("Опускаю стрелу..."));
    }
  }

  // 5. Нижняя панель датчиков (Y: 46..63)
  oled.fastLineH(46, 0, 127);
  drawSensorRow(48, F("Въезд:"), entrySensor);
  drawSensorRow(56, F("Выезд:"), exitSensor);

  oled.update();
}

// ================= ЗАПУСК =================

void setup() {
  Serial.begin(9600);

  pinMode(ENTRY_TRIG, OUTPUT);
  pinMode(ENTRY_ECHO, INPUT);
  pinMode(EXIT_TRIG, OUTPUT);
  pinMode(EXIT_ECHO, INPUT);

  digitalWrite(ENTRY_TRIG, LOW);
  digitalWrite(EXIT_TRIG, LOW);

  SPI.begin();
  rfid.PCD_Init();

  oled.init();
  Wire.setClock(400000L); // Ускоряем обновление экрана по I2C
  oled.clear();
  oled.setScale(1);
  oled.autoPrintln(false);

  oled.setCursorXY(26, 20);
  oled.print(F("УМНЫЙ ДВОР"));
  oled.setCursorXY(16, 36);
  oled.print(F("Запуск системы..."));
  oled.update();

  // Запись угла до attach() убирает рывок при подаче питания
  barrier.write(CLOSED_ANGLE);
  barrier.attach(SERVO_PIN);

  delay(400);

  Serial.println(F("Система готова."));
  Serial.println(F("Поднесите карту для вывода UID."));
}

// ================= ОСНОВНОЙ ЦИКЛ =================

void loop() {
  pollSonars();
  handleCard();
  updateBarrier();
  updateDisplay();
}
