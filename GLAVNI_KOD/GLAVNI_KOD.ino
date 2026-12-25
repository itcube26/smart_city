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

// Разрешённая карта: B4 BA FB 2E.
// Для другой карты замените байты и размер массива.
const byte ALLOWED_UID[] = {0xB4, 0xBA, 0xFB, 0x2E};

const int DETECT_CM = 30;

const byte OPEN_ANGLE = 90;
const byte CLOSED_ANGLE = 0;

const unsigned long CLEAR_DELAY_MS = 700;
const unsigned long OPEN_TIMEOUT_MS = 15000;
const unsigned long DISPLAY_PERIOD_MS = 250;
const unsigned long MESSAGE_TIME_MS = 2500;

// ================= УСТРОЙСТВА =================

// Буфер OLED занимает 1024 байта.
// Текстовые константы ниже хранятся во Flash через F().
GyverOLED<SSD1306_128x64, OLED_BUFFER> oled(0x3C);

MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);
Servo barrier;

// ================= СОСТОЯНИЯ =================

enum BarrierState {
  CLOSED,
  OPEN,
  WAIT_CLEAR
};

enum Notice {
  NOTICE_NONE,
  NOTICE_DENIED,
  NOTICE_NO_CAR
};

BarrierState state = CLOSED;
Notice notice = NOTICE_NONE;

long entryDistance = -1;
long exitDistance = -1;

bool carAtEntry = false;
bool carAtExit = false;

bool clearTimerRunning = false;

unsigned long openedAt = 0;
unsigned long clearAt = 0;
unsigned long lastDisplayAt = 0;
unsigned long noticeAt = 0;

// ================= ДАТЧИКИ =================

long readDistanceCm(byte trigPin, byte echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL);

  if (duration == 0) {
    return -1;
  }

  long cm = duration / 58UL;

  // Рабочий диапазон HC-SR04.
  if (cm < 2 || cm > 400) {
    return -1;
  }

  return cm;
}

bool carPresent(long distance) {
  return distance > 0 && distance < DETECT_CM;
}

bool sensorsValid() {
  return entryDistance > 0 && exitDistance > 0;
}

// ================= RFID =================

bool cardAllowed() {
  if (rfid.uid.size != sizeof(ALLOWED_UID)) {
    return false;
  }

  for (byte i = 0; i < sizeof(ALLOWED_UID); i++) {
    if (rfid.uid.uidByte[i] != ALLOWED_UID[i]) {
      return false;
    }
  }

  return true;
}

void printCardUID() {
  Serial.print(F("UID карты: "));

  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) {
      Serial.print('0');
    }

    Serial.print(rfid.uid.uidByte[i], HEX);
  }

  Serial.println();
}

// ================= ШЛАГБАУМ =================

void openBarrier() {
  barrier.write(OPEN_ANGLE);

  state = OPEN;
  openedAt = millis();

  clearTimerRunning = false;
  notice = NOTICE_NONE;

  Serial.println(F("Доступ разрешён. Шлагбаум открыт."));
}

void closeBarrier() {
  barrier.write(CLOSED_ANGLE);

  state = CLOSED;
  clearTimerRunning = false;

  Serial.println(F("Шлагбаум закрыт."));
}

void showNotice(Notice newNotice) {
  notice = newNotice;
  noticeAt = millis();
}

void handleCard() {
  if (!rfid.PICC_IsNewCardPresent()) {
    return;
  }

  if (!rfid.PICC_ReadCardSerial()) {
    return;
  }

  printCardUID();

  bool allowed = cardAllowed();

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();

  if (!allowed) {
    showNotice(NOTICE_DENIED);
    Serial.println(F("Доступ запрещён."));
    return;
  }

  // Повторная разрешённая карта не перезапускает таймер.
  if (state != CLOSED) {
    return;
  }

  if (!carAtEntry) {
    showNotice(NOTICE_NO_CAR);
    Serial.println(F("Карта верная, но машины у въезда нет."));
    return;
  }

  openBarrier();
}

void updateBarrier() {
  if (state == CLOSED) {
    return;
  }

  if (state == OPEN && carAtExit) {
    state = WAIT_CLEAR;
    clearTimerRunning = false;

    Serial.println(F("Машина проезжает."));
  }

  bool timeoutReached =
    millis() - openedAt >= OPEN_TIMEOUT_MS;

  // До регистрации проезда ждём машину.
  // По тайм-ауту разрешаем закрытие, но только
  // после проверки обоих датчиков.
  bool mayClose =
    state == WAIT_CLEAR ||
    (state == OPEN && timeoutReached);

  if (!mayClose) {
    clearTimerRunning = false;
    return;
  }

  // Не считаем отсутствие эха свободным проездом.
  bool passageClear =
    sensorsValid() && !carAtEntry && !carAtExit;

  if (!passageClear) {
    clearTimerRunning = false;
    return;
  }

  if (!clearTimerRunning) {
    clearTimerRunning = true;
    clearAt = millis();
  }

  if (millis() - clearAt >= CLEAR_DELAY_MS) {
    closeBarrier();
  }
}

// ================= ЭКРАН =================

void printDistance(long distance) {
  if (distance < 0) {
    oled.print(F("---"));
  } else {
    oled.print(distance);
    oled.print(F(" см"));
  }
}

void updateDisplay() {
  if (millis() - lastDisplayAt < DISPLAY_PERIOD_MS) {
    return;
  }

  lastDisplayAt = millis();

  if (notice != NOTICE_NONE &&
      millis() - noticeAt >= MESSAGE_TIME_MS) {
    notice = NOTICE_NONE;
  }

  oled.clear();
  oled.setScale(1);
  oled.invertText(false);

  oled.setCursor(0, 0);
  oled.print(F("УМНЫЙ ДВОР"));

  oled.setCursor(0, 1);

  if (state == CLOSED) {
    oled.print(F("Шлагбаум: закрыт"));
  } else {
    oled.print(F("Шлагбаум: открыт"));
  }

  oled.setCursor(0, 3);

  if (notice == NOTICE_DENIED) {
    oled.print(F("Доступ запрещён"));

  } else if (notice == NOTICE_NO_CAR) {
    oled.print(F("Подъедьте ближе"));

  } else if (!sensorsValid()) {
    oled.print(F("Нет эха датчика"));

  } else if (state == CLOSED) {
    if (carAtEntry) {
      oled.print(F("Приложите карту"));
    } else {
      oled.print(F("Ожидание машины"));
    }

  } else if (state == WAIT_CLEAR) {
    oled.print(F("Машина проезжает"));

  } else if (millis() - openedAt >= OPEN_TIMEOUT_MS) {
    oled.print(F("Жду свободный путь"));

  } else {
    oled.print(F("Проезжайте"));
  }

  oled.setCursor(0, 5);
  oled.print(F("Въезд: "));
  printDistance(entryDistance);

  oled.setCursor(0, 6);
  oled.print(F("Выезд: "));
  printDistance(exitDistance);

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
  oled.clear();
  oled.setScale(1);
  oled.autoPrintln(false);

  oled.setCursor(0, 0);
  oled.print(F("УМНЫЙ ДВОР"));

  oled.setCursor(0, 2);
  oled.print(F("Запуск системы..."));

  oled.update();

  barrier.attach(SERVO_PIN);
  barrier.write(CLOSED_ANGLE);

  delay(500);

  Serial.println(F("Система готова."));
  Serial.println(F("Поднесите карту для вывода UID."));
}

// ================= ОСНОВНОЙ ЦИКЛ =================

void loop() {
  entryDistance = readDistanceCm(ENTRY_TRIG, ENTRY_ECHO);

  // Разносим измерения, чтобы уменьшить взаимные помехи.
  delay(35);

  exitDistance = readDistanceCm(EXIT_TRIG, EXIT_ECHO);

  carAtEntry = carPresent(entryDistance);
  carAtExit = carPresent(exitDistance);

  handleCard();
  updateBarrier();
  updateDisplay();

  delay(35);
}