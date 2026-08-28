/*
  RFID-Based Automated Guided Vehicle (AGV) with Obstacle Avoidance
  ------------------------------------------------------------------
  Reads commands from an RFID reader (via Serial) to navigate a fixed
  path (forward / left / right / stop / wait), while continuously
  checking an HC-SR04 ultrasonic sensor for obstacles ahead. Status is
  shown on a 16x2 LCD.

  Hardware: Arduino Uno / ATmega32, L293D or L298N motor driver,
  HC-SR04 ultrasonic sensor, RFID reader module, 16x2 LCD (parallel).

  Note: replace the placeholder RFID tag IDs below with the IDs of
  your own tags before use.
*/

#include <LiquidCrystal.h>

#define ML1 2
#define ML2 3
#define MR1 11
#define MR2 10
#define TRIG A5
#define ECHO A4
#define START A0

#define STOP  0
#define LEFT  1
#define RIGHT 2
#define WAIT  3

LiquidCrystal lcd(9, 8, 7, 6, 5, 4);

int dist, cmd = -1, timer = 0;
char tag[13];

int ultrasonic() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long t = pulseIn(ECHO, HIGH);
  return t * 0.034 / 2;
}

void stopM() {
  digitalWrite(ML1, 0);
  digitalWrite(ML2, 0);
  digitalWrite(MR1, 0);
  digitalWrite(MR2, 0);
}

void forward() {
  digitalWrite(ML1, 1);
  digitalWrite(ML2, 0);
  digitalWrite(MR1, 1);
  digitalWrite(MR2, 0);
}

void left() {
  digitalWrite(ML1, 1);
  digitalWrite(ML2, 0);
  digitalWrite(MR1, 0);
  digitalWrite(MR2, 1);
}

void right() {
  digitalWrite(ML1, 0);
  digitalWrite(ML2, 1);
  digitalWrite(MR1, 1);
  digitalWrite(MR2, 0);
}

void setup() {
  Serial.begin(9600);
  lcd.begin(16, 2);

  pinMode(ML1, OUTPUT);
  pinMode(ML2, OUTPUT);
  pinMode(MR1, OUTPUT);
  pinMode(MR2, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(START, INPUT);

  lcd.print("AGV READY");
}

void loop() {
  dist = ultrasonic();

  if (digitalRead(START)) {
    lcd.clear();
    lcd.print("RUNNING");
    forward();
  }

  if (dist < 30) {
    lcd.clear();
    lcd.print("OBSTACLE");
    stopM();
    return;
  }

  if (Serial.available() > 11) {
    for (int i = 0; i < 12; i++) tag[i] = Serial.read();
    tag[12] = '\0';

    if (!strcmp(tag, "55007FBF8E1B") || !strcmp(tag, "55007FAC9E18")) {
      lcd.clear();
      lcd.print("LEFT");
      left();
      cmd = LEFT;
      timer = 200;
    } else if (!strcmp(tag, "55007C13B08A") || !strcmp(tag, "55007B6481CB")) {
      lcd.clear();
      lcd.print("RIGHT");
      right();
      cmd = RIGHT;
      timer = 200;
    } else if (!strcmp(tag, "55007EED7EB8")) {
      lcd.clear();
      lcd.print("WAIT");
      stopM();
      cmd = WAIT;
    } else if (!strcmp(tag, "55007E867CD1")) {
      lcd.clear();
      lcd.print("STOP");
      stopM();
      cmd = STOP;
    }
  }

  if (timer > 0) {
    timer--;
  } else if (cmd != STOP && cmd != WAIT) {
    forward();
    cmd = -1;
  }
}
