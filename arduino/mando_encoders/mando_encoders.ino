// Programa de l'Arduino Mega del mando. Llegeix 6 encoders de quadratura (un per eix del
// mando) i envia els resultats pel port USB a 115200 bauds, cada 100 ms, amb el format
// "E1: n  E2: n  E3: n  E4: n  E5: n  E6: n". El Ventuno (mando_bridge.py) ho reenvia al
// Mac, que ho interpreta a mando_service.py.

// Comptadors d'encoder. Són volatile perquè es modifiquen dins d'una interrupció.
volatile long pos1 = 0;
volatile long pos2 = 0;
volatile long pos3 = 0;
volatile long pos4 = 0;
volatile long pos5 = 0;
volatile long pos6 = 0;

// Pins: el canal A de cada encoder va a un pin amb interrupció (2, 3, 21, 20, 19 i 18) i
// el canal B a un pin normal (22 a 27).
const byte pinA1 = 2;
const byte pinA2 = 3;
const byte pinA3 = 21;
const byte pinA4 = 20;
const byte pinA5 = 19;
const byte pinA6 = 18;

const byte pinB1 = 22;
const byte pinB2 = 23;
const byte pinB3 = 24;
const byte pinB4 = 25;
const byte pinB5 = 26;
const byte pinB6 = 27;

// Només mirem el canal A. Té 600 ranures per volta i el mateix forat es pot comptar
// dues vegades (quan comença el forat i quan acaba). Així que cada volta són 1200 comptadors.
// B només serveix per saber el sentit de gir.
void encoderISR1() {
  if (digitalRead(pinB1) == digitalRead(pinA1)) pos1++;
  else pos1--;
}
void encoderISR2() {
  if (digitalRead(pinB2) == digitalRead(pinA2)) pos2++;
  else pos2--;
}
void encoderISR3() {
  if (digitalRead(pinB3) == digitalRead(pinA3)) pos3++;
  else pos3--;
}
void encoderISR4() {
  if (digitalRead(pinB4) == digitalRead(pinA4)) pos4++;
  else pos4--;
}
void encoderISR5() {
  if (digitalRead(pinB5) == digitalRead(pinA5)) pos5++;
  else pos5--;
}
void encoderISR6() {
  if (digitalRead(pinB6) == digitalRead(pinA6)) pos6++;
  else pos6--;
}

// Obre el port sèrie, posa tots els pins amb pull-up intern i enllaça cada interrupció amb
// el seu pin A (mode CHANGE: tant si puja com si baixa).
void setup() {
  Serial.begin(115200);
  pinMode(pinA1, INPUT_PULLUP);
  pinMode(pinB1, INPUT_PULLUP);
  pinMode(pinA2, INPUT_PULLUP);
  pinMode(pinB2, INPUT_PULLUP);
  pinMode(pinA3, INPUT_PULLUP);
  pinMode(pinB3, INPUT_PULLUP);
  pinMode(pinA4, INPUT_PULLUP);
  pinMode(pinB4, INPUT_PULLUP);
  pinMode(pinA5, INPUT_PULLUP);
  pinMode(pinB5, INPUT_PULLUP);
  pinMode(pinA6, INPUT_PULLUP);
  pinMode(pinB6, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pinA1), encoderISR1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinA2), encoderISR2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinA3), encoderISR3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinA4), encoderISR4, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinA5), encoderISR5, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinA6), encoderISR6, CHANGE);
}

// Bucle cada 100 ms amb print de tots els comptadors.
void loop() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 100) {
    lastPrint = millis();
    noInterrupts();
    long e1 = pos1;
    long e2 = pos2;
    long e3 = pos3;
    long e4 = pos4;
    long e5 = pos5;
    long e6 = pos6;
    interrupts();
    Serial.print("E1: "); Serial.print(e1);
    Serial.print("  E2: "); Serial.print(e2);
    Serial.print("  E3: "); Serial.print(e3);
    Serial.print("  E4: "); Serial.print(e4);
    Serial.print("  E5: "); Serial.print(e5);
    Serial.print("  E6: "); Serial.println(e6);
  }
}
