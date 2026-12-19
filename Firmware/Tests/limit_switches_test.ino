// Standalone Limit Switch Alignment Test (GPIO 13, 14, 15, 16)
const int SW1_PIN = 13;
const int SW2_PIN = 14;
const int SW3_PIN = 15;
const int SW4_PIN = 16;

void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(SW3_PIN, INPUT_PULLUP);
  pinMode(SW4_PIN, INPUT_PULLUP);
  Serial.println("Limit Switch Alignment Test Ready. Press all 4 switches...");
}

void loop() {
  bool sw1 = (digitalRead(SW1_PIN) == LOW);
  bool sw2 = (digitalRead(SW2_PIN) == LOW);
  bool sw3 = (digitalRead(SW3_PIN) == LOW);
  bool sw4 = (digitalRead(SW4_PIN) == LOW);
  bool aligned = (sw1 && sw2 && sw3 && sw4);
  Serial.printf("SW1:%d SW2:%d SW3:%d SW4:%d -> %s\n",
                sw1, sw2, sw3, sw4, aligned ? "ALIGNED (ON)" : "MISALIGNED");
  delay(150);
}
