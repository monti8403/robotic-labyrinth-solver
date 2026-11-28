// Durata di ledcWrite a 50 Hz / 16 bit su GPIO25/26 con diverse assegnazioni di canale (servi spenti).
uint32_t dutyDaUs(uint32_t us) { return (us * 65536UL + 10000) / 20000; }
void prova(const char *nome, uint8_t pa, int ca, uint8_t pb, int cb) {
  bool ok = (ca < 0 ? ledcAttach(pa, 50, 16) : ledcAttachChannel(pa, 50, 16, ca)) &&
            (cb < 0 ? ledcAttach(pb, 50, 16) : ledcAttachChannel(pb, 50, 16, cb));
  uint32_t maxa = 0, maxb = 0;
  for (int k = 0; k < 6 && ok; k++) {
    uint32_t t0 = micros(); ok = ledcWrite(pa, dutyDaUs(1500 + 10 * k)) && ok;
    uint32_t t1 = micros(); ok = ledcWrite(pb, dutyDaUs(1500 + 10 * k)) && ok;
    uint32_t t2 = micros();
    maxa = max(maxa, t1 - t0); maxb = max(maxb, t2 - t1);
    delay(7);
  }
  Serial.printf("MIS %s ok=%d max_w(GPIO%u)=%lu max_w(GPIO%u)=%lu us\n", nome, ok, pa, maxa, pb, maxb);
  ledcDetach(pa); ledcDetach(pb);
}
void setup() {
  Serial.begin(115200);
  delay(500);
  prova("auto_25_poi_26", 25, -1, 26, -1);
  prova("auto_26_poi_25", 26, -1, 25, -1);
  prova("ch2_ch4", 25, 2, 26, 4);
  prova("ch8_ch9_LS", 25, 8, 26, 9);
  prova("ch0_ch1_espliciti", 25, 0, 26, 1);
  for (uint8_t p : {25, 26}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.println("MIS fine, GPIO LOW");
}
void loop() {}
