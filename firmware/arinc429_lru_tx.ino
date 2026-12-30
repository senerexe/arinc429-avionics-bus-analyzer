/*
 * Hardware ARINC 429 Bus Transmitter & BITE Fault Injector (ADIRU-1 LRU)
 * - Encodes real 32-bit ARINC 429 BNR words:
 *     Octal 203 (Altitude ft), 324 (Pitch deg), 325 (Roll deg), 206 (Airspeed kt)
 * - Physical 12.5 kbps Bipolar Return-to-Zero (RZ) output on D8 (HI) & D9 (LO)
 * - Hardware Fault Injection Buttons:
 *     D2 = Odd Parity Error | D3 = SSM Failure Warning | D4 (Joy SW) = Bus Timeout
 */

const uint8_t PIN_VRX       = A0;
const uint8_t PIN_VRY       = A1;
const uint8_t PIN_POT_ALT   = A2;
const uint8_t PIN_BTN_PAR   = 2;   // Parity Error injection (active LOW)
const uint8_t PIN_BTN_SSM   = 3;   // SSM Failure Warning injection (active LOW)
const uint8_t PIN_BTN_TOUT  = 4;   // Joystick SW -> Bus Timeout (active LOW)
const uint8_t PIN_LED_OK    = 6;   // Green LED: Bus TX Normal
const uint8_t PIN_LED_FAULT = 7;   // Red LED: BITE Fault Active
const uint8_t PIN_ARINC_HI  = 8;   // ARINC 429 Line A (HI)
const uint8_t PIN_ARINC_LO  = 9;   // ARINC 429 Line B (LO)

// ARINC 429 Octal Labels (0-prefixed literals in C++ are octal!)
const uint8_t LBL_ALTITUDE  = 0203;  // Barometric Altitude (ft)
const uint8_t LBL_AIRSPEED  = 0206;  // Computed Airspeed (kt)
const uint8_t LBL_PITCH     = 0324;  // Pitch Angle (deg)
const uint8_t LBL_ROLL      = 0325;  // Roll Angle (deg)

// SSM (Sign/Status Matrix) for BNR
const uint8_t SSM_FW  = 0b00;  // Failure Warning
const uint8_t SSM_NCD = 0b01;  // No Computed Data
const uint8_t SSM_FT  = 0b10;  // Functional Test
const uint8_t SSM_NO  = 0b11;  // Normal Operation

int joyCenterX = 512;
int joyCenterY = 512;
float rollFilt = 0.0f;
float pitchFilt = 0.0f;
float altFilt = 0.0f;
unsigned long lastTxMs = 0;

// Compute Odd Parity bit (total 1-bits across 32 bits must be ODD)
uint8_t computeOddParity(uint32_t word31) {
  uint8_t ones = 0;
  for (uint8_t i = 0; i < 31; i++) {
    if ((word31 >> i) & 1UL) ones++;
  }
  return (ones % 2 == 0) ? 1 : 0;
}

// Pack a standard 32-bit ARINC 429 BNR word
uint32_t encodeArinc429BNR(uint8_t labelOctal, uint8_t sdi, int32_t data19, uint8_t ssm, bool corruptParity) {
  uint32_t word = 0;
  word |= (uint32_t)(labelOctal & 0xFF);                  // Bits 1..8  (0..7)
  word |= ((uint32_t)(sdi & 0x03)) << 8;                  // Bits 9..10 (8..9)
  word |= ((uint32_t)(data19 & 0x7FFFFL)) << 10;          // Bits 11..29 (10..28, 19-bit signed BNR)
  word |= ((uint32_t)(ssm & 0x03)) << 29;                 // Bits 30..31 (29..30)
  uint8_t parity = computeOddParity(word);
  if (corruptParity) parity ^= 1;                         // Inject Parity Error!
  word |= ((uint32_t)parity) << 31;                       // Bit 32 (31)
  return word;
}

// Transmit one 32-bit ARINC 429 word physically at ~12.5 kbps Return-to-Zero (RZ) on D8/D9
void txArinc429PhysicalRZ(uint32_t word) {
  // Per ARINC 429 spec: Bits 1..8 (Label) transmitted MSB-first, Bits 9..32 LSB-first
  for (int i = 0; i < 32; i++) {
    uint8_t bitVal = (i < 8) ? ((word >> (7 - i)) & 1UL) : ((word >> i) & 1UL);
    if (bitVal) {
      digitalWrite(PIN_ARINC_HI, HIGH);
      digitalWrite(PIN_ARINC_LO, LOW);
    } else {
      digitalWrite(PIN_ARINC_HI, LOW);
      digitalWrite(PIN_ARINC_LO, HIGH);
    }
    delayMicroseconds(36);  // Half-bit active pulse (~40 us)
    // Return-to-Zero (NULL state)
    digitalWrite(PIN_ARINC_HI, LOW);
    digitalWrite(PIN_ARINC_LO, LOW);
    delayMicroseconds(36);  // Half-bit NULL (~40 us) -> ~80 us/bit = 12.5 kbps
  }
  delayMicroseconds(320);   // 4-bit NULL inter-word gap per ARINC 429 spec
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BTN_PAR, INPUT_PULLUP);
  pinMode(PIN_BTN_SSM, INPUT_PULLUP);
  pinMode(PIN_BTN_TOUT, INPUT_PULLUP);
  pinMode(PIN_LED_OK, OUTPUT);
  pinMode(PIN_LED_FAULT, OUTPUT);
  pinMode(PIN_ARINC_HI, OUTPUT);
  pinMode(PIN_ARINC_LO, OUTPUT);
  digitalWrite(PIN_ARINC_HI, LOW);
  digitalWrite(PIN_ARINC_LO, LOW);

  // Brief LED lamp test (like real cockpit Annunciator Light Test!)
  digitalWrite(PIN_LED_OK, HIGH);
  digitalWrite(PIN_LED_FAULT, HIGH);
  long sx = 0, sy = 0;
  for (int i = 0; i < 32; i++) {
    sx += analogRead(PIN_VRX);
    sy += analogRead(PIN_VRY);
    delay(15);
  }
  joyCenterX = (int)(sx / 32);
  joyCenterY = (int)(sy / 32);
  digitalWrite(PIN_LED_FAULT, LOW);
  Serial.println("#BOOT,ARINC429_ADIRU1_TX,12.5KBPS_RZ");
}

void loop() {
  unsigned long now = millis();
  if (now - lastTxMs < 50) return;  // 20 Hz frame rate
  lastTxMs = now;

  bool faultParity  = (digitalRead(PIN_BTN_PAR)  == LOW);
  bool faultSSM     = (digitalRead(PIN_BTN_SSM)  == LOW);
  bool faultTimeout = (digitalRead(PIN_BTN_TOUT) == LOW);
  bool anyFault     = faultParity || faultSSM || faultTimeout;

  digitalWrite(PIN_LED_OK,    anyFault ? LOW  : HIGH);
  digitalWrite(PIN_LED_FAULT, anyFault ? HIGH : LOW);

  // Bus Timeout fault: ADIRU stops transmitting completely!
  if (faultTimeout) return;

  // Read analog flight controls & smooth
  int dx = analogRead(PIN_VRX) - joyCenterX;
  int dy = analogRead(PIN_VRY) - joyCenterY;
  if (abs(dx) < 18) dx = 0;
  if (abs(dy) < 18) dy = 0;

  float targetRoll  = constrain((dx / 512.0f) * 45.0f, -45.0f, 45.0f);
  float targetPitch = constrain((-dy / 512.0f) * 30.0f, -30.0f, 30.0f);
  float targetAlt   = (analogRead(PIN_POT_ALT) / 1023.0f) * 35000.0f;  // 0..35,000 ft

  rollFilt  = 0.75f * rollFilt  + 0.25f * targetRoll;
  pitchFilt = 0.75f * pitchFilt + 0.25f * targetPitch;
  altFilt   = 0.85f * altFilt   + 0.15f * targetAlt;
  float airspeedKt = constrain(240.0f - 2.2f * pitchFilt + 0.0015f * altFilt, 110.0f, 340.0f);

  uint8_t ssm = faultSSM ? SSM_FW : SSM_NO;
  const uint8_t sdi = 0b01;  // ADIRU 1

  // Scale to 19-bit signed BNR (standard ARINC 429 angular/altitude/airspeed scaling)
  int32_t rawAlt   = (int32_t)altFilt;                                // 1 ft/LSB
  int32_t rawPitch = (int32_t)(pitchFilt  * (262144.0f / 180.0f));    // 180 / 2^18 deg/LSB
  int32_t rawRoll  = (int32_t)(rollFilt   * (262144.0f / 180.0f));    // 180 / 2^18 deg/LSB
  int32_t rawIAS   = (int32_t)(airspeedKt * (262144.0f / 1024.0f));   // 1024 / 2^18 kt/LSB

  uint32_t wAlt   = encodeArinc429BNR(LBL_ALTITUDE, sdi, rawAlt,   ssm, faultParity);
  uint32_t wPitch = encodeArinc429BNR(LBL_PITCH,    sdi, rawPitch, ssm, false);
  uint32_t wRoll  = encodeArinc429BNR(LBL_ROLL,     sdi, rawRoll,  ssm, false);
  uint32_t wIAS   = encodeArinc429BNR(LBL_AIRSPEED, sdi, rawIAS,   ssm, false);

  // 1) Physical 12.5 kbps ARINC 429 RZ electrical waveform on D8 (HI) & D9 (LO)
  txArinc429PhysicalRZ(wAlt);
  txArinc429PhysicalRZ(wPitch);
  txArinc429PhysicalRZ(wRoll);
  txArinc429PhysicalRZ(wIAS);

  // 2) Raw 32-bit HEX words over USB for PC ARINC 429 Analyzer GUI
  char buf[64];
  snprintf(buf, sizeof(buf), "$A429,%08lX,%08lX,%08lX,%08lX",
           (unsigned long)wAlt, (unsigned long)wPitch,
           (unsigned long)wRoll, (unsigned long)wIAS);
  Serial.println(buf);
}
