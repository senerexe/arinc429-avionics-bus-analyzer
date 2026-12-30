# Hardware ARINC 429 Avionics Bus Transmitter, Real-Time Analyzer & ATA-34 BITE/TSM Diagnostics

![Arduino](https://img.shields.io/badge/Hardware-Arduino_ATmega328P-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Python](https://img.shields.io/badge/Analyzer-Python_3.11-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Protocol](https://img.shields.io/badge/Avionics_Bus-ARINC_429_(12.5_kbps_RZ)-0d9488?style=for-the-badge)
![Tests](https://img.shields.io/badge/Tests-4%2F4_Passing-238636?style=for-the-badge)

Sivil havacılık yolcu uçaklarında (Airbus A320 / Boeing 737) standart olarak kullanılan **32-bit ARINC 429** aviyonik veri yolunu **gerçek donanım + canlı yazılım + Lojik Analizör** ile uçtan uca uygulayan test ve arıza teşhis düzeneği.

> **Arduino** üzerinde **ADIRU-1 LRU** simülatörü olarak gerçek 32-bit ARINC 429 kelimeleri üretilir, fiziksel `D8/D9` pinlerinden **12.5 kbps Bipolar Return-to-Zero (RZ)** sinyali basılır ve **Saleae 8-Kanal Lojik Analizör** ile bit düzeyinde doğrulanır. PC tarafındaki **Python Bus Analyzer** ise ham 32-bit HEX paketleri canlı çözerek **Yapay Ufuk (PFD)** sürer ve **ATA-34 BITE / TSM** arıza tespiti yapar.

---

## Öne Çıkan Özellikler

- **Gerçek 32-Bit ARINC 429 BNR Kodlama & Çözme:**
  - `Label 203` (Barometric Altitude, ft), `Label 324` (Pitch Angle, °), `Label 325` (Roll Angle, °), `Label 206` (Computed Airspeed, kt)
  - Standart bit dizilimi: `[Bit 32: Odd Parity | Bits 30–31: SSM | Bits 11–29: 19-bit Signed BNR | Bits 9–10: SDI (ADIRU-1) | Bits 1–8: Octal Label]`
  - Fiziksel hatta ARINC 429 kuralına uygun **Label MSB-first**, geri kalan bitler **LSB-first** ve kelimeler arası **4-bit NULL boşluğu**
- **Donanımsal Arıza Enjeksiyonu & ATA-34 BITE / TSM Teşhisi:**
  - **Buton 1 (`D2`):** `Label 203` üzerinde **Odd Parity Error** enjekte eder → **`ATA 34-13-02`** arızası ve TSM kablolama/EMI kontrol akışı
  - **Buton 2 (`D3`):** Tüm etiketlerde **`SSM = 00 (Failure Warning)`** basar → **`ATA 34-12-05`** arızası, PFD'de kırmızı `ATT / ALT FAIL` bayrağı ve TSM ADIRU testi
  - **Joystick SW (`D4`):** Vericiyi susturarak **Bus Timeout (> 500 ms)** simüle eder → **`ATA 34-12-00`** arızası ve CB/WDM süreklilik kontrol akışı
- **Canlı Bus Analyzer & Primary Flight Display (`analyzer_gui.py`):**
  - Otomatik COM port tarama + donanımsız inceleme için **Demo Mode**
  - Canlı 32-bit binary/HEX tablosu, Yapay Ufuk (PFD), canlı telemetri grafiği, ECAM/MCDU arıza geçmişi ve tek tıkla **CSV Bus Kaydedici**
- **Donanım Sinyal Doğrulaması (`Saleae Logic 2`):**
  - `D8 (ARINC_429_HI)` ve `D9 (ARINC_429_LO)` üzerinden yakalanmış, sıfır çakışmalı gerçek **Return-to-Zero (RZ)** dalga formu

---

## Donanım Sinyal Doğrulaması & Canlı Arayüz Görüntüleri

### 1. Saleae Logic Analyzer — Gerçek 12.5 kbps ARINC 429 Return-to-Zero (RZ) Dalga Formu
Tek bir 20 Hz paketinde ardışık 4 adet 32-bit ARINC 429 kelimesi (`Label 203 → 324 → 325 → 206`), her biri arasında 4-bit NULL boşluğu ve tamamlayıcı `HI / LO` Return-to-Zero darbeleri:

![Saleae Logic Analyzer ARINC 429 RZ Capture](docs/logic_analyzer_arinc429_rz.png)

### 2. Canlı ARINC 429 Bus Analyzer — Normal Çalışma (`BUS: NORMAL | ADIRU-1`)
![ARINC 429 Bus Analyzer Normal](docs/analyzer_normal.jpg)

### 3. Fiziksel Arıza Enjeksiyonu — `ATA 34-12-05 SSM = FAILURE WARNING (00)` & PFD Fail Flag
![ARINC 429 BITE Fault Active](docs/analyzer_bite_fault.jpg)

### 4. Donanım Test Masası & Kablolama Diyagramı (ATA-34 WDM)
![ATA 34 Hardware ARINC 429 Test Bench & WDM](docs/hardware_wdm_diagram.png)

---

## Kablolama Şeması (WDM — Arduino Uno / Nano / Mega)

| Bileşen & Pin | Arduino Pini | Görevi |
| :--- | :---: | :--- |
| Joystick `VRx` / `VRy` / `SW` | `A0` / `A1` / `D4` | `Label 325` Roll, `Label 324` Pitch, `Bus Timeout` |
| `10 kΩ` Potansiyometre (Orta Bacak) | `A2` | `Label 203` Barometrik İrtifa (`0 – 35.000 ft`) |
| Buton 1 / Buton 2 (`INPUT_PULLUP`) | `D2` / `D3` → `GND` | Fiziksel `Odd Parity Error` / `SSM = FW` Enjeksiyonu |
| Yeşil LED / Kırmızı LED (`220–330 Ω`) | `D6` / `D7` → `GND` | Bus TX Normal / BITE Fault Kokpit Göstergesi |
| ARINC 429 Fiziksel RZ Çıkışı (`Logic Analyzer`) | `D8 (HI)` / `D9 (LO)` | 12.5 kbps Bipolar Return-to-Zero (RZ) Donanım Hattı |

---

## Proje Yapısı

```text
arinc429-avionics-bus-analyzer/
├── firmware/
│   └── arinc429_lru_tx.ino          # Arduino 32-bit ARINC 429 encoder + 12.5 kbps RZ transmitter
├── src/
│   └── arinc429.py                  # 32-bit BNR decoder, Odd Parity checker & ATA-34 BITE/TSM engine
├── analyzer_gui.py                  # Live ARINC 429 Bus Analyzer, PFD & CSV Recorder GUI
├── tests/
│   └── test_arinc429.py             # Unit tests (real hardware frame + Parity/SSM/Timeout BITE)
├── docs/                            # Real hardware GUI & Saleae Logic Analyzer captures
└── requirements.txt
```

---

## Kurulum ve Çalıştırma

```bash
git clone https://github.com/senerexe/arinc429-avionics-bus-analyzer.git
cd arinc429-avionics-bus-analyzer
pip install -r requirements.txt

# 1) firmware/arinc429_lru_tx.ino dosyasını Arduino IDE ile yükleyin
# 2) Canlı ARINC 429 Bus Analyzer arayüzünü başlatın (donanımsız Demo Mode dahildir)
python analyzer_gui.py

# 3) Birim testlerini çalıştırın
python -m unittest discover -s tests -v
```
