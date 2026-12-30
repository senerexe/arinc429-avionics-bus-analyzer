"""ARINC 429 32-Bit Word Decoder, Parity Checker & ATA-34 BITE / TSM Diagnostics Engine.

Standard ARINC 429 Word Layout (32 bits):
- Bits  1..8  (0..7)   : Octal Label (e.g., 203 Altitude, 206 Airspeed, 324 Pitch, 325 Roll)
- Bits  9..10 (8..9)   : SDI (Source/Destination Identifier: 01 = ADIRU-1)
- Bits 11..29 (10..28) : 19-bit Signed Two's Complement BNR Data
- Bits 30..31 (29..30) : SSM (Sign/Status Matrix: 11=NO, 00=FW, 01=NCD, 10=FT)
- Bit  32     (31)     : Odd Parity Bit (total number of 1s across all 32 bits must be ODD)
"""

from __future__ import annotations
from dataclasses import dataclass

SSM_NAMES = {
    0b00: ("FW",  "Failure Warning"),
    0b01: ("NCD", "No Computed Data"),
    0b10: ("FT",  "Functional Test"),
    0b11: ("NO",  "Normal Operation"),
}

SDI_NAMES = {
    0b00: "ALL/00",
    0b01: "ADIRU-1",
    0b10: "ADIRU-2",
    0b11: "ADIRU-3",
}

# Label definitions: octal_int -> (name, unit, scale_per_lsb, ata_chapter)
LABEL_SPECS = {
    0o203: ("Barometric Altitude", "ft",  1.0,                 "ATA 34-13"),
    0o206: ("Computed Airspeed",   "kt",  1024.0 / 262144.0,   "ATA 34-13"),
    0o324: ("Pitch Angle",         "deg", 180.0 / 262144.0,    "ATA 34-12"),
    0o325: ("Roll Angle",          "deg", 180.0 / 262144.0,    "ATA 34-12"),
}


@dataclass
class Arinc429Word:
    raw_word: int
    label_octal: str       # e.g. "203"
    label_int: int
    name: str
    unit: str
    sdi: int
    sdi_name: str
    raw_data19: int        # Signed 19-bit integer
    value: float           # Engineering units (ft, deg, kt)
    ssm: int
    ssm_code: str          # "NO", "FW", "NCD", "FT"
    ssm_desc: str
    parity_bit: int
    parity_ok: bool        # True if total 1-bits is ODD
    ata_chapter: str

    @property
    def is_valid(self) -> bool:
        return self.parity_ok and (self.ssm == 0b11)

    @property
    def binary_grouped(self) -> str:
        """Return 32-bit binary grouped as [P | SSM | DATA(19) | SDI | LABEL(8)]."""
        b = f"{self.raw_word:032b}"
        return f"{b[0]} {b[1:3]} {b[3:22]} {b[22:24]} {b[24:32]}"


@dataclass
class BiteFault:
    ata_code: str
    severity: str          # "CRITICAL" or "CAUTION"
    lru: str
    title: str
    tsm_action: str        # Trouble Shooting Manual (TSM) maintenance action


def decode_arinc429_word(word: int) -> Arinc429Word:
    """Decode a raw 32-bit integer into a structured ARINC 429 BNR word."""
    word &= 0xFFFFFFFF
    label_int = word & 0xFF
    label_octal = f"{label_int:03o}"
    sdi = (word >> 8) & 0x03

    # Sign-extend 19-bit two's complement integer (bits 10..28)
    raw19 = (word >> 10) & 0x7FFFF
    if raw19 & 0x40000:
        raw19 -= 0x80000

    ssm = (word >> 29) & 0x03
    parity_bit = (word >> 31) & 0x01
    parity_ok = (word.bit_count() % 2 == 1)

    name, unit, scale, ata = LABEL_SPECS.get(
        label_int, (f"Label {label_octal}", "raw", 1.0, "ATA 34-00")
    )
    ssm_code, ssm_desc = SSM_NAMES[ssm]
    return Arinc429Word(
        raw_word=word,
        label_octal=label_octal,
        label_int=label_int,
        name=name,
        unit=unit,
        sdi=sdi,
        sdi_name=SDI_NAMES[sdi],
        raw_data19=raw19,
        value=raw19 * scale,
        ssm=ssm,
        ssm_code=ssm_code,
        ssm_desc=ssm_desc,
        parity_bit=parity_bit,
        parity_ok=parity_ok,
        ata_chapter=ata,
    )


def parse_serial_frame(line: str) -> list[Arinc429Word] | None:
    """Parse '$A429,HEX1,HEX2,HEX3,HEX4' line into decoded ARINC 429 words."""
    line = line.strip()
    if not line.startswith("$A429,"):
        return None
    parts = line.split(",")[1:]
    words: list[Arinc429Word] = []
    for hx in parts:
        hx = hx.strip()
        if len(hx) != 8:
            return None
        try:
            words.append(decode_arinc429_word(int(hx, 16)))
        except ValueError:
            return None
    return words


def diagnose_bite(words: list[Arinc429Word], bus_timeout: bool) -> list[BiteFault]:
    """Run BITE (Built-In Test Equipment) & TSM fault isolation logic on decoded bus words."""
    faults: list[BiteFault] = []
    if bus_timeout:
        faults.append(
            BiteFault(
                ata_code="ATA 34-12-00",
                severity="CRITICAL",
                lru="ADIRU 1 (1FP1)",
                title="ARINC 429 BUS TIMEOUT — NO DATA RECEIVED (> 500 ms)",
                tsm_action="TSM 34-12-00: Check ADIRU 1 CB (115VAC/28VDC), inspect ARINC 429 HI/LO twisted shielded pair continuity (WDM 34-12), verify LRU seating.",
            )
        )
        return faults

    parity_labels = [w.label_octal for w in words if not w.parity_ok]
    if parity_labels:
        faults.append(
            BiteFault(
                ata_code="ATA 34-13-02",
                severity="CRITICAL",
                lru="ARINC 429 BUS / WIRING",
                title=f"ODD PARITY ERROR on Label(s): {', '.join(parity_labels)}",
                tsm_action="TSM 34-13-02: Suspected EMI/shielding or loose connector pin. Measure bus impedance, inspect shield ground & verify RZ signal on Logic Analyzer.",
            )
        )

    fw_labels = [w.label_octal for w in words if w.ssm == 0b00]
    if fw_labels:
        faults.append(
            BiteFault(
                ata_code="ATA 34-12-05",
                severity="CRITICAL",
                lru="ADIRU 1 (ADR/IR)",
                title=f"SSM = FAILURE WARNING (00) on Label(s): {', '.join(fw_labels)}",
                tsm_action="TSM 34-12-05: Internal LRU sensor fault flagged by ADIRU BITE. Run MCDU ADIRU Ground Test, check Pitot/Static probes & replace ADIRU 1 if persistent.",
            )
        )

    ncd_labels = [w.label_octal for w in words if w.ssm == 0b01]
    if ncd_labels:
        faults.append(
            BiteFault(
                ata_code="ATA 34-12-08",
                severity="CAUTION",
                lru="ADIRU 1",
                title=f"SSM = NO COMPUTED DATA (01) on Label(s): {', '.join(ncd_labels)}",
                tsm_action="TSM 34-12-08: Verify IRS alignment status on overhead ADIRS panel.",
            )
        )

    return faults
