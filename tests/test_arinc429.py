"""Unit tests for ARINC 429 32-bit decoder, odd parity check, and ATA-34 BITE diagnostics."""

import unittest
from src.arinc429 import decode_arinc429_word, diagnose_bite, parse_serial_frame


class TestArinc429Decoder(unittest.TestCase):
    def test_real_arduino_hardware_frame(self) -> None:
        # Actual captured frame from Arduino Uno hardware
        words = parse_serial_frame("$A429,60BB8D83,600001D4,E00001D5,64080586")
        self.assertIsNotNone(words)
        assert words is not None
        self.assertEqual(len(words), 4)
        self.assertEqual(words[0].label_octal, "203")
        self.assertAlmostEqual(words[0].value, 12003.0, places=1)
        self.assertEqual(words[0].sdi_name, "ADIRU-1")
        self.assertEqual(words[0].ssm_code, "NO")
        self.assertTrue(all(w.parity_ok for w in words))
        self.assertEqual(diagnose_bite(words, bus_timeout=False), [])

    def test_parity_error_triggers_ata34_bite(self) -> None:
        # Flip bit 31 (MSB) of valid word 0x60BB8D83 -> 0xE0BB8D83 (even parity!)
        bad_word = decode_arinc429_word(0xE0BB8D83)
        self.assertFalse(bad_word.parity_ok)
        faults = diagnose_bite([bad_word], bus_timeout=False)
        self.assertEqual(len(faults), 1)
        self.assertEqual(faults[0].ata_code, "ATA 34-13-02")

    def test_ssm_failure_warning_triggers_ata34_bite(self) -> None:
        # Clear SSM bits (29..30) to 00 (FW) while keeping odd parity valid
        raw = 0x60BB8D83 & ~(0b11 << 29)
        if raw.bit_count() % 2 == 0:
            raw ^= (1 << 31)
        fw_word = decode_arinc429_word(raw)
        self.assertTrue(fw_word.parity_ok)
        self.assertEqual(fw_word.ssm_code, "FW")
        faults = diagnose_bite([fw_word], bus_timeout=False)
        self.assertEqual(len(faults), 1)
        self.assertEqual(faults[0].ata_code, "ATA 34-12-05")

    def test_bus_timeout_triggers_critical_bite(self) -> None:
        faults = diagnose_bite([], bus_timeout=True)
        self.assertEqual(len(faults), 1)
        self.assertEqual(faults[0].ata_code, "ATA 34-12-00")


if __name__ == "__main__":
    unittest.main()
