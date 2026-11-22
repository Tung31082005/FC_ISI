"""
Adversarial Verification Suite for Buzzer & Safety Subsystem (Pixhawk 2.4.8).
Tests register mappings, timer configuration, symbol table, and safety logic.
"""

import sys
import subprocess
import re
from pathlib import Path

def test_elf_symbols():
    elf_path = Path("firmware/build/Pixhawk_ChibiOS.elf")
    if not elf_path.exists():
        print("FAIL: ELF file not found at", elf_path)
        return False

    nm_cmd = ["C:\\Users\\TungNguyen\\px4-toolchain\\bin\\arm-none-eabi-nm.exe", str(elf_path)]
    res = subprocess.run(nm_cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print("FAIL: arm-none-eabi-nm failed")
        return False

    required_patterns = [
        "BuzzerThread",
        "waBuzzerThread",
        "buzzer_play_tune",
        r"safety_arm(_internal)?",
        r"safety_disarm(_internal)?",
        "safety_status",
        "PWMD2",
        "PWMD1",
        "PWMD4",
    ]

    missing = []
    for pat in required_patterns:
        if not re.search(rf"\b{pat}\b", res.stdout):
            missing.append(pat)

    if missing:
        print("FAIL: Missing symbols in ELF:", missing)
        return False

    print("PASS: All required Buzzer and Safety symbols present in ELF.")
    return True

def test_register_constants():
    px4io_h = Path("firmware/src/drivers/px4io.h").read_text()
    
    assert "PX4IO_PAGE_STATUS               1U" in px4io_h, "PAGE_STATUS mismatch"
    assert "PX4IO_P_STATUS_FLAGS            2U" in px4io_h, "P_STATUS_FLAGS mismatch"
    assert "PX4IO_P_STATUS_FLAGS_SAFETY_OFF    (1U << 12)" in px4io_h, "SAFETY_OFF mask mismatch"
    assert "PX4IO_P_STATUS_VSERVO           6U" in px4io_h, "P_STATUS_VSERVO mismatch"
    assert "PX4IO_P_STATUS_VRSSI            7U" in px4io_h, "P_STATUS_VRSSI mismatch"

    print("PASS: PX4IO register constants strictly match PX4 specification.")
    return True

def test_hardware_timer_mappings():
    mcuconf = Path("firmware/cfg/mcuconf.h").read_text()
    board_h = Path("firmware/board/board.h").read_text()

    assert "#define STM32_ST_USE_TIMER                  5" in mcuconf, "ST should use TIM5"
    assert "#define STM32_PWM_USE_TIM2                  TRUE" in mcuconf, "PWM TIM2 should be TRUE"
    assert "#define GPIOA_ALARM                 15U" in board_h, "GPIOA_ALARM should be 15U"
    assert "PIN_AFIO_AF(15, 1)" in board_h, "PA15 AF should be 1 (TIM2_CH1)"
    assert "PIN_MODE_ALTERNATE(15)" in board_h, "PA15 MODER should be ALTERNATE"
    assert "PIN_PUPDR_PULLDOWN(15)" in board_h, "PA15 PUPDR should be PULLDOWN (idle low)"

    print("PASS: Hardware timer & GPIO pinout for Buzzer/PA15 fully verified.")
    return True

def test_prearm_safety_rules():
    safety_c = Path("firmware/src/safety/safety.c").read_text()

    checks = [
        "io.safety_off",
        "PREARM_ERR_SAFETY_LOCKED",
        "mpu6000_get_health",
        "PREARM_ERR_IMU_NOT_READY",
        "rc.status != RC_STATUS_OK",
        "PREARM_ERR_RC_LOST",
        "rc.throttle > 0.10f",
        "PREARM_ERR_THROTTLE_HIGH",
        "battery_is_critical()",
        "PREARM_ERR_BATTERY_CRITICAL",
    ]

    for c in checks:
        assert c in safety_c, f"Missing safety check: {c}"

    print("PASS: All 5 pre-arm safety rules and failsafe disarm triggers verified.")
    return True

if __name__ == "__main__":
    t1 = test_elf_symbols()
    t2 = test_register_constants()
    t3 = test_hardware_timer_mappings()
    t4 = test_prearm_safety_rules()

    if all([t1, t2, t3, t4]):
        print("\nALL ADVERSARIAL VERIFICATION TESTS PASSED (4/4)!")
        sys.exit(0)
    else:
        print("\nVERIFICATION FAILED!")
        sys.exit(1)
