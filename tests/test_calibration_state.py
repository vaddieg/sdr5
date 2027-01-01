from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "esp-sdr" / "main"


@unittest.skipUnless(shutil.which("cc"), "Host C compiler unavailable")
class CalibrationStateRegression(unittest.TestCase):
    def test_custom_measurement_is_stale_during_recalibration(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            (p / "esp_private").mkdir()
            (p / "sys").mkdir()
            (p / "sdkconfig.h").write_text("")
            (p / "sys/lock.h").write_text(
                "#pragma once\ntypedef void *_lock_t;\n"
                "void _lock_acquire(_lock_t *);\nvoid _lock_release(_lock_t *);\n")
            (p / "esp_private/phy.h").write_text(
                "#include <sys/lock.h>\n_lock_t phy_get_lock(void);\n")
            (p / "vendor.c").write_text(r'''
#include <assert.h>
#include <stdint.h>
#include <sys/lock.h>
#include "rx_recalibration.h"
static int locked;
_lock_t phy_get_lock(void) { return &locked; }
void _lock_acquire(_lock_t *p) { assert(*p == &locked && !locked); locked = 1; }
void _lock_release(_lock_t *p) { assert(*p == &locked && locked); locked = 0; }
void __real_phy_set_rx_gain_cal_dc(uintptr_t a, uintptr_t b, uintptr_t c, uintptr_t d) {
    (void)a; (void)b; (void)c; (void)d;
}
void rx_recalibrate_locked(unsigned mhz) {
    assert(locked && mhz == 2412);
    /* A custom backend does not call the wrapped vendor measurement. */
    assert(rx_recalibration_stale());
}
int main(void) {
    rx_recalibrate(2412);
    assert(!rx_recalibration_stale());
    rx_recalibrate(2412);
    assert(!rx_recalibration_stale());
}
''')
            subprocess.run([
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-DCONFIG_IDF_TARGET_ESP32C5=1", "-I" + tmp,
                "-I" + str(MAIN / "common"),
                str(MAIN / "common/rx_calibration_state.c"),
                str(p / "vendor.c"), "-o", str(p / "check"),
            ], check=True)
            subprocess.run([str(p / "check")], check=True)


if __name__ == "__main__":
    unittest.main()
