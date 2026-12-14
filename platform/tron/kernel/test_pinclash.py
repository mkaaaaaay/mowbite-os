"""pinclash.py on small trees: what counts as a GPIO on a pin another device muxes."""
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))

# Bank 3 with phandle 1; UART 9 muxes its pins B0 and B1 (8 and 9) to function 10.
TREE = """/dts-v1/;
/ {
	aliases { gpio3 = "/pinctrl/gpio@fe760000"; };
	pinctrl {
		gpio@fe760000 { phandle = <0x01>; %(in_bank)s };
		uart9 { uart9m0-xfer { phandle = <0x02>; rockchip,pins = <0x03 0x08 0x0a 0x05 0x03 0x09 0x0a 0x05>; }; };
	};
	serial@febc0000 { pinctrl-names = "default"; pinctrl-0 = <0x02>; %(serial)s };
	other { %(other)s };
};
"""


def clash(other="", serial="", in_bank=""):
    with tempfile.NamedTemporaryFile("w", suffix=".dts") as f:
        f.write(TREE % {"other": other, "serial": serial, "in_bank": in_bank})
        f.flush()
        run = subprocess.run([sys.executable, "-I", os.path.join(HERE, "pinclash.py"), f.name], capture_output=True,
                             text=True)
    return run.returncode, run.stdout


class PinClashTest(unittest.TestCase):
    def test_a_free_pin_and_an_own_pin_pass(self):
        self.assertEqual(clash("reset-gpios = <0x01 0x0a 0x00>;")[0], 0)
        self.assertEqual(clash(serial="rts-gpios = <0x01 0x08 0x00>;")[0], 0)

    def test_a_gpio_on_a_muxed_pin_fails(self):
        code, out = clash("reset-gpios = <0x01 0x08 0x00>;")
        self.assertEqual(code, 1)
        self.assertIn("GPIO3_B0: muxed by ['/serial@febc0000'], GPIO of ['/other']", out)

    def test_a_disabled_device_does_not_count(self):
        self.assertEqual(clash('reset-gpios = <0x01 0x08 0x00>; status = "disabled";')[0], 0)

    def test_the_names_of_the_rockchip_drivers_count(self):
        for name in ("BT,reset_gpio", "WIFI,poweren_gpio", "BT,wake_host_irq", "WIFI,host_wake_irq", "uart_rts_gpios"):
            with self.subTest(name):
                self.assertEqual(clash(f"{name} = <0x01 0x09 0x00>;")[0], 1)

    def test_an_interrupt_of_the_bank_counts(self):
        self.assertEqual(clash("interrupt-parent = <0x01>; interrupts = <0x08 0x04>;")[0], 1)
        self.assertEqual(clash("interrupt-parent = <0x01>; interrupts = <0x0a 0x04>;")[0], 0)
        self.assertEqual(clash("interrupts-extended = <0x01 0x09 0x04>;")[0], 1)
        # The parent above the node counts as well; an interrupt of another controller does not.
        self.assertEqual(clash("interrupt-parent = <0x01>; child { interrupts = <0x08 0x04>; };")[0], 1)
        self.assertEqual(clash("interrupt-parent = <0x05>; interrupts = <0x08 0x04>;")[0], 0)

    def test_a_hog_of_the_bank_counts(self):
        self.assertEqual(clash(in_bank="hog { gpio-hog; gpios = <0x09 0x00>; output-high; };")[0], 1)
        self.assertEqual(clash(in_bank="hog { gpio-hog; gpios = <0x0b 0x00>; output-high; };")[0], 0)


if __name__ == "__main__":
    unittest.main()
