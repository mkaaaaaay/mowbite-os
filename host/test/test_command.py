#!/usr/bin/env python3
"""mowbite_host/command.py: a program whose lines are followed while it runs.
  python3 -I host/test/test_command.py
"""
import os
import sys
import time
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from mowbite_host import command  # noqa: E402

PYTHON = [sys.executable, "-I", "-c"]


class FollowTest(unittest.TestCase):
    def test_every_line_as_it_comes(self):
        seen = []
        told = command.run([*PYTHON, "import sys, time\nprint('one', flush=True); time.sleep(0.6); print('two')\n"
                            "print('\\nwhy', file=sys.stderr); sys.exit(3)"],
                           on_line=lambda line: seen.append((line, time.monotonic())))
        self.assertEqual(told, (3, "one\ntwo\n", "why"))
        self.assertEqual([line for line, _ in seen], ["one\n", "two\n"])
        self.assertGreater(seen[1][1] - seen[0][1], 0.3)

    def test_the_same_answer_as_without(self):
        for code in ("print('x')", "import sys; sys.exit('no')", "pass"):
            self.assertEqual(command.run([*PYTHON, code], on_line=str), command.run([*PYTHON, code]))
        with self.assertRaises(FileNotFoundError):
            command.run(["/no/such/program"], on_line=str)

    def test_one_that_does_not_end_is_ended(self):
        began = time.monotonic()
        code, out, err = command.run([*PYTHON, "import time; print('x', flush=True); time.sleep(30)"], timeout=0.5,
                                     on_line=str)
        self.assertEqual((code, out), (124, ""))
        self.assertIn("did not end within", err)
        self.assertLess(time.monotonic() - began, 10)

    def test_much_on_stderr_blocks_nothing(self):
        code, out, _ = command.run([*PYTHON, "import sys; sys.stderr.write('e\\n' * 200000); print('done')"],
                                   on_line=str)
        self.assertEqual((code, out), (0, "done\n"))


if __name__ == "__main__":
    unittest.main()
