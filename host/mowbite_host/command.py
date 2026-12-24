"""Programs of the system the host calls (systemctl, nmcli, the trial tool of the rootfs); tests give their own run."""
import subprocess
import threading


# (exit code, stdout, first line of stderr); 124 when it ran out of time. FileNotFoundError when it is not there.
# input: text for stdin (a password never goes into argv), else stdin is empty. env: the whole environment of the
# program instead of the own one. on_line: called with every line of stdout as it comes, without input only.
def run(argv, timeout=30, input=None, env=None, on_line=None):  # noqa: A002 - the name subprocess uses
    stdin = {"input": input} if input is not None else {"stdin": subprocess.DEVNULL}
    environment = {"env": env} if env is not None else {}
    if on_line is not None:
        return _followed(argv, timeout, on_line, **stdin, **environment)
    try:
        done = subprocess.run(argv, capture_output=True, text=True, errors="replace", timeout=timeout, **stdin,
                              **environment)
    except subprocess.TimeoutExpired:
        return 124, "", f"{argv[0]} did not end within {timeout} s"
    lines = done.stderr.strip().splitlines()
    return done.returncode, done.stdout, lines[0] if lines else ""


def _followed(argv, timeout, on_line, **how):
    late, lines, errors = threading.Event(), [], []
    with subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, errors="replace",
                          **how) as program:

        def end():
            late.set()
            program.kill()
        timer = threading.Timer(timeout, end)
        reader = threading.Thread(target=lambda: errors.extend(program.stderr), daemon=True)
        timer.start()
        reader.start()
        try:
            for line in program.stdout:
                lines.append(line)
                on_line(line)
            program.wait()
        except BaseException:
            program.kill()
            raise
        finally:
            timer.cancel()
        reader.join()
    if late.is_set():
        return 124, "", f"{argv[0]} did not end within {timeout} s"
    return program.returncode, "".join(lines), next((line.strip() for line in errors if line.strip()), "")


# Fields of a line of nmcli -t: split at ':' that is not escaped, with \: and \\ undone.
def nmcli_fields(line):
    fields, current, escaped = [], [], False
    for char in line:
        if escaped:
            current.append(char)
            escaped = False
        elif char == "\\":
            escaped = True
        elif char == ":":
            fields.append("".join(current))
            current = []
        else:
            current.append(char)
    fields.append("".join(current))
    return fields
