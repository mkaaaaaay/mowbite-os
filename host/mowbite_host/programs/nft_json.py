# SPDX-License-Identifier: GPL-2.0-or-later
"""Hands nftables commands in JSON (libnftables-json(5)) from stdin to libnftables and prints its JSON answer, as
`nft -j -f -` does where the program nft is not installed. A program of its own: mowbite-host starts it and talks to
it over its pipes, nothing imports it.

Exit code 0, 1 when the library refused the commands (its words on stderr), 2 without the library.

This file is free software under the GNU General Public License, version 2 or (at your option) any later version,
without any warranty; the text: https://www.gnu.org/licenses/old-licenses/gpl-2.0.html, on the mower
/usr/share/common-licenses/GPL-2.
"""
import ctypes
import sys

LIBRARY = "libnftables.so.1"
# NFT_CTX_OUTPUT_JSON of nftables/libnftables.h; with it the library also reads JSON.
OUTPUT_JSON = 1 << 4


def main():
    try:
        lib = ctypes.CDLL(LIBRARY)
    except OSError as error:
        print(error, file=sys.stderr)
        return 2
    lib.nft_ctx_new.restype = ctypes.c_void_p
    lib.nft_ctx_new.argtypes = [ctypes.c_uint32]
    lib.nft_ctx_free.argtypes = [ctypes.c_void_p]
    lib.nft_ctx_output_set_flags.argtypes = [ctypes.c_void_p, ctypes.c_uint]
    lib.nft_ctx_buffer_output.argtypes = [ctypes.c_void_p]
    lib.nft_ctx_buffer_error.argtypes = [ctypes.c_void_p]
    lib.nft_ctx_get_output_buffer.restype = ctypes.c_char_p
    lib.nft_ctx_get_output_buffer.argtypes = [ctypes.c_void_p]
    lib.nft_ctx_get_error_buffer.restype = ctypes.c_char_p
    lib.nft_ctx_get_error_buffer.argtypes = [ctypes.c_void_p]
    lib.nft_run_cmd_from_buffer.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    commands = sys.stdin.buffer.read()
    if b"\0" in commands:
        print("a zero byte in the commands", file=sys.stderr)
        return 1
    ctx = lib.nft_ctx_new(0)
    if not ctx:
        print("no context of libnftables", file=sys.stderr)
        return 2
    try:
        lib.nft_ctx_output_set_flags(ctx, OUTPUT_JSON)
        if lib.nft_ctx_buffer_output(ctx) or lib.nft_ctx_buffer_error(ctx):
            print("libnftables does not buffer its output", file=sys.stderr)
            return 2
        failed = lib.nft_run_cmd_from_buffer(ctx, commands)
        sys.stdout.buffer.write(lib.nft_ctx_get_output_buffer(ctx) or b"")
        sys.stderr.buffer.write(lib.nft_ctx_get_error_buffer(ctx) or b"")
        return 1 if failed else 0
    finally:
        lib.nft_ctx_free(ctx)


if __name__ == "__main__":
    sys.exit(main())
