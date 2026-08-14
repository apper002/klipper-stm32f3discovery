#!/usr/bin/env python3
"""
Create a maximally instrumented copy of Klipper's klippy/mcu.py.

Usage:
    python3 make_mcu_max_debug.py ~/klipper/klippy/mcu.py \
        ~/klipper/klippy/mcu_max_debug.py

The generated file is a drop-in diagnostic copy for your exact local tree.
It logs the MCU configuration state machine without changing protocol data.
"""
from pathlib import Path
import re
import sys

MARK = "# === MAX MCU DEBUG INSTRUMENTATION ==="

HEADER = r"""
# === MAX MCU DEBUG INSTRUMENTATION ===
# Automatically inserted by make_mcu_max_debug.py
#
# Prefix in klippy.log: MCUDBG
#
# Logs:
#   * MCU connection entry
#   * get_config requests/results
#   * every configuration command added
#   * OID allocation
#   * finalize_config calls
#   * configuration command list size/content
#   * command sends where the local mcu.py structure permits it
#   * shutdown / restart / disconnect state
#
# No protocol command values or ordering are intentionally changed.

MCU_DEBUG_ENABLED = os.environ.get("KLIPPER_MCU_DEBUG", "1") != "0"
try:
    MCU_DEBUG_MAX_REPR = int(os.environ.get("KLIPPER_MCU_DEBUG_MAX_REPR", "2000"))
except Exception:
    MCU_DEBUG_MAX_REPR = 2000

def _mcu_dbg(tag, msg, *args):
    if not MCU_DEBUG_ENABLED:
        return
    try:
        text = msg % args if args else msg
    except Exception:
        text = "%s args=%r" % (msg, args)
    if len(text) > MCU_DEBUG_MAX_REPR:
        text = text[:MCU_DEBUG_MAX_REPR] + "...[truncated]"
    logging.info("MCUDBG %-10s %s", tag, text)

"""

def insert_after(src, needle, text, required=False):
    pos = src.find(needle)
    if pos < 0:
        if required:
            raise RuntimeError("required anchor not found: %r" % needle)
        return src, False
    pos += len(needle)
    return src[:pos] + text + src[pos:], True

def instrument(src):
    if MARK in src:
        raise RuntimeError("mcu.py already contains MAX MCU DEBUG instrumentation")

    anchor = "import serialhdl, msgproto, pins, chelper, clocksync\\n"
    src, _ = insert_after(src, anchor, HEADER, required=True)

    src, _ = insert_after(
        src,
        "    def send(self, data=(), minclock=0, reqclock=0):\\n",
        '        _mcu_dbg("TX", "command=%r data=%r minclock=%r reqclock=%r", '
        'getattr(self._cmd, "_msgformat", getattr(self._cmd, "msgformat", "?")), '
        'data, minclock, reqclock)\\n'
    )

    src, _ = insert_after(
        src,
        "    def send_wait_ack(self, data=(), minclock=0, reqclock=0):\\n",
        '        _mcu_dbg("TXACK", "command=%r data=%r minclock=%r reqclock=%r", '
        'getattr(self._cmd, "_msgformat", getattr(self._cmd, "msgformat", "?")), '
        'data, minclock, reqclock)\\n'
    )

    anchors = {
        "    def add_config_cmd(self, cmd, is_init=False, on_restart=False):\\n":
            '        _mcu_dbg("ADDCFG", "cmd=%r is_init=%r on_restart=%r", '
            'cmd, is_init, on_restart)\\n',
        "    def create_oid(self):\\n":
            '        _mcu_dbg("OID", "create_oid BEFORE oid_count=%r", '
            'self._oid_count)\\n',
        "    def alloc_command_queue(self):\\n":
            '        _mcu_dbg("CQ", "alloc_command_queue")\\n',
        "    def _finalize_config(self):\\n":
            '        _mcu_dbg("FINALIZE", "ENTER finalized=%r oid_count=%r '
            'config_cmds=%d crc=%r", self._config_finalized, self._oid_count, '
            'len(self._config_cmds), self._config_crc)\\n',
        "    def _send_get_config(self):\\n":
            '        _mcu_dbg("GETCFG", "ENTER finalized=%r oid_count=%r", '
            'self._config_finalized, self._oid_count)\\n',
        "    def _connect(self):\\n":
            '        _mcu_dbg("CONNECT", "ENTER")\\n',
        "    def _send_config(self, get_config_params):\\n":
            '        _mcu_dbg("SENDCFG", "ENTER finalized=%r oid_count=%r '
            'config_cmds=%d", self._config_finalized, self._oid_count, '
            'len(self._config_cmds))\\n',
    }
    for needle, text in anchors.items():
        src, _ = insert_after(src, needle, text)

    # Log the config list around allocate_oids/finalize_config construction.
    patterns = [
        r'(\\n[ \\t]+self\\._config_cmds\\.insert\\(0,\\s*"allocate_oids count=%d")',
        r'(\\n[ \\t]+self\\._config_cmds\\.append\\("finalize_config crc=%d".*)',
    ]
    for pat in patterns:
        m = re.search(pat, src)
        if m:
            indent = re.match(r"\\n([ \\t]+)", m.group(1)).group(1)
            debug = (
                "\\n%s_mcu_dbg(\\"CONFIGLIST\\", \\"config_cmds=%d "
                "oid_count=%r crc=%r\\", len(self._config_cmds), "
                "self._oid_count, self._config_crc)\\n" % indent
            )
            src = src[:m.start()] + debug + src[m.start():]

    # Log get_config response.
    m = re.search(
        r'(^    def _send_get_config\\(self\\):\\n.*?)(\\n[ \\t]+return config_params)',
        src, re.S | re.M)
    if m:
        src = (
            src[:m.start(2)]
            + '\\n        _mcu_dbg("GETCFG", "RESULT=%r", config_params)\\n'
            + src[m.start(2):]
        )

    # Shutdown / restart / disconnect.
    for needle in (
        "    def _handle_shutdown(self, params):\\n",
        "    def _shutdown(self, eventtime):\\n",
    ):
        if needle in src:
            src, _ = insert_after(
                src, needle,
                '        _mcu_dbg("SHUTDOWN", "params=%r", '
                'params if "params" in locals() else eventtime)\\n'
            )
            break

    for needle, tag in (
        ("    def _firmware_restart(self, move_count):\\n", "FWRESTART"),
        ("    def _check_restart(self, reason):\\n", "RESTART"),
        ("    def _disconnect(self):\\n", "DISCONNECT"),
    ):
        if needle in src:
            src, _ = insert_after(
                src, needle,
                '        _mcu_dbg("%s", "entry locals=%r", locals())\\n' % tag
            )

    src += "\\n\\n" + MARK + " END\\n"
    return src

def main():
    if len(sys.argv) not in (2, 3):
        print(__doc__.strip())
        raise SystemExit(2)

    source = Path(sys.argv[1])
    destination = (
        Path(sys.argv[2])
        if len(sys.argv) == 3
        else source.with_name("mcu_max_debug.py")
    )

    if not source.is_file():
        raise SystemExit("Input does not exist: %s" % source)

    text = source.read_text(encoding="utf-8")
    debug_text = instrument(text)

    compile(debug_text, str(destination), "exec")
    destination.write_text(debug_text, encoding="utf-8")

    print("Created:", destination)
    print("Original unchanged:", source)
    print()
    print("Enable logging with:")
    print("  KLIPPER_MCU_DEBUG=1")
    print()
    print("Recommended:")
    print("  grep 'MCUDBG' /path/to/klippy.log")

if __name__ == "__main__":
    main()
