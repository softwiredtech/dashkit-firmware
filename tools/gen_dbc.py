#!/usr/bin/env python3
"""Generate main/can/dbc/dbc_generated.{c,h} from a Tesla DBC + a whitelist.

cantools is used as a PARSER ONLY. Its own `generate_c_source` emits per-message
structs and float encode/decode, which is the opposite of the string/handle table
API the firmware engine wants (and it can't do Tesla checksum/counter), so we
hand-roll the emitter here.

Only messages listed in dbc/used_messages.txt (plus ALL of their signals) are
emitted, to keep flash usage bounded.

Layout assumptions (asserted, fail loud on violation):
  * Little-endian (Intel): cantools' `signal.start` is the LSB. Emitted with
    big_endian = 0.
  * Big-endian (Motorola): `signal.start` is the MSB. Emitted with big_endian = 1.
  * Every signal stays inside the 8-byte frame buffer (the DBC's DLCs are not all right).
  * Checksum signal (strict): name == <Msg>Checksum, 8 bits, little-endian.
    *CRC/*Crc and the 1-bit ESP_a* checks are intentionally NOT matched.
    SCCM_rightStalk is the one exception: its checksum is a lookup (DBC_CKSUM_SCCM_RIGHT),
    not the Tesla byte-sum. Every other *Checksum stays byte-sum.
  * Counter signal: name == <Msg>Counter (any width; DI_*Counter is 3-bit).
"""

import argparse
import os
import sys

try:
    import cantools
except ImportError:
    sys.stderr.write("error: cantools not installed (pip install -r requirements.txt)\n")
    sys.exit(1)


def load_manifest(path):
    """Parse the annotated message manifest.

    Each non-comment line is:  NAME  BUS  ROLE  [PERIOD_MS]
      BUS  in {0, 1}
      ROLE in {decode, filter}
      PERIOD_MS  optional: overrides the DBC's GenMsgCycleTime
    Returns a list of dicts {name, bus, role, period_ms} in file order.
    """
    entries = []
    with open(path) as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) not in (3, 4):
                sys.stderr.write(
                    "error: %s:%d: expected 'NAME BUS ROLE [PERIOD_MS]', got %r\n"
                    % (path, lineno, line))
                sys.exit(1)
            name, bus_s, role = parts[:3]
            period_ms = int(parts[3]) if len(parts) == 4 else None
            if bus_s not in ("0", "1"):
                sys.stderr.write("error: %s:%d: bus must be 0 or 1, got %r\n"
                                 % (path, lineno, bus_s))
                sys.exit(1)
            if role not in ("decode", "filter"):
                sys.stderr.write(
                    "error: %s:%d: role must be 'decode' or 'filter', got %r\n"
                    % (path, lineno, role))
                sys.exit(1)
            entries.append({"name": name, "bus": int(bus_s), "role": role,
                            "period_ms": period_ms})
    return entries


def signal_byte_order(sig):
    # cantools uses 'little_endian' / 'big_endian'
    return getattr(sig, "byte_order", "little_endian")


def signal_bit_positions(sig):
    """Frame bit index of each signal bit, in signal order (Motorola walks down the byte)."""
    pos = sig.start
    bits = []
    for _ in range(sig.length):
        bits.append(pos)
        if signal_byte_order(sig) == "big_endian":
            pos = pos + 15 if pos % 8 == 0 else pos - 1
        else:
            pos += 1
    return bits


def detect_checksum(msg, sig):
    return (sig.name == msg.name + "Checksum"
            and sig.length == 8
            and signal_byte_order(sig) == "little_endian")


def detect_counter(msg, sig):
    return sig.name == msg.name + "Counter"


def c_float(x):
    # Compact but lossless-enough literal.
    return repr(float(x))


def generate(dbc_path, manifest_path, out_c, out_h):
    # strict=False: the full Tesla DBC has a few self-inconsistent messages
    # (e.g. UTC_unixTime) unrelated to our whitelist; don't let them block load.
    db = cantools.database.load_file(dbc_path, strict=False)
    by_name = {m.name: m for m in db.messages}

    manifest = load_manifest(manifest_path)
    for e in manifest:
        if e["name"] not in by_name:
            sys.stderr.write("error: message '%s' not in %s\n"
                             % (e["name"], dbc_path))
            sys.exit(1)

    # Only `decode` entries get full signal/message tables (flash cost). Track
    # the annotated bus per decode message so default_bus is data-driven.
    decode_entries = [e for e in manifest if e["role"] == "decode"]
    messages = [by_name[e["name"]] for e in decode_entries]
    bus_of = {e["name"]: e["bus"] for e in decode_entries}
    # How often the car sends each message: the manifest's PERIOD_MS, else the
    # DBC's GenMsgCycleTime, else 0 (unknown).
    period_of = {e["name"]: e["period_ms"] or by_name[e["name"]].cycle_time or 0
                 for e in decode_entries}

    # Per-bus ID lists: every manifest entry (decode + filter), grouped by its
    # bus, de-duplicated, in file order. The MCP251xFD driver receives the whole
    # bus; these are the ids the firmware's own hooks run for, and what the app
    # gets while it hasn't sent its own CAN filter.
    NUM_BUSES = 2
    hw_filter_ids = [[] for _ in range(NUM_BUSES)]
    for e in manifest:
        sid = by_name[e["name"]].frame_id & 0x7FF
        lst = hw_filter_ids[e["bus"]]
        if sid not in lst:
            lst.append(sid)
    for b, lst in enumerate(hw_filter_ids):
        if len(lst) > 255:
            sys.stderr.write("error: bus %d lists %d ids (max 255)\n"
                             % (b, len(lst)))
            sys.exit(1)

    # First pass: flatten signals (sorted by start bit) and assign global indices.
    flat_signals = []          # list of (msg, sig)
    sig_index = {}             # (msg.name, sig.name) -> global index
    msg_meta = []              # per message: dict with sig_first/sig_count/etc.

    warnings = []

    for msg in messages:
        sigs = sorted(msg.signals, key=lambda s: s.start)
        sig_first = len(flat_signals)
        checksum_idx = -1
        counter_idx = -1
        checksum_algo = "DBC_CKSUM_NONE"

        for sig in sigs:
            bo = signal_byte_order(sig)
            if bo not in ("little_endian", "big_endian"):
                sys.stderr.write(
                    "error: signal %s.%s has unknown byte_order=%s\n"
                    % (msg.name, sig.name, bo))
                sys.exit(1)

            if max(signal_bit_positions(sig)) >= 64:
                sys.stderr.write("error: signal %s.%s runs past the 8-byte frame buffer\n"
                                 % (msg.name, sig.name))
                sys.exit(1)

            gidx = len(flat_signals)
            sig_index[(msg.name, sig.name)] = gidx
            flat_signals.append((msg, sig))

            if detect_checksum(msg, sig):
                if checksum_idx != -1:
                    warnings.append("multiple checksum candidates in %s" % msg.name)
                checksum_idx = gidx
                checksum_algo = ("DBC_CKSUM_SCCM_RIGHT" if msg.name == "SCCM_rightStalk"
                                 else "DBC_CKSUM_TESLA_BYTESUM")
            elif sig.name.endswith("Checksum") or sig.name.endswith("CRC") \
                    or sig.name.endswith("Crc"):
                # Ambiguous near-miss: a *Checksum that is not 8-bit/LE, or a CRC.
                warnings.append("ignoring non-standard checksum-like signal %s.%s "
                                "(len=%d)" % (msg.name, sig.name, sig.length))

            if detect_counter(msg, sig):
                counter_idx = gidx

        msg_meta.append({
            "msg": msg,
            "sig_first": sig_first,
            "sig_count": len(sigs),
            "checksum_algo": checksum_algo,
            "checksum_sig": checksum_idx,
            "counter_sig": counter_idx,
        })

    # Second pass: resolve mux selector per signal.
    def mux_info(msg, sig):
        ids = getattr(sig, "multiplexer_ids", None)
        if not ids:
            return (-1, -1)
        # Find the message's multiplexer (selector) signal.
        sel = None
        for s in msg.signals:
            if getattr(s, "is_multiplexer", False):
                sel = s
                break
        if sel is None:
            warnings.append("muxed signal %s.%s has no selector" % (msg.name, sig.name))
            return (-1, -1)
        return (sig_index[(msg.name, sel.name)], int(ids[0]))

    for w in warnings:
        sys.stderr.write("warning: %s\n" % w)

    # --- Emit header ---
    h = []
    h.append("// AUTO-GENERATED by tools/gen_dbc.py -- DO NOT EDIT.")
    h.append("// source: %s + dbc/used_messages.txt" % os.path.basename(dbc_path))
    h.append("// Committed so a clean (Python-less) checkout still builds.")
    h.append("#pragma once")
    h.append("")
    h.append("#include <stdint.h>")
    h.append("")
    h.append("typedef enum {")
    h.append("    DBC_CKSUM_NONE = 0,")
    h.append("    DBC_CKSUM_TESLA_BYTESUM = 1,")
    h.append("    DBC_CKSUM_SCCM_RIGHT = 2, // 0x229 lookup, not the byte-sum")
    h.append("} dbc_checksum_algo_t;")
    h.append("")
    h.append("typedef struct {")
    h.append("    const char *name;")
    h.append("    uint16_t start_bit;   // little-endian: LSB. big-endian (Motorola): MSB")
    h.append("    uint8_t  length;      // signal width in bits")
    h.append("    uint8_t  is_signed;   // 1 = two's complement")
    h.append("    uint8_t  big_endian;  // 1 = Motorola. Bits walk down the byte, then to the next.")
    h.append("    double   scale;       // phys = raw * scale + offset")
    h.append("    double   offset;")
    h.append("    int16_t  mux_sel_sig; // g_dbc_signals index of selector, or -1")
    h.append("    int32_t  mux_val;     // selector value enabling this signal, or -1")
    h.append("} dbc_signal_t;")
    h.append("")
    h.append("typedef struct {")
    h.append("    const char *name;")
    h.append("    uint32_t id;")
    h.append("    uint8_t  dlc;")
    h.append("    uint8_t  default_bus;")
    h.append("    uint16_t sig_first;   // index of first signal in g_dbc_signals")
    h.append("    uint16_t sig_count;")
    h.append("    uint8_t  checksum_algo;")
    h.append("    int16_t  checksum_sig; // g_dbc_signals index, or -1")
    h.append("    int16_t  counter_sig;  // g_dbc_signals index, or -1")
    h.append("    uint16_t period_ms;    // how often the car sends it, 0 = unknown")
    h.append("} dbc_message_t;")
    h.append("")
    h.append("#define DBC_MESSAGE_COUNT %d" % len(messages))
    h.append("#define DBC_SIGNAL_COUNT  %d" % len(flat_signals))
    h.append("")
    h.append("extern const dbc_message_t g_dbc_messages[DBC_MESSAGE_COUNT];")
    h.append("extern const dbc_signal_t  g_dbc_signals[DBC_SIGNAL_COUNT];")
    h.append("")
    h.append("// Per-bus lists of the used_messages.txt ids (11-bit standard IDs).")
    h.append("// Index g_dbc_hw_filters[] by physical bus id (0=chassis, 1=vehicle).")
    h.append("// The buses are received in full; these are the ids the firmware acts")
    h.append("// on and forwards to an app that has not sent its own CAN filter.")
    h.append("typedef struct {")
    h.append("    const uint16_t *ids;")
    h.append("    uint8_t         count;")
    h.append("} dbc_hw_filter_set_t;")
    h.append("")
    h.append("#define DBC_HW_FILTER_BUS_COUNT %d" % NUM_BUSES)
    h.append("extern const dbc_hw_filter_set_t g_dbc_hw_filters[DBC_HW_FILTER_BUS_COUNT];")
    h.append("")

    # --- Emit source ---
    c = []
    c.append("// AUTO-GENERATED by tools/gen_dbc.py -- DO NOT EDIT.")
    c.append('#include "dbc_generated.h"')
    c.append("")
    c.append("const dbc_signal_t g_dbc_signals[DBC_SIGNAL_COUNT] = {")
    cur_msg = None
    for (msg, sig) in flat_signals:
        if msg.name != cur_msg:
            c.append("    // ---- %s (0x%03X) ----" % (msg.name, msg.frame_id))
            cur_msg = msg.name
        mux_sel, mux_val = mux_info(msg, sig)
        c.append('    { "%s", %d, %d, %d, %d, %s, %s, %d, %d },' % (
            sig.name, sig.start, sig.length,
            1 if sig.is_signed else 0,
            1 if signal_byte_order(sig) == "big_endian" else 0,
            c_float(sig.scale), c_float(sig.offset),
            mux_sel, mux_val))
    c.append("};")
    c.append("")
    c.append("const dbc_message_t g_dbc_messages[DBC_MESSAGE_COUNT] = {")
    for m in msg_meta:
        msg = m["msg"]
        bus = bus_of[msg.name]  # data-driven from the manifest annotation
        c.append('    { "%s", 0x%03X, %d, %d, %d, %d, %s, %d, %d, %d },' % (
            msg.name, msg.frame_id, msg.length, bus,
            m["sig_first"], m["sig_count"],
            m["checksum_algo"], m["checksum_sig"], m["counter_sig"],
            period_of[msg.name]))
    c.append("};")
    c.append("")

    # Per-bus HW acceptance-filter ID arrays + the index table.
    for b, lst in enumerate(hw_filter_ids):
        if lst:
            c.append("static const uint16_t hw_filter_bus%d_ids[] = {" % b)
            c.append("    " + ", ".join("0x%03X" % i for i in lst) + ",")
            c.append("};")
    c.append("const dbc_hw_filter_set_t g_dbc_hw_filters[DBC_HW_FILTER_BUS_COUNT] = {")
    for b, lst in enumerate(hw_filter_ids):
        arr = ("hw_filter_bus%d_ids" % b) if lst else "0"
        c.append("    { %s, %d }," % (arr, len(lst)))
    c.append("};")
    c.append("")

    os.makedirs(os.path.dirname(out_h), exist_ok=True)
    with open(out_h, "w") as f:
        f.write("\n".join(h))
    with open(out_c, "w") as f:
        f.write("\n".join(c))

    sys.stderr.write("gen_dbc: %d messages, %d signals -> %s\n"
                     % (len(messages), len(flat_signals), out_c))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dbc", required=True)
    ap.add_argument("--whitelist", required=True)
    ap.add_argument("--out-c", required=True)
    ap.add_argument("--out-h", required=True)
    args = ap.parse_args()
    generate(args.dbc, args.whitelist, args.out_c, args.out_h)


if __name__ == "__main__":
    main()
