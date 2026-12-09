#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Undo one guard of the RX watch and the RX path sequence check at a time:
rx-watch-smoke must fail on an assertion for each.

Each mutant edits a copy of the tree (kernel/, proto/, tools/) and runs the
smoke on it. A mutant passes when the smoke stops on a C assert() or on a
Python assertion of the smoke; it fails when the smoke passes (SURVIVED),
does not compile, or stops some other way (a sanitizer report, a crash).

    python3 tools/ci/rx-watch-mutants.py [--list] [-j N] [name...]

Not covered, as the smoke cannot run them: the real NHI (schedule_work(),
tbv_ring_rearm_int() and work_pending() are stand-ins, nothing is checked
against drivers/thunderbolt/nhi.c), locking beyond the ring lock's
nesting, and the static_assert()s on TBV_RX_SEQ_LOST_BITS, which only the
kernel build checks. tbv_path_rx_seq_forget() clearing the record alone is
an equivalent mutant: the first frame after it starts a sequence, which
clears the record too, so it is undone together with that clear.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SMOKE = 'tools/ci/rx-watch-smoke.py'

# name: (file, [(old, new), ...]); every old text occurs exactly once.
MUTANTS = {
    # --- Detection (path.c) ---
    # A tail back at the same index with frames taken counts as a stall.
    'det-no-counter-check': ('kernel/path.c', [
        ("\tif (completed != last_completed) {\n\t\t*alias = true;", "\tif (0) {\n\t\t*alias = true;")]),
    'det-counter-not-stored': ('kernel/path.c', [
        ("\tpath->rx_watch_completed = completed;\n", "")]),
    'det-no-alias-count': ('kernel/path.c', [
        ("\t\tatomic64_inc(&path->rx_watch_alias);\n", "")]),

    # --- Recovery (path.c) ---
    # Frames taken by polling beside the ring's work, as before.
    'rec-poll-inline': ('kernel/path.c', [
        ("\t\t\t\tqueued = schedule_work(&ring->work);",
         "\t\t\t\twhile (path->ring_ops->poll(ring))\n\t\t\t\t\t;")]),
    'rec-no-running-guard': ('kernel/path.c', [
        ("\t\t\tif (running)\n\t\t\t\tqueued = schedule_work(&ring->work);",
         "\t\t\tif (1)\n\t\t\t\tqueued = schedule_work(&ring->work);")]),
    'rec-no-rearm': ('kernel/path.c', [
        ("\t\ttbv_ring_count_rearm(path->rx_irq_rearm_why,\n\t\t\t\t     tbv_ring_rearm_int(ring,\n\t\t\t\t\t\t\t!path->rx_progress_use));\n", "")]),
    'rec-refire-next-tick': ('kernel/path.c', [
        ("\t\tdone = false;\n\t} else if (alias) {", "\t} else if (alias) {")]),

    # --- Late work (path.c; review finding 3) ---
    # A pending work is taken for a dead interrupt, as before.
    'late-no-pending-check': ('kernel/path.c', [
        ("\tif (stalled && !path->rx_progress_use && work_pending(&ring->work)) {",
         "\tif (stalled && !path->rx_progress_use && 0) {")]),
    # With native_rx_progress the ring's work is not the consumer.
    'late-checks-progress-rings': ('kernel/path.c', [
        ("\tif (stalled && !path->rx_progress_use && work_pending(&ring->work)) {",
         "\tif (stalled && work_pending(&ring->work)) {")]),
    'late-not-counted': ('kernel/path.c', [
        ("\t\tatomic64_inc(&path->rx_watch_work_late);\n", "")]),
    'late-refires-next-tick': ('kernel/path.c', [
        ("\t\tatomic64_inc(&path->rx_watch_work_late);\n\t\tdone = false;\n",
         "\t\tatomic64_inc(&path->rx_watch_work_late);\n")]),

    # --- Reordered frames (path.c) ---
    'seq-no-reorder': ('kernel/path.c', [
        ("\t\tif (lost && behind <= window &&\n", "\t\tif (lost && behind <= window && 0 &&\n")]),
    # Any frame behind is reordered, counted lost or not (review finding 1).
    'seq-reorder-any-behind': ('kernel/path.c', [
        ("\t\tif (lost && behind <= window &&\n\t\t    test_bit(seq % TBV_RX_SEQ_LOST_BITS, path->rx_data_seq_lost)) {",
         "\t\tif (lost && behind <= window) {")]),
    # A second copy of a reordered frame counts again.
    'seq-reorder-keeps-bit': ('kernel/path.c', [
        ("\t\t\t__clear_bit(seq % TBV_RX_SEQ_LOST_BITS,\n\t\t\t\t    path->rx_data_seq_lost);\n", "")]),
    'seq-reorder-returns-own-credit': ('kernel/path.c', [
        ("\t\t\tatomic64_inc(&path->data_rx_reordered);\n\t\t\treturn 0;",
         "\t\t\tatomic64_inc(&path->data_rx_reordered);\n\t\t\treturn 1;")]),
    'seq-reorder-moves-expected': ('kernel/path.c', [
        ("\t\t\tatomic64_inc(&path->data_rx_reordered);\n\t\t\treturn 0;",
         "\t\t\tatomic64_inc(&path->data_rx_reordered);\n\t\t\tpath->rx_data_seq_next = (seq + 1) & TBV_NATIVE_DATA_PATH_SEQ_MASK;\n\t\t\treturn 0;")]),
    # data_rx_lost goes down again (review finding 2), per path or host-wide.
    'seq-reorder-decrements-lost': ('kernel/path.c', [
        ("\t\t\tatomic64_inc(&path->data_rx_reordered);\n\t\t\treturn 0;",
         "\t\t\tatomic64_inc(&path->data_rx_reordered);\n\t\t\tatomic64_dec_if_positive(&path->data_rx_lost);\n\t\t\treturn 0;")]),
    'seq-reorder-decrements-global-lost': ('kernel/path.c', [
        ("\t\t\tif (state)\n\t\t\t\tatomic64_inc(&state->data_rx_reordered);\n",
         "\t\t\tif (state) {\n\t\t\t\tatomic64_inc(&state->data_rx_reordered);\n\t\t\t\tatomic64_dec_if_positive(&state->data_rx_lost);\n\t\t\t}\n")]),
    'seq-no-reordered-count': ('kernel/path.c', [
        ("\t\t\tatomic64_inc(&path->data_rx_reordered);\n", "")]),
    'seq-no-global-reordered-count': ('kernel/path.c', [
        ("\t\t\tif (state)\n\t\t\t\tatomic64_inc(&state->data_rx_reordered);\n", "")]),
    'seq-behind-no-wrap-mask': ('kernel/path.c', [
        ("\t\tbehind = (path->rx_data_seq_next - seq) &\n\t\t\t TBV_NATIVE_DATA_PATH_SEQ_MASK;",
         "\t\tbehind = path->rx_data_seq_next - seq;")]),
    'seq-behind-strict': ('kernel/path.c', [
        ("lost && behind <= window", "lost && behind < window")]),

    # --- The record of frames counted lost (path.c, tbv.h; finding 1) ---
    'seq-gap-not-marked': ('kernel/path.c', [
        ("\ttbv_path_rx_seq_mark_lost(path, path->rx_data_seq_next, lost);\n\t__clear_bit",
         "\t__clear_bit")]),
    # A frame taken in order leaves its slot as the number a ring earlier had it.
    'seq-own-bit-kept': ('kernel/path.c', [
        ("\ttbv_path_rx_seq_mark_lost(path, path->rx_data_seq_next, lost);\n\t__clear_bit(seq % TBV_RX_SEQ_LOST_BITS, path->rx_data_seq_lost);\n",
         "\ttbv_path_rx_seq_mark_lost(path, path->rx_data_seq_next, lost);\n")]),
    'seq-tail-not-marked': ('kernel/path.c', [
        ("\t\t\ttbv_path_rx_seq_mark_lost(path, path->rx_data_seq_next,\n\t\t\t\t\t\t  lost);\n", "")]),
    'seq-restart-keeps-record': ('kernel/path.c', [
        ("\t\t/* A new incarnation: nothing of it was counted lost yet. */\n\t\tbitmap_zero(path->rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);\n", "")]),
    'seq-forget-and-start-keep-record': ('kernel/path.c', [
        ("\tpath->rx_data_seq_valid = false;\n\tbitmap_zero(path->rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);\n}",
         "\tpath->rx_data_seq_valid = false;\n}"),
        ("\t\t/* A new incarnation: nothing of it was counted lost yet. */\n\t\tbitmap_zero(path->rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);\n",
         "\t\tif (path->rx_data_seq_valid)\n\t\t\tbitmap_zero(path->rx_data_seq_lost, TBV_RX_SEQ_LOST_BITS);\n")]),
    # A path reset forgets the sequence but not the record.
    'reset-skips-forget': ('kernel/path.c', [
        ("\tpath->rx_data_seq_next = 0;\n\ttbv_path_rx_seq_forget(path);\n",
         "\tpath->rx_data_seq_next = 0;\n\tpath->rx_data_seq_valid = false;\n")]),
    'reset-drop-skips-forget': ('kernel/path.c', [
        ("\t\ttbv_path_rx_seq_forget(path);\n\t\tpath->rx_raw_pending = false;\n",
         "\t\tpath->rx_data_seq_valid = false;\n\t\tpath->rx_raw_pending = false;\n")]),
    'record-768-bits': ('kernel/tbv.h', [
        ("#define TBV_RX_SEQ_LOST_BITS 1024\n", "#define TBV_RX_SEQ_LOST_BITS 768\n")]),
    'record-512-bits': ('kernel/tbv.h', [
        ("#define TBV_RX_SEQ_LOST_BITS 1024\n", "#define TBV_RX_SEQ_LOST_BITS 512\n")]),

    # --- Gaps and restarts (path.c) ---
    'seq-gap-strict': ('kernel/path.c', [
        ("\tif (!path->rx_data_seq_valid || lost > window) {",
         "\tif (!path->rx_data_seq_valid || lost >= window) {")]),
    'seq-gap-no-credit': ('kernel/path.c', [
        ("\treturn 1 + lost;\n}", "\treturn 1;\n}")]),
    'seq-no-restart-count': ('kernel/path.c', [
        ("\t\t\tatomic64_inc(&path->data_rx_seq_restart);\n", "")]),
    'seq-no-global-restart-count': ('kernel/path.c', [
        ("\t\t\tif (state)\n\t\t\t\tatomic64_inc(&state->data_rx_seq_restart);\n", "")]),
    # The first frame of a path counts as a restart.
    'seq-restart-counts-start': ('kernel/path.c', [
        ("\t\tif (path->rx_data_seq_valid) {\n\t\t\tif (state)\n\t\t\t\tatomic64_inc(&state->data_rx_seq_restart);",
         "\t\tif (1) {\n\t\t\tif (state)\n\t\t\t\tatomic64_inc(&state->data_rx_seq_restart);")]),
    'seq-ring-loop-checked': ('kernel/path.c', [
        ("\t\tif (!path->rail || !path->rail->peer)\n\t\t\treturn 1;\n",
         "\t\tif (!path->rail || !path->rail->peer)\n\t\t\treturn tbv_path_rx_note_seq(path, buf);\n")]),

    # --- Debugfs and counters ---
    'dbg-no-watch-alias': ('kernel/debugfs.c', [
        (" watch_alias=%lld work_late", " work_late")]),
    'dbg-no-work-late': ('kernel/debugfs.c', [
        (" work_late=%lld\\n", "\\n")]),
    'dbg-no-reordered': ('kernel/debugfs.c', [
        (" data_rx_reordered=%lld", "")]),
    'dbg-no-seq-restart': ('kernel/debugfs.c', [
        (" data_rx_seq_restart=%lld", "")]),
    'cnt-no-global-reordered': ('kernel/counters.h', [
        ("\tC(data_rx_reordered) \\\n", "")]),
    'cnt-no-global-seq-restart': ('kernel/counters.h', [
        ("\tC(data_rx_seq_restart) \\\n", "")]),

    # --- Periods (path.c; finding 4) ---
    'per-1000': ('kernel/path.c', [
        ("#define TBV_RX_WATCH_MS 250\n", "#define TBV_RX_WATCH_MS 1000\n")]),
    'per-tx-irq-2-periods': ('kernel/path.c', [
        ("#define TBV_TX_IRQ_WATCH_PERIODS (TBV_TX_IRQ_WATCH_MS / TBV_RX_WATCH_MS)",
         "#define TBV_TX_IRQ_WATCH_PERIODS 2")]),
    'per-tx-irq-64-per-period': ('kernel/path.c', [
        ("#define TBV_TX_IRQ_WATCH_MIN_FRAMES (64 * TBV_RX_WATCH_MS / 1000)",
         "#define TBV_TX_IRQ_WATCH_MIN_FRAMES 64")]),
    # The stale window's top drops to 2.25 s, as the period change left it.
    'tx-stale-2000': ('kernel/path.c', [
        ("#define TBV_PATH_TX_STALE_MS 2750", "#define TBV_PATH_TX_STALE_MS 2000")]),
    'tx-stale-3000': ('kernel/path.c', [
        ("#define TBV_PATH_TX_STALE_MS 2750", "#define TBV_PATH_TX_STALE_MS 3000")]),
}


def run(name):
    path, edits = MUTANTS[name]
    with tempfile.TemporaryDirectory(prefix=f'tbv-mutant-{name}-') as tmp:
        tree = Path(tmp)
        for sub in ('kernel', 'proto', 'tools'):
            shutil.copytree(ROOT / sub, tree / sub)
        target = tree / path
        text = target.read_text()
        for old, new in edits:
            if text.count(old) != 1:
                return name, False, f'SETUP ERROR: found {text.count(old)} times: {old[:60]!r}'
            text = text.replace(old, new)
        target.write_text(text)
        r = subprocess.run([sys.executable, str(tree / SMOKE)], capture_output=True, text=True)
    out = r.stdout + r.stderr
    if not r.returncode:
        return name, False, 'SURVIVED'
    if 'error:' in out and 'Assertion' not in out and 'AssertionError' not in out:
        return name, False, 'COMPILE ERROR'
    c_assert = [l for l in out.splitlines() if 'Assertion `' in l]
    py_assert = [l for l in out.splitlines() if l.startswith('AssertionError')]
    if c_assert:
        return name, True, 'killed: ' + c_assert[0].split('smoke.c:')[-1].strip()
    if py_assert:
        return name, True, 'killed: ' + py_assert[0].strip()
    tail = [l for l in out.splitlines() if l.strip()][-1:] or ['']
    return name, False, 'FAILED WITHOUT AN ASSERTION: ' + tail[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('names', nargs='*')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('-j', type=int, default=os.cpu_count() or 1)
    args = ap.parse_args()
    if args.list:
        print('\n'.join(MUTANTS))
        return 0
    names = args.names or list(MUTANTS)
    unknown = [n for n in names if n not in MUTANTS]
    if unknown:
        ap.error(f'unknown mutants: {", ".join(unknown)}')
    bad = 0
    with ThreadPoolExecutor(max_workers=args.j) as pool:
        for name, ok, what in pool.map(run, names):
            print(f'{name}: {what}', flush=True)
            bad += not ok
    print(f'rx watch mutants: {len(names) - bad}/{len(names)} killed on an assertion')
    return 1 if bad else 0


sys.exit(main())
