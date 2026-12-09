#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Undo one guard of the ib_device kept without a link at a time:
device-keep-smoke must fail on an assertion for each.

Each mutant edits a copy of the tree (kernel/, proto/, tools/) and runs the
smoke on it. A mutant passes when the smoke stops on a C assert() or on a
Python assertion of the smoke; it fails when the smoke passes (SURVIVED),
does not compile, or stops some other way (a sanitizer report, a crash).

    python3 tools/ci/device-keep-mutants.py [--list] [-j N] [name...]

Not covered, as the smoke cannot run them: the RDMA core (registration,
ib_dispatch_event(), the GID table, rdma_cm), the PCI bus notifier and a
real NHI unbind, RCU and memory ordering (synchronize_rcu() only counts),
the netdev attach and detach, and the workqueue that binds waiting QPs
(tbv_qp_rebind_waiting() itself is run). Those are checked in the source
only, by the smoke's Python half. Mutants that would only crash the C (a
NULL rail dereferenced) are left out: the runner counts a crash as a
survivor; the guards they would remove are checked in the source instead.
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
SMOKE = 'tools/ci/device-keep-smoke.py'

# name: (file, [(old, new), ...][, smoke]); every old text occurs exactly
# once. The smoke is device-keep-smoke unless the mutant names another.
MUTANTS = {
    # --- Whether a device is kept (tbv_ibdev_keeps_locked()) ---
    'keep-ignores-nhi-gone': ('kernel/ibdev.c', [
        ("dev->xdomain && dev->nhi_watched && !dev->nhi_gone &&",
         "dev->xdomain && dev->nhi_watched &&")]),
    'keep-unwatched-nhi': ('kernel/ibdev.c', [
        ("dev->xdomain && dev->nhi_watched && !dev->nhi_gone &&",
         "dev->xdomain && !dev->nhi_gone &&")]),
    'keep-loopback-rail': ('kernel/ibdev.c', [
        ("dev->xdomain && dev->nhi_watched && !dev->nhi_gone &&",
         "dev->nhi_watched && !dev->nhi_gone &&")]),
    'keep-while-unloading': ('kernel/ibdev.c', [
        ("return READ_ONCE(device_keep) && state->register_enabled &&",
         "return READ_ONCE(device_keep) &&")]),
    'keep-ignores-param': ('kernel/ibdev.c', [
        ("return READ_ONCE(device_keep) && state->register_enabled &&",
         "return state->register_enabled &&")]),
    'keep-dying': ('kernel/ibdev.c', [
        ("!dev->nhi_gone &&\n\t       !dev->dying;", "!dev->nhi_gone;")]),

    # --- Which kept device a rail takes (tbv_ibdev_find_kept_locked()) ---
    'find-takes-linked': ('kernel/ibdev.c', [
        ("if (dev->rail || dev->dying || dev->nhi_gone ||",
         "if (dev->dying || dev->nhi_gone ||")]),
    'find-nhi-gone': ('kernel/ibdev.c', [
        ("if (dev->rail || dev->dying || dev->nhi_gone ||",
         "if (dev->rail || dev->dying ||")]),
    'find-any-nhi': ('kernel/ibdev.c', [
        ("\t\t    dev->nhi != nhi || dev->lane != lane)", "\t\t    dev->lane != lane)")]),
    'find-any-lane': ('kernel/ibdev.c', [
        ("\t\t    dev->nhi != nhi || dev->lane != lane)", "\t\t    dev->nhi != nhi)")]),
    'find-no-name-first': ('kernel/ibdev.c', [
        ("\t\tif (!strcmp(dev->name, name))\n\t\t\treturn dev;\n", "")]),
    'find-last-not-first': ('kernel/ibdev.c', [
        ("\t\tif (!any)\n\t\t\tany = dev;", "\t\tany = dev;")]),

    # --- A kept device's rail and GSI QP (keep, adopt, port state) ---
    'keep-rail-stays': ('kernel/ibdev.c', [
        ("\tWRITE_ONCE(rail->ibdev, NULL);\n\tdev->rail = NULL;", "\tWRITE_ONCE(rail->ibdev, NULL);")]),
    'keep-gsi-stays-bound': ('kernel/ibdev.c', [
        ("\tif (gsi && gsi->rail == rail) {", "\tif (0 && gsi && gsi->rail == rail) {")]),
    'adopt-gsi-unbound': ('kernel/ibdev.c', [
        ("\tif (gsi && !gsi->rail) {", "\tif (0 && gsi && !gsi->rail) {")]),
    'adopt-gsi-no-ref': ('kernel/ibdev.c', [
        ("\t\trefcount_inc(&rail->refcnt);\n\t\tgsi->rail_binding_counted = false;\n\t\tWRITE_ONCE(gsi->rail, rail);",
         "\t\tgsi->rail_binding_counted = false;\n\t\tWRITE_ONCE(gsi->rail, rail);")]),
    'port-always-active': ('kernel/ibdev.c', [
        ("active = tbv_ibdev_rail_publish_ready_locked(dev->state, dev->rail);",
         "(void)tbv_ibdev_rail_publish_ready_locked(dev->state, dev->rail);\n\tactive = true;")]),

    # --- What becomes of a lost link's QP (tbv_qp_link_lost_locked()) ---
    'lost-never-waits': ('kernel/ibdev.c', [
        ("\t\treturn TBV_QP_LOST_WAIT;\n\treturn TBV_QP_LOST_UNBIND;",
         "\t\treturn TBV_QP_LOST_UNBIND;\n\treturn TBV_QP_LOST_UNBIND;")]),
    'lost-routed-waits': ('kernel/ibdev.c', [
        ("\tif (tqp->type != IB_QPT_GSI && !READ_ONCE(tqp->route_dst) &&\n\t    !tbv_dmabuf_verbs_enabled() &&",
         "\tif (tqp->type != IB_QPT_GSI &&\n\t    !tbv_dmabuf_verbs_enabled() &&")]),
    'lost-dmabuf-waits': ('kernel/ibdev.c', [
        ("\t    !tbv_dmabuf_verbs_enabled() &&\n\t    READ_ONCE(tqp->state) != IB_QPS_ERR && rail->peer &&",
         "\t    READ_ONCE(tqp->state) != IB_QPS_ERR && rail->peer &&")]),
    'lost-err-waits': ('kernel/ibdev.c', [
        ("\t    READ_ONCE(tqp->state) != IB_QPS_ERR && rail->peer &&", "\t    rail->peer &&")]),
    'lost-loop-waits': ('kernel/ibdev.c', [
        ("\t    rail->peer->remote_host_known &&\n\t    !tbv_peer_is_self_locked(rail->peer))",
         "\t    rail->peer->remote_host_known)")]),
    'lost-dying-moves': ('kernel/ibdev.c', [
        ("\tif (dev->dying)\n\t\treturn TBV_QP_LOST_KEEP;\n", "")]),
    'lost-removing-home-errs': ('kernel/ibdev.c', [
        ("return home != rail && !home->removing ? TBV_QP_LOST_HOME :",
         "return home != rail ? TBV_QP_LOST_HOME :")]),
    'lost-any-rail': ('kernel/ibdev.c', [
        ("\tif (tqp->rail != rail)\n\t\treturn TBV_QP_LOST_KEEP;", "\tif (0)\n\t\treturn TBV_QP_LOST_KEEP;")]),

    # --- The move, the wait and the release (tbv_qp_release_foreign_rail()) ---
    'release-kept-no-sibling': ('kernel/ibdev.c', [
        ("\tif (lost != TBV_QP_LOST_KEEP)\n\t\tnext = tbv_qp_sibling_rail_locked(",
         "\tif (lost == TBV_QP_LOST_HOME)\n\t\tnext = tbv_qp_sibling_rail_locked(")]),
    'release-wait-stays-bound': ('kernel/ibdev.c', [
        ("\t} else if (lost == TBV_QP_LOST_WAIT) {\n\t\tcounted = tbv_qp_unbind_lost_rail_locked(tqp, rail);\n\t}",
         "\t}")]),
    'release-wait-no-resend': ('kernel/ibdev.c', [
        ("\t\ttbv_qp_schedule_timeout_now(tqp);\n\t\treturn;\n\t}\n\tif (next) {",
         "\t\treturn;\n\t}\n\tif (next) {")]),
    'release-wait-no-grace': ('kernel/ibdev.c', [
        ("\t\tsynchronize_rcu();\n\t\ttbv_rail_release_binding(rail, counted);\n\t\t/*",
         "\t\ttbv_rail_release_binding(rail, counted);\n\t\t/*")]),
    'release-err-stays-bound': ('kernel/ibdev.c', [
        ("\t\t/* In ERR, or on its way there: nothing to wait for. */\n\t\tcounted = tbv_qp_unbind_lost_rail_locked(tqp, rail);\n\t\tmoved = true;\n",
         "")]),
    'release-keep-errs': ('kernel/ibdev.c', [
        ("\tif (lost == TBV_QP_LOST_KEEP)\n\t\treturn;\n\ttbv_qp_mark_error(tqp);", "\ttbv_qp_mark_error(tqp);")]),
    'unbind-no-last-host': ('kernel/ibdev.c', [
        ("\ttqp->last_host_known = rail->peer && rail->peer->remote_host_known;",
         "\ttqp->last_host_known = false;")]),
    'unbind-stays-counted': ('kernel/ibdev.c', [
        ("\ttqp->rail_binding_counted = false;\n\tWRITE_ONCE(tqp->rail, NULL);", "\tWRITE_ONCE(tqp->rail, NULL);")]),
    'unbind-drops-uncounted': ('kernel/ibdev.c', [
        ("\tbool counted = tqp->rail_binding_counted;\n\n\tlockdep_assert_held(&tqp->owner->lock);\n\n\ttqp->last_host_known",
         "\tbool counted = false;\n\n\tlockdep_assert_held(&tqp->owner->lock);\n\n\ttqp->last_host_known")]),

    # --- A waiting QP: its paths, and its binding when a link is back ---
    'waits-in-err': ('kernel/ibdev.c', [
        ("READ_ONCE(tqp->state) != IB_QPS_ERR && !READ_ONCE(tqp->closing);", "!READ_ONCE(tqp->closing);")]),
    'waits-routed': ('kernel/ibdev.c', [
        ("\t       tqp->type != IB_QPT_GSI && !READ_ONCE(tqp->route_dst) &&\n\t       !tbv_dmabuf_verbs_enabled() &&",
         "\t       tqp->type != IB_QPT_GSI &&\n\t       !tbv_dmabuf_verbs_enabled() &&")]),
    'waits-without-host': ('kernel/ibdev.c', [
        ("return !tqp->rail && tqp->last_host_known &&", "return !tqp->rail &&")]),
    'rebind-no-resend': ('kernel/ibdev.c', [
        ("\t\ttqp->base.qp_num, peer_id, rail_id);\n\ttbv_qp_schedule_timeout_now(tqp);",
         "\t\ttqp->base.qp_num, peer_id, rail_id);")]),
    'rebind-uncounted': ('kernel/ibdev.c', [
        ("\t\ttqp->rail_binding_counted = counted;\n\t\tWRITE_ONCE(tqp->rail, next);",
         "\t\tWRITE_ONCE(tqp->rail, next);")]),
    'collect-unbound-none': ('kernel/ibdev.c', [
        ("\t} else if (tqp->last_host_known) {\n\t\t/* Unbound: every link to the host it was on. */",
         "\t} else if (0) {\n\t\t/* Unbound: every link to the host it was on. */")]),
    'collect-unbound-wrong-host': ('kernel/ibdev.c', [
        ("\t\thost = tqp->last_host;", "\t\thost = tqp->owner->native_host_id;")]),

    # --- Checked in the source only (the smoke's Python half) ---
    'control-unbound-deref': ('kernel/ibdev.c', [
        ("\tif (!tqp->rail)\n\t\tgoto other_links;\n", "")]),
    'keep-no-port-err': ('kernel/ibdev.c', [
        ("\t\t\t\ttbv_ibdev_port_event(dev, IB_EVENT_PORT_ERR);\n", "")]),
    'keep-gids-stay': ('kernel/ibdev.c', [
        ("\t\t\t\tif (ndev)\n\t\t\t\t\troce_del_all_netdev_gids(&dev->base, 1,\n\t\t\t\t\t\t\t\t ndev);\n", "")]),
    'keep-event-no-ref': ('kernel/ibdev.c', [
        ("\t\t\theld = ib_device_try_get(&dev->base);\n\t\t\tndev = dev->netdev;", "\t\t\tndev = dev->netdev;")]),
    'keep-gsi-no-grace': ('kernel/ibdev.c', [
        ("\t\t\t\tsynchronize_rcu();\n\t\t\t\ttbv_rail_release_binding(rail, gsi_counted);",
         "\t\t\t\ttbv_rail_release_binding(rail, gsi_counted);")]),
    'adopt-no-port-active': ('kernel/ibdev.c', [
        ("\t\t\ttbv_ibdev_port_event(dev, IB_EVENT_PORT_ACTIVE);\n", "")]),
    'adopt-no-gid-rescan': ('kernel/ibdev.c', [
        ("\t\t\tif (!ret && tbv_ibdev_netdev_name())\n\t\t\t\trdma_roce_rescan_port(&dev->base, 1);\n", "")]),
    'rail-up-no-unpark': ('kernel/ibdev.c', [
        ("\t\tqueue_work(state->workqueue, &state->ibdev_unpark_work);\n\treturn ret;",
         "\t\tret = ret;\n\treturn ret;")]),
    'nhi-unbind-ignored': ('kernel/ibdev.c', [
        ("if (action == BUS_NOTIFY_UNBIND_DRIVER ||\n\t    action == BUS_NOTIFY_DEL_DEVICE)",
         "if (action == BUS_NOTIFY_DEL_DEVICE)")]),
    'nhi-unbind-keeps-kept': ('kernel/ibdev.c', [
        ("\t\t\tif (!pos->rail && !dev)\n\t\t\t\tdev = pos;", "\t\t\tif (0 && !pos->rail && !dev)\n\t\t\t\tdev = pos;")]),
    'stop-keeps-nhi-notifier': ('kernel/ibdev.c', [
        ("\t\tbus_unregister_notifier(&pci_bus_type, &state->ibdev_nhi_nb);\n", "")]),
    'hw-stats-unlocked': ('kernel/ibdev.c', [
        ("\tmutex_lock(&dev->state->lock);\n\tif (!dev->rail) {\n\t\tmutex_unlock(&dev->state->lock);",
         "\tif (!dev->rail) {\n\t\tmutex_unlock(&dev->state->lock);")]),
    'route-by-dest-reads-rail': ('kernel/ibdev.c', [
        ("(rdma_ah_get_ah_flags(ah) & IB_AH_GRH) && dev->xdomain;",
         "(rdma_ah_get_ah_flags(ah) & IB_AH_GRH) && dev->rail;")]),
    'select-dest-skips-unbound': ('kernel/ibdev.c', [
        ("\tif (tqp->rail && !tqp->rail->peer)\n\t\treturn 0;", "\tif (!tqp->rail || !tqp->rail->peer)\n\t\treturn 0;")]),
    'cancel-skips-unbound': ('kernel/ibdev.c', [
        ("\tif (!send || !send->tqp)\n\t\treturn;", "\tif (!send || !send->tqp || !READ_ONCE(send->tqp->rail))\n\t\treturn;")]),
    'removal-no-release': ('kernel/peer.c', [
        ("\ttbv_ibdev_release_rail_qps(state, rail);\n\t/* So does the multi-hop forwarding table. */",
         "\t/* So does the multi-hop forwarding table. */")]),
}


def run(name):
    path, edits, *smoke = MUTANTS[name]
    smoke = smoke[0] if smoke else SMOKE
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
        r = subprocess.run([sys.executable, str(tree / smoke)], capture_output=True, text=True)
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
    print(f'device keep mutants: {len(names) - bad}/{len(names)} killed on an assertion')
    return 1 if bad else 0


sys.exit(main())
