#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Undo one guard of the ib_device kept without a link at a time:
device-keep-smoke must fail on an assertion for each.

Each mutant edits a copy of the tree (kernel/, proto/, tools/) and runs the
smoke on it. A mutant passes when the smoke stops on a C assert() or on a
Python assertion of the smoke; it fails when the smoke passes (SURVIVED),
does not compile, or stops some other way (a sanitizer report, a crash).

    python3 tools/ci/device-keep-mutants.py [--list] [-j N] [--tmpdir DIR] [name...]

Each mutant's tree copy and the smoke's C build go under --tmpdir, else
$TBV_CI_TMPDIR, else .ci-tmp/ in this tree; never the system temp
directory.

Not covered, as the smoke cannot run them: the RDMA core (registration,
ib_dispatch_event(), the GID table, rdma_cm, ib_cm and the MAD layer),
the PCI bus and reboot notifiers and a real NHI unbind or shutdown
(the driver core: tbv_service_release_nhi() runs over a stand-in driver
and device list), RTNL and the netdev notifier, RCU and memory ordering
(synchronize_rcu() only counts), the netdev attach and detach, the ACK
timer and requester timeout that send a kept post again, and the
workqueue that binds waiting QPs (tbv_qp_rebind_waiting() itself is
run). The C half runs the
decisions: tbv_unpost_send_decide(), tbv_read_requeue_decide(),
tbv_qp_post_waits() with tbv_qp_link_going_locked(),
tbv_select_gsi_path_locked(),
tbv_ibdev_report_port(), tbv_ibdev_next_kept_locked(),
tbv_ibdev_reboot_locked(), tbv_mad_ibdev_locked() with
tbv_ibdev_holds_gid() and tbv_ibdev_unlist_locked() (which device's GSI QP
takes a received MAD; rdma_find_gid_by_port() is a stand-in GID table),
the MAD sender cache (tbv_rx_note_mad_src(), tbv_mad_src_note_locked(),
tbv_mad_src_host_locked() through tbv_resolve_dest_host_locked(),
tbv_ibdev_forget_host_locked()), and for a QP created on a device with no bindable link of its own (kept,
or its link resetting) tbv_ibdev_link_bindable_locked(),
tbv_qp_creates_unbound_locked(), tbv_qp_rtr_needs_dest() and
tbv_qp_select_dest_rail_locked() with tbv_qp_route_locked() (the routing
table itself is a stand-in; route-exclusive-smoke runs the real one).
A second C program runs service.c: tbv_service_probe_check() and
tbv_service_xd_nhi() (a probe on an unplugged or removed XDomain), and
tbv_service_release_nhi() with tbv_service_on_nhi() and
tbv_service_release_one() (the walk over the bus, the device lock that
waits for a probe under way, and the unbind of what it bound).
tbv_create_qp() and tbv_modify_qp() asking them are checked in the source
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

    # --- A post while its QP waits (finding 1) ---
    'post-wait-not-kept': ('kernel/ibdev.c', [
        ("\tif (waits && resends)\n\t\treturn TBV_UNPOST_POSTED;\n\tif (can_unpost)",
         "\tif (can_unpost)")]),
    'post-wait-kept-without-timer': ('kernel/ibdev.c', [
        ("\tif (waits && resends)\n\t\treturn TBV_UNPOST_POSTED;", "\tif (waits)\n\t\treturn TBV_UNPOST_POSTED;")]),
    'post-last-not-unposted': ('kernel/ibdev.c', [
        ("\tif (can_unpost)\n\t\treturn TBV_UNPOST_DONE;\n", "")]),
    'read-wait-not-requeued': ('kernel/ibdev.c', [
        ("return retried || (waits && resends);", "return retried;")]),
    'read-wait-requeued-without-timer': ('kernel/ibdev.c', [
        ("return retried || (waits && resends);", "return retried || waits;")]),
    # Hardware T4: a post while its QP is still bound to a link going away
    # or resetting.
    'post-waits-ignores-going': ('kernel/ibdev.c', [
        ("\treturn tbv_qp_waits_for_link_locked(tqp) ||\n\t       tbv_qp_link_going_locked(tqp);",
         "\treturn tbv_qp_waits_for_link_locked(tqp);")]),
    'post-waits-ignores-unbound': ('kernel/ibdev.c', [
        ("\treturn tbv_qp_waits_for_link_locked(tqp) ||\n\t       tbv_qp_link_going_locked(tqp);",
         "\treturn tbv_qp_link_going_locked(tqp);")]),
    'link-going-ignores-removing': ('kernel/ibdev.c', [
        ("\tif (rail->removing) {\n\t\tif (!rail->peer->remote_host_known)",
         "\tif (0) {\n\t\tif (!rail->peer->remote_host_known)")]),
    'link-going-ignores-reset': ('kernel/ibdev.c', [
        ("\tlist_for_each_entry(pos, &rail->peer->rails, node)\n\t\tif (tbv_rail_bindable_locked(pos))\n\t\t\treturn false;\n\treturn true;",
         "\t(void)pos;\n\treturn false;")]),
    'link-going-any-rail-up': ('kernel/ibdev.c', [
        ("\tlist_for_each_entry(pos, &rail->peer->rails, node)\n\t\tif (tbv_rail_bindable_locked(pos))\n\t\t\treturn false;\n\treturn true;",
         "\t(void)pos;\n\treturn true;")]),
    'link-going-gsi': ('kernel/ibdev.c', [
        ("\tif (!rail || !rail->peer || tqp->type == IB_QPT_GSI ||", "\tif (!rail || !rail->peer ||")]),
    'link-going-routed': ('kernel/ibdev.c', [
        ("\t    READ_ONCE(tqp->route_dst) || tbv_dmabuf_verbs_enabled() ||\n\t    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {",
         "\t    tbv_dmabuf_verbs_enabled() ||\n\t    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {")]),
    'link-going-dmabuf': ('kernel/ibdev.c', [
        ("\t    READ_ONCE(tqp->route_dst) || tbv_dmabuf_verbs_enabled() ||\n\t    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {",
         "\t    READ_ONCE(tqp->route_dst) ||\n\t    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {")]),
    'link-going-err': ('kernel/ibdev.c', [
        ("\t    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {",
         "\t    READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {")]),
    'link-going-closing': ('kernel/ibdev.c', [
        ("\t    READ_ONCE(tqp->state) == IB_QPS_ERR || READ_ONCE(tqp->closing))\n\t\treturn false;\n\tif (rail->removing) {",
         "\t    READ_ONCE(tqp->state) == IB_QPS_ERR)\n\t\treturn false;\n\tif (rail->removing) {")]),
    # Review 4, finding 6 (narrowed by review 5, finding 6): while removing,
    # a peer whose host is not known, or a loop cable back to this host
    # with no other link to it, is neither moved nor parked, so its post
    # is not kept either; a reset keeps any post.
    'link-going-self-peer': ('kernel/ibdev.c', [
        ("\t\tif (tbv_peer_is_self_locked(rail->peer))\n\t\t\treturn tbv_qp_sibling_peer_locked(tqp, rail->peer,\n\t\t\t\t\t\t\t  rail) != NULL;\n", "")]),
    'link-going-self-never': ('kernel/ibdev.c', [
        ("\t\t\treturn tbv_qp_sibling_peer_locked(tqp, rail->peer,\n\t\t\t\t\t\t\t  rail) != NULL;",
         "\t\t\treturn false;")]),
    'link-going-unknown-host': ('kernel/ibdev.c', [
        ("\t\tif (!rail->peer->remote_host_known)\n\t\t\treturn false;\n", "")]),
    'link-going-reset-checks-host': ('kernel/ibdev.c', [
        ("\t\treturn true;\n\t}\n\tlist_for_each_entry(pos, &rail->peer->rails, node)",
         "\t\treturn true;\n\t}\n\tif (!rail->peer->remote_host_known ||\n\t    tbv_peer_is_self_locked(rail->peer))\n\t\treturn false;\n\tlist_for_each_entry(pos, &rail->peer->rails, node)")]),
    'sibling-peer-takes-other-end': ('kernel/ibdev.c', [
        ("\t\t\t\t\t     tbv_loop_cable_other_end_locked(\n\t\t\t\t\t\t     tqp->owner, rail), false);",
         "\t\t\t\t\t     NULL, false);")]),
    'waits-wrapper-never': ('kernel/ibdev.c', [
        ("\twaits = tbv_qp_post_waits_locked(tqp);\n", "\twaits = false;\n")]),

    # --- A kept device's netdev and MADs (finding 2) ---
    'gsi-kept-no-route': ('kernel/ibdev.c', [
        ("if ((!home || home->xd) &&", "if (home && home->xd &&")]),
    # Which device's GSI QP takes a received MAD (tbv_mad_ibdev_locked()):
    # the first holding the destination GID (review finding 3), else the
    # first on the netdev.
    'mad-own-device': ('kernel/ibdev.c', [
        ("\t\tif (!dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;",
         "\t\tif (dev != rail->ibdev || !dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;")]),
    'mad-skips-kept': ('kernel/ibdev.c', [
        ("\t\tif (!dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;",
         "\t\tif (!dev->rail || !dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;")]),
    'mad-takes-loopback-device': ('kernel/ibdev.c', [
        ("\t\tif (!dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;",
         "\t\tif (!dev->gsi_qp)\n\t\t\tcontinue;")]),
    'mad-takes-no-gsi': ('kernel/ibdev.c', [
        ("\t\tif (!dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;",
         "\t\tif (!dev->xdomain)\n\t\t\tcontinue;")]),
    'mad-ignores-netdev': ('kernel/ibdev.c', [
        ("(READ_ONCE(dev->netdev) || !tbv_ibdev_netdev_name()))", "true)")]),
    'mad-netdev-always-required': ('kernel/ibdev.c', [
        ("(READ_ONCE(dev->netdev) || !tbv_ibdev_netdev_name()))", "READ_ONCE(dev->netdev))")]),
    'mad-loopback-to-first': ('kernel/ibdev.c', [
        ("\tif (!rail->peer->xd)\n\t\treturn rail->ibdev;\n\tlist_for_each_entry(dev, &state->mad_ibdevs",
         "\tlist_for_each_entry(dev, &state->mad_ibdevs")]),
    'mad-no-fallback': ('kernel/ibdev.c', [
        ("\treturn first ? first : rail->ibdev;", "\treturn first;")]),
    'mad-fallback-last': ('kernel/ibdev.c', [
        ("\t\tif (!first &&\n\t\t    (READ_ONCE(dev->netdev)", "\t\tif (\n\t\t    (READ_ONCE(dev->netdev)")]),
    'mad-gid-ignored': ('kernel/ibdev.c', [
        ("\t\tif (tbv_ibdev_holds_gid(dev, dgid))\n\t\t\treturn dev;",
         "\t\tif (0 && tbv_ibdev_holds_gid(dev, dgid))\n\t\t\treturn dev;")]),
    'mad-gid-before-gsi': ('kernel/ibdev.c', [
        ("\t\tif (!dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;\n\t\tif (tbv_ibdev_holds_gid(dev, dgid))\n\t\t\treturn dev;",
         "\t\tif (tbv_ibdev_holds_gid(dev, dgid))\n\t\t\treturn dev;\n\t\tif (!dev->xdomain || !dev->gsi_qp)\n\t\t\tcontinue;")]),
    'mad-gid-no-put': ('kernel/ibdev.c', [
        ("\t\treturn false;\n\trdma_put_gid_attr(attr);\n\treturn true;", "\t\treturn false;\n\treturn true;")]),
    'mad-gid-roce-v1': ('kernel/ibdev.c', [
        ("\tattr = rdma_find_gid_by_port(&dev->base, gid,\n\t\t\t\t     IB_GID_TYPE_ROCE_UDP_ENCAP, 1, NULL);",
         "\tattr = rdma_find_gid_by_port(&dev->base, gid,\n\t\t\t\t     IB_GID_TYPE_ROCE, 1, NULL);")]),
    'unlist-keeps-mad-device': ('kernel/ibdev.c', [
        ("\tlist_del_init(&dev->mad_node);\n", "")]),
    # Where a reply to a GID no host lists goes: the MAD sender cache
    # (review finding 2).
    'mad-src-ignored': ('kernel/ibdev.c', [
        ("\tif (tbv_mad_src_host_locked(state, dgid, host))\n\t\treturn true;\n", "")]),
    'mad-src-note-routed': ('kernel/ibdev.c', [
        ("\tif (hdr->routed || !rx_path->rail)\n\t\treturn;", "\tif (!rx_path->rail)\n\t\treturn;")]),
    'mad-src-note-self': ('kernel/ibdev.c', [
        ("\tif (peer && peer->xd && peer->remote_host_known &&\n\t    !tbv_peer_is_self_locked(peer))",
         "\tif (peer && peer->xd && peer->remote_host_known)")]),
    'mad-src-note-loopback': ('kernel/ibdev.c', [
        ("\tif (peer && peer->xd && peer->remote_host_known &&", "\tif (peer && peer->remote_host_known &&")]),
    'mad-src-note-unknown-host': ('kernel/ibdev.c', [
        ("\tif (peer && peer->xd && peer->remote_host_known &&", "\tif (peer && peer->xd &&")]),
    'mad-src-no-age': ('kernel/ibdev.c', [
        ("\treturn src->used &&\n\t       time_before(jiffies, src->seen +\n\t\t\t   msecs_to_jiffies(TBV_MAD_SRC_MAX_AGE_MS));",
         "\treturn src->used;")]),
    'mad-src-stale-kept': ('kernel/ibdev.c', [
        ("\t\tif (!tbv_mad_src_fresh(src)) {\n\t\t\tsrc->used = false;\n\t\t\treturn false;",
         "\t\tif (!tbv_mad_src_fresh(src)) {\n\t\t\treturn false;")]),
    'mad-src-evicts-newest': ('kernel/ibdev.c', [
        ("(!src->used || time_before(src->seen, slot->seen))))",
         "(!src->used || time_before(slot->seen, src->seen))))")]),
    'mad-src-duplicates': ('kernel/ibdev.c', [
        ("\t\tif (src->used && !memcmp(src->gid, gid->raw, 16)) {\n\t\t\tslot = src;\n\t\t\tbreak;\n\t\t}\n", "")]),
    'mad-src-not-refreshed': ('kernel/ibdev.c', [
        ("\tslot->seen = jiffies;\n\tslot->used = true;", "\tif (!slot->used)\n\t\tslot->seen = jiffies;\n\tslot->used = true;")]),
    'forget-ignores-live-link': ('kernel/ibdev.c', [
        ("\t\t    !memcmp(peer->remote_host_id, host, 16))\n\t\t\treturn;\n\tfor (i = 0; i < TBV_MAD_SRCS; i++)",
         "\t\t    !memcmp(peer->remote_host_id, host, 16))\n\t\t\tbreak;\n\tfor (i = 0; i < TBV_MAD_SRCS; i++)")]),
    'forget-keeps': ('kernel/ibdev.c', [
        ("\t\t\tstate->mad_srcs[i].used = false;", "\t\t\tstate->mad_srcs[i].used = true;")]),
    'forget-other-hosts': ('kernel/ibdev.c', [
        ("\t\tif (state->mad_srcs[i].used &&\n\t\t    !memcmp(state->mad_srcs[i].host, host, 16))",
         "\t\tif (state->mad_srcs[i].used)")]),
    # Checked in the source only.
    'mad-rx-no-note': ('kernel/ibdev.c', [
        ("\ttbv_rx_note_mad_src(state, rx_path, hdr, &sgid);\n", "")]),
    'peer-put-no-forget': ('kernel/peer.c', [
        ("\t\tif (peer->remote_host_known)\n\t\t\ttbv_ibdev_forget_host_locked(state,\n\t\t\t\t\t\t     peer->remote_host_id);\n", "")]),
    'restart-no-forget': ('kernel/native_control.c', [
        ("\t\t\tif (restarted)\n\t\t\t\ttbv_ibdev_forget_host_locked(state, old_host);\n", "")]),
    'keep-drops-netdev': ('kernel/ibdev.c', [
        ("\tWRITE_ONCE(rail->ibdev, NULL);\n\tdev->rail = NULL;",
         "\tWRITE_ONCE(rail->ibdev, NULL);\n\tdev->rail = NULL;\n\tdev->netdev = NULL;")]),

    # --- Port events in either order (finding 3) ---
    'report-always-sends': ('kernel/ibdev.c', [
        ("\tif (linked != dev->port_reported_active) {", "\tif (1) {")]),
    'report-not-remembered': ('kernel/ibdev.c', [
        ("\t\tdev->port_reported_active = linked;\n", "")]),
    'report-event-swapped': ('kernel/ibdev.c', [
        ("linked ? IB_EVENT_PORT_ACTIVE :\n\t\t\t\t\t\t   IB_EVENT_PORT_ERR);",
         "linked ? IB_EVENT_PORT_ERR :\n\t\t\t\t\t\t   IB_EVENT_PORT_ACTIVE);")]),

    # --- Reboot and NHI unbind (finding 4) ---
    'reboot-keeps-keeping': ('kernel/ibdev.c', [
        ("\tstate->register_enabled = false;\n\treturn was;", "\treturn was;")]),
    'next-kept-takes-linked': ('kernel/ibdev.c', [
        ("\t\tif (!pos->rail && !dev)\n\t\t\tdev = pos;", "\t\tif (!dev)\n\t\t\tdev = pos;")]),
    'next-kept-none': ('kernel/ibdev.c', [
        ("\t\tif (!pos->rail && !dev)\n\t\t\tdev = pos;", "\t\tif (0 && !pos->rail && !dev)\n\t\t\tdev = pos;")]),
    'next-kept-null-marks-gone': ('kernel/ibdev.c', [
        ("\t\tif (nhi)\n\t\t\tpos->nhi_gone = true;", "\t\tpos->nhi_gone = true;")]),
    'next-kept-any-nhi': ('kernel/ibdev.c', [
        ("\t\tif (nhi && pos->nhi != nhi)\n\t\t\tcontinue;\n", "")]),

    # --- Checked in the source only (the smoke's Python half) ---
    'control-unbound-deref': ('kernel/ibdev.c', [
        ("\tif (!tqp->rail)\n\t\tgoto other_links;\n", "")]),
    'keep-no-port-err': ('kernel/ibdev.c', [
        ("\t\t\t\ttbv_ibdev_report_port(dev);\n", "")]),
    'keep-detaches-netdev': ('kernel/ibdev.c', [
        ("\t\t\theld = ib_device_try_get(&dev->base);\n\t\t} else if (dev) {",
         "\t\t\theld = ib_device_try_get(&dev->base);\n\t\t\ttbv_ibdev_detach_netdev(dev);\n\t\t} else if (dev) {")]),
    'keep-event-no-ref': ('kernel/ibdev.c', [
        ("\t\t\theld = ib_device_try_get(&dev->base);\n\t\t} else if (dev) {", "\t\t} else if (dev) {")]),
    'keep-gsi-no-grace': ('kernel/ibdev.c', [
        ("\t\t\t\tsynchronize_rcu();\n\t\t\t\ttbv_rail_release_binding(rail, gsi_counted);",
         "\t\t\t\ttbv_rail_release_binding(rail, gsi_counted);")]),
    'adopt-no-port-active': ('kernel/ibdev.c', [
        ("\t\tif (held) {\n\t\t\ttbv_ibdev_report_port(dev);\n", "\t\tif (held) {\n")]),
    'adopt-attaches-netdev': ('kernel/ibdev.c', [
        ("\t\ttbv_ibdev_adopt_locked(state, dev, rail);\n",
         "\t\ttbv_ibdev_adopt_locked(state, dev, rail);\n\t\tret = dev->netdev ? 0 : tbv_ibdev_attach_netdev(dev);\n")]),
    'rail-up-no-unpark': ('kernel/ibdev.c', [
        ("\t\tqueue_work(state->workqueue, &state->ibdev_unpark_work);\n\treturn ret;",
         "\t\tret = ret;\n\treturn ret;")]),
    'nhi-unbind-ignored': ('kernel/service.c', [
        ("\tcase BUS_NOTIFY_DEL_DEVICE:\n\tcase BUS_NOTIFY_UNBIND_DRIVER:\n",
         "\tcase BUS_NOTIFY_DEL_DEVICE:\n")]),
    'stop-keeps-nhi-notifier': ('kernel/service.c', [
        ("\t\tbus_unregister_notifier(&pci_bus_type, &state->nhi_nb);\n", "")]),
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
    # Finding 1: the post paths ask whether the QP waits.
    'post-send-no-waits': ('kernel/ibdev.c', [
        ("bool waits = ret == -ENOTCONN && tbv_qp_post_waits(tqp);", "bool waits = false;")]),
    'post-send-waits-any-error': ('kernel/ibdev.c', [
        ("bool waits = ret == -ENOTCONN && tbv_qp_post_waits(tqp);", "bool waits = tbv_qp_post_waits(tqp);")]),
    'read-dispatch-no-waits': ('kernel/ibdev.c', [
        ("\t\twaits = !path && tbv_qp_post_waits_locked(tqp);\n", "")]),
    'unpost-posted-not-queued': ('kernel/ibdev.c', [
        ("\t} else if (result == TBV_UNPOST_POSTED) {\n\t\ttbv_send_mark_queued(send, jiffies);\n\t\ttbv_qp_schedule_timeout_locked(tqp);\n\t}",
         "\t}")]),
    # Finding 3: a new device starts reported ACTIVE.
    'register-reported-down': ('kernel/ibdev.c', [
        ("\tdev->port_reported_active = true;", "\tdev->port_reported_active = false;")]),
    # Finding 4: the reboot notifier.
    'reboot-no-unregister': ('kernel/ibdev.c', [
        ("\ttbv_ibdev_unregister_kept(state, NULL);\n", "")]),
    'start-no-reboot-notifier': ('kernel/ibdev.c', [
        ("\tif (!register_reboot_notifier(&state->ibdev_reboot_nb))", "\tif (0)")]),
    'stop-keeps-reboot-notifier': ('kernel/ibdev.c', [
        ("\t\tunregister_reboot_notifier(&state->ibdev_reboot_nb);\n", "")]),
    # Finding 5.
    'device-keep-writable': ('kernel/ibdev.c', [
        ("module_param(device_keep, bool, 0444);", "module_param(device_keep, bool, 0644);")]),
    # Finding 6: the netdev notifier and the device list.
    'netdev-notifier-register-lock': ('kernel/ibdev.c', [
        ("\tmutex_lock(&state->ibdev_netdev_lock);\n\tlist_for_each_entry(dev, &state->ibdevs, node) {",
         "\tmutex_lock(&state->rail_register_lock);\n\tlist_for_each_entry(dev, &state->ibdevs, node) {")]),
    'list-no-netdev-recheck': ('kernel/ibdev.c', [
        ("\t\tif (ndev != dev->netdev) {", "\t\tif (0) {")]),
    'unlist-without-netdev-lock': ('kernel/ibdev.c', [
        ("\tmutex_lock(&state->ibdev_netdev_lock);\n\tlist_del_init(&dev->node);\n\tmutex_unlock(&state->ibdev_netdev_lock);\n",
         "\tlist_del_init(&dev->node);\n")]),
    'publish-plain-list-add': ('kernel/ibdev.c', [
        ("\ttbv_ibdev_list_locked(state, dev);", "\tlist_add_tail(&dev->node, &state->ibdevs);")]),
    # The received MAD's device, the MAD list and the receive WC.
    'gsi-rx-rail-device': ('kernel/ibdev.c', [
        ("\tdev = tbv_mad_ibdev_locked(state, path->rail, dgid);", "\tdev = path->rail->ibdev;")]),
    'mad-rx-source-gid': ('kernel/ibdev.c', [
        ("\ttqp = tbv_path_get_gsi_qp(rx_path, &dgid);", "\ttqp = tbv_path_get_gsi_qp(rx_path, &sgid);")]),
    'mad-list-newest-first': ('kernel/ibdev.c', [
        ("\tlist_add_tail(&dev->mad_node, &state->mad_ibdevs);", "\tlist_add(&dev->mad_node, &state->mad_ibdevs);")]),
    'mad-list-unlocked': ('kernel/ibdev.c', [
        ("\tmutex_lock(&state->lock);\n\tlist_add_tail(&dev->mad_node, &state->mad_ibdevs);\n\tmutex_unlock(&state->lock);",
         "\tlist_add_tail(&dev->mad_node, &state->mad_ibdevs);")]),
    'mad-node-uninitialized': ('kernel/ibdev.c', [
        ("\tINIT_LIST_HEAD(&dev->mad_node);\n", "")]),
    'mad-list-uninitialized': ('kernel/core.c', [
        ("\tINIT_LIST_HEAD(&state->mad_ibdevs);\n", "")]),
    'mad-wc-sender-pkey': ('kernel/ibdev.c', [
        ("\t */\n\twc.pkey_index = 0;", "\t */\n\twc.pkey_index = pkey_index;")]),
    'detach-netdev-plain-write': ('kernel/ibdev.c', [
        ("\tWRITE_ONCE(dev->netdev, NULL);", "\tdev->netdev = NULL;")]),

    # --- A QP created on a device with no bindable link of its own
    # (tbv_qp_creates_unbound_locked()): kept, or its link resetting ---
    'create-never-unbound': ('kernel/ibdev.c', [
        ("\treturn !tbv_ibdev_link_bindable_locked(dev) && !dev->dying &&",
         "\treturn false && !dev->dying &&")]),
    'create-unbound-on-linked': ('kernel/ibdev.c', [
        ("\treturn !tbv_ibdev_link_bindable_locked(dev) && !dev->dying &&",
         "\treturn !dev->dying &&")]),
    'create-unbound-kept-only': ('kernel/ibdev.c', [
        ("\treturn !tbv_ibdev_link_bindable_locked(dev) && !dev->dying &&",
         "\treturn !dev->rail && !dev->dying &&")]),
    'create-unbound-dying': ('kernel/ibdev.c', [
        ("\treturn !tbv_ibdev_link_bindable_locked(dev) && !dev->dying &&",
         "\treturn !tbv_ibdev_link_bindable_locked(dev) &&")]),
    'create-unbound-loopback': ('kernel/ibdev.c', [
        ("\t       dev->xdomain && !gsi && !tbv_dmabuf_verbs_enabled();",
         "\t       !gsi && !tbv_dmabuf_verbs_enabled();")]),
    'create-unbound-gsi': ('kernel/ibdev.c', [
        ("\t       dev->xdomain && !gsi && !tbv_dmabuf_verbs_enabled();",
         "\t       dev->xdomain && !tbv_dmabuf_verbs_enabled();")]),
    'create-unbound-dmabuf': ('kernel/ibdev.c', [
        ("\t       dev->xdomain && !gsi && !tbv_dmabuf_verbs_enabled();",
         "\t       dev->xdomain && !gsi;")]),
    'link-bindable-ignores-ready': ('kernel/ibdev.c', [
        ("\tlist_for_each_entry(rail, &home->peer->rails, node)\n\t\tif (tbv_rail_bindable_locked(rail))\n\t\t\treturn true;",
         "\tlist_for_each_entry(rail, &home->peer->rails, node)\n\t\tif (rail)\n\t\t\treturn true;")]),
    'link-bindable-ignores-removing': ('kernel/ibdev.c', [
        ("\tif (!home || home->removing || !home->peer)\n\t\treturn false;\n\tlist_for_each_entry(rail, &home->peer->rails, node)",
         "\tif (!home || !home->peer)\n\t\treturn false;\n\tlist_for_each_entry(rail, &home->peer->rails, node)")]),
    'create-qp-ignores-unbound': ('kernel/ibdev.c', [
        ("\tif (!tqp->rail && !tbv_qp_creates_unbound_locked(dev, gsi)) {",
         "\tif (!tqp->rail) {")]),
    'create-qp-unbound-always': ('kernel/ibdev.c', [
        ("\tif (!tqp->rail && !tbv_qp_creates_unbound_locked(dev, gsi)) {",
         "\tif (!tqp->rail && !gsi && 0) {")]),
    # At RTR (tbv_qp_rtr_needs_dest(), tbv_qp_select_dest_rail_locked()).
    'rtr-unbound-never-refused': ('kernel/ibdev.c', [
        ("\treturn !binds && !READ_ONCE(tqp->rail) && !tqp->last_host_known;",
         "\treturn false;")]),
    'rtr-refuses-waiting': ('kernel/ibdev.c', [
        ("\treturn !binds && !READ_ONCE(tqp->rail) && !tqp->last_host_known;",
         "\treturn !binds && !READ_ONCE(tqp->rail);")]),
    'rtr-refuses-binding': ('kernel/ibdev.c', [
        ("\treturn !binds && !READ_ONCE(tqp->rail) && !tqp->last_host_known;",
         "\treturn !READ_ONCE(tqp->rail) && !tqp->last_host_known;")]),
    'rtr-refuses-bound': ('kernel/ibdev.c', [
        ("\treturn !binds && !READ_ONCE(tqp->rail) && !tqp->last_host_known;",
         "\treturn !binds && !tqp->last_host_known;")]),
    'modify-no-rtr-refusal': ('kernel/ibdev.c', [
        ("\tif (cur_state == IB_QPS_INIT && next_state == IB_QPS_RTR &&\n\t    tbv_qp_rtr_needs_dest(tqp, route_rail)) {",
         "\tif (0) {")]),
    'modify-refusal-ignores-route': ('kernel/ibdev.c', [
        ("\t    tbv_qp_rtr_needs_dest(tqp, route_rail)) {",
         "\t    tbv_qp_rtr_needs_dest(tqp, false)) {")]),
    'select-dest-unbound-keeps-none': ('kernel/ibdev.c', [
        ("\tif (tqp->rail && chosen == tqp->rail->peer)\n\t\treturn 0;",
         "\tif (!tqp->rail || chosen == tqp->rail->peer)\n\t\treturn 0;")]),
    'select-dest-routed-unfiltered': ('kernel/ibdev.c', [
        ("\t\t\t\t\t\t       tqp->rail_binding_counted,\n\t\t\t\t\t\t       NULL, true);",
         "\t\t\t\t\t\t       tqp->rail_binding_counted,\n\t\t\t\t\t\t       NULL, false);")]),
    # NHI unbind: our services on it are unbound while it is mapped.
    'nhi-unbind-no-service-release': ('kernel/ibdev.c', [
        ("\ttbv_service_release_nhi(state, nhi);\n", "")]),
    'nhi-unbind-release-before-mark': ('kernel/ibdev.c', [
        ("\ttbv_ibdev_unregister_kept(state, nhi);\n\ttbv_service_release_nhi(state, nhi);\n",
         "\ttbv_service_release_nhi(state, nhi);\n\ttbv_ibdev_unregister_kept(state, nhi);\n")]),
    'nhi-unbind-no-late-kept': ('kernel/ibdev.c', [
        ("\ttbv_service_release_nhi(state, nhi);\n\ttbv_ibdev_unregister_kept(state, nhi);\n",
         "\ttbv_service_release_nhi(state, nhi);\n")]),
    'service-release-unregistered-driver': ('kernel/service.c', [
        ("\tif (state->services_registered)\n\t\tWARN_ON_ONCE(", "\tWARN_ON_ONCE(")]),
    'service-release-any-nhi': ('kernel/service.c', [
        ("\treturn svc && tbv_service_xd_nhi(tb_service_parent(svc)) == nhi;",
         "\treturn svc && tbv_service_xd_nhi(tb_service_parent(svc));")]),
    # Review 4, findings 1 and 2: a removed XDomain's domain is never read.
    'xd-nhi-ignores-removing': ('kernel/service.c', [
        ("\tif (!xd || READ_ONCE(xd->is_unplugged) || READ_ONCE(xd->removing))\n\t\treturn NULL;",
         "\tif (!xd || READ_ONCE(xd->is_unplugged))\n\t\treturn NULL;")]),
    'xd-nhi-ignores-unplugged': ('kernel/service.c', [
        ("\tif (!xd || READ_ONCE(xd->is_unplugged) || READ_ONCE(xd->removing))\n\t\treturn NULL;",
         "\tif (!xd || READ_ONCE(xd->removing))\n\t\treturn NULL;")]),
    'match-reads-removed-domain': ('kernel/service.c', [
        ("\treturn svc && tbv_service_xd_nhi(tb_service_parent(svc)) == nhi;",
         "\treturn svc && tb_service_parent(svc)->tb->nhi->dev == nhi;")]),
    'probe-no-check': ('kernel/service.c', [
        ("\tret = tbv_service_probe_check(tbv_service_state, xd, &nhi);\n\tif (ret) {",
         "\tret = 0;\n\tif (!tbv_service_native_domain_allowed(tbv_service_state, xd)) {")]),
    'probe-check-domain-first': ('kernel/service.c', [
        ("\t*nhi = tbv_service_xd_nhi(xd);\n\tif (!*nhi)\n\t\treturn -ENODEV;\n",
         "\tif (!tbv_service_native_domain_allowed(state, xd))\n\t\treturn -ENODEV;\n\t*nhi = tbv_service_xd_nhi(xd);\n\tif (!*nhi)\n\t\treturn -ENODEV;\n")]),
    'probe-check-ignores-domain': ('kernel/service.c', [
        ("\tif (!tbv_service_native_domain_allowed(state, xd))\n\t\treturn -ENODEV;\n\treturn 0;",
         "\treturn 0;")]),
    'service-release-no-unbind': ('kernel/service.c', [
        ("\tdevice_release_driver(dev);\n", "")]),
    # Review 5, finding 1: the release is a barrier for probes under way.
    'release-one-unlocked': ('kernel/service.c', [
        ("\tdevice_lock(dev);\n\tours = dev->driver == m->drv;\n\tdevice_unlock(dev);",
         "\tours = dev->driver == m->drv;")]),
    'release-one-any-driver': ('kernel/service.c', [
        ("\tours = dev->driver == m->drv;", "\tours = dev->driver;")]),
    'release-one-locks-every-device': ('kernel/service.c', [
        ("\tif (!tbv_service_on_nhi(dev, m->nhi))\n\t\treturn 0;\n\tdevice_lock(dev);\n\tours = dev->driver == m->drv;",
         "\tdevice_lock(dev);\n\tours = dev->driver == m->drv && tbv_service_on_nhi(dev, m->nhi);")]),
    'release-one-stops-walk': ('kernel/service.c', [
        ("\tdevice_release_driver(dev);\n\treturn 0;", "\tdevice_release_driver(dev);\n\treturn 1;")]),
    'release-walks-driver-list': ('kernel/service.c', [
        ("\t\tWARN_ON_ONCE(bus_for_each_dev(tbv_service_driver.driver.bus,\n\t\t\t\t\t      NULL, &m,",
         "\t\tWARN_ON_ONCE(driver_for_each_device(&tbv_service_driver.driver,\n\t\t\t\t\t      NULL, &m,")]),
    'exit-services-before-ibdevs': ('kernel/main.c', [
        ("\ttbv_ibdev_stop(&tbv_driver_state);\n\ttbv_services_stop(&tbv_driver_state);",
         "\ttbv_services_stop(&tbv_driver_state);\n\ttbv_ibdev_stop(&tbv_driver_state);")]),
    # Review 4, finding 4: the NHI notifier is the services', whatever
    # register_verbs, up before the driver and down after it.
    'services-no-nhi-notifier': ('kernel/service.c', [
        ("\tret = bus_register_notifier(&pci_bus_type, &state->nhi_nb);", "\tret = 0;")]),
    'services-bind-without-notifier': ('kernel/service.c', [
        ("\t\tgoto err_unregister_native;\n\t}\n\tstate->nhi_nb_registered = true;",
         "\t}\n\tstate->nhi_nb_registered = !ret;")]),
    'services-notifier-only-with-verbs': ('kernel/service.c', [
        ("\tstate->nhi_nb.notifier_call = tbv_service_nhi_event;\n\tret = bus_register_notifier(&pci_bus_type, &state->nhi_nb);",
         "\tstate->nhi_nb.notifier_call = tbv_service_nhi_event;\n\tret = state->register_verbs ? bus_register_notifier(&pci_bus_type, &state->nhi_nb) : 0;")]),
    'services-register-unlocked': ('kernel/service.c', [
        ("\tmutex_lock(&state->service_release_lock);\n\tret = tb_register_service_driver(&tbv_service_driver);",
         "\tret = tb_register_service_driver(&tbv_service_driver);"),
        ("\t\tstate->services_registered = true;\n\tmutex_unlock(&state->service_release_lock);",
         "\t\tstate->services_registered = true;")]),
    'services-registered-before-driver': ('kernel/service.c', [
        ("\tret = tb_register_service_driver(&tbv_service_driver);\n\tif (!ret)\n\t\tstate->services_registered = true;",
         "\tstate->services_registered = true;\n\tret = tb_register_service_driver(&tbv_service_driver);")]),
    'services-failure-keeps-notifier': ('kernel/service.c', [
        ("err_unwatch:\n\tbus_unregister_notifier(&pci_bus_type, &state->nhi_nb);\n", "err_unwatch:\n")]),
    'services-stop-unlocked': ('kernel/service.c', [
        ("\tmutex_lock(&state->service_release_lock);\n\tif (state->services_registered) {",
         "\tif (state->services_registered) {"),
        ("\t\tstate->services_registered = false;\n\t}\n\tmutex_unlock(&state->service_release_lock);",
         "\t\tstate->services_registered = false;\n\t}")]),
    'services-stop-notifier-first': ('kernel/service.c', [
        ("\tmutex_lock(&state->service_release_lock);\n\tif (state->services_registered) {\n\t\ttb_unregister_service_driver(",
         "\tif (state->nhi_nb_registered)\n\t\tbus_unregister_notifier(&pci_bus_type, &state->nhi_nb);\n\tmutex_lock(&state->service_release_lock);\n\tif (state->services_registered) {\n\t\ttb_unregister_service_driver("),
        ("\tif (state->nhi_nb_registered) {\n\t\tbus_unregister_notifier(&pci_bus_type, &state->nhi_nb);\n\t\tstate->nhi_nb_registered = false;\n\t}\n",
         "\tstate->nhi_nb_registered = false;\n")]),
    'release-walk-unlocked': ('kernel/service.c', [
        ("\tmutex_lock(&state->service_release_lock);\n\tif (state->services_registered)\n",
         "\tif (state->services_registered)\n"),
        ("\t\t\t\t\t      tbv_service_release_one) < 0);\n\tmutex_unlock(&state->service_release_lock);",
         "\t\t\t\t\t      tbv_service_release_one) < 0);")]),
    'release-returns-locked': ('kernel/service.c', [
        ("\tif (state->services_registered)\n\t\tWARN_ON_ONCE(",
         "\tif (!state->services_registered)\n\t\treturn;\n\tWARN_ON_ONCE(")]),
    'lists-initialized-with-verbs-only': ('kernel/core.c', [
        ("\tINIT_LIST_HEAD(&state->ibdevs);\n", "")]),
    # Review 4, finding 5: an NHI marked unbinding takes no new service.
    # Review 5, finding 4: an NHI with no driver takes no service.
    'probe-ignores-nhi-driver': ('kernel/service.c', [
        ("\tif (!READ_ONCE((*nhi)->driver))\n\t\treturn -ENODEV;\n", "")]),
    'probe-nhi-driver-before-flags': ('kernel/service.c', [
        ("\t*nhi = tbv_service_xd_nhi(xd);\n\tif (!*nhi)\n\t\treturn -ENODEV;\n",
         "\tif (xd->tb && xd->tb->nhi && !READ_ONCE(xd->tb->nhi->dev->driver))\n\t\treturn -ENODEV;\n\t*nhi = tbv_service_xd_nhi(xd);\n\tif (!*nhi)\n\t\treturn -ENODEV;\n")]),
    # Review 5, finding 5: only NHIs are marked.
    'mark-any-pci-device': ('kernel/service.c', [
        ("\t\tif (!tbv_pci_dev_is_nhi(dev))\n\t\t\treturn false;\n", "\t\t(void)tbv_pci_dev_is_nhi;\n")]),
    'nhi-is-any-bound-device': ('kernel/service.c', [
        ("\treturn drv && drv->name && !strcmp(drv->name, TBV_NHI_DRIVER_NAME);", "\treturn drv;")]),
    'nhi-is-driverless-device': ('kernel/service.c', [
        ("\treturn drv && drv->name && !strcmp(drv->name, TBV_NHI_DRIVER_NAME);",
         "\treturn !drv || (drv->name && !strcmp(drv->name, TBV_NHI_DRIVER_NAME));")]),
    'nhi-is-other-name': ('kernel/service.c', [
        ("#define TBV_NHI_DRIVER_NAME\t\"thunderbolt\"", "#define TBV_NHI_DRIVER_NAME\t\"thunderbolt_nhi\"")]),
    'probe-ignores-unbinding': ('kernel/service.c', [
        ("\tif (tbv_nhi_is_unbinding(state, *nhi))\n\t\treturn -ENODEV;\n", "")]),
    'probe-no-recheck': ('kernel/service.c', [
        ("\tif (tbv_nhi_is_unbinding(tbv_service_state, nhi)) {", "\tif (0) {")]),
    'notifier-releases-unmarked': ('kernel/service.c', [
        ("\tif (tbv_nhi_note_event(state, action, data)) {",
         "\tif (action == BUS_NOTIFY_UNBIND_DRIVER || action == BUS_NOTIFY_DEL_DEVICE) {")]),
    'unbinding-not-marked': ('kernel/service.c', [
        ("\t\tif (!tbv_nhi_mark_unbinding(state, dev))\n",
         "\t\tif ((void)tbv_nhi_mark_unbinding, 0)\n")]),
    'unbinding-del-not-released': ('kernel/service.c', [
        ("\tcase BUS_NOTIFY_DEL_DEVICE:\n\tcase BUS_NOTIFY_UNBIND_DRIVER:\n",
         "\tcase BUS_NOTIFY_UNBIND_DRIVER:\n")]),
    'unbinding-kept-after-unbound': ('kernel/service.c', [
        ("\tcase BUS_NOTIFY_UNBOUND_DRIVER:\n", "")]),
    'unbinding-kept-after-bind': ('kernel/service.c', [
        ("\tcase BUS_NOTIFY_BIND_DRIVER:\n", "")]),
    'unbinding-kept-after-removal': ('kernel/service.c', [
        ("\tcase BUS_NOTIFY_REMOVED_DEVICE:\n", "")]),
    'unbinding-cleared-on-bound': ('kernel/service.c', [
        ("\tcase BUS_NOTIFY_BIND_DRIVER:\n", "\tcase BUS_NOTIFY_BIND_DRIVER:\n\tcase BUS_NOTIFY_BOUND_DRIVER:\n")]),
    'unbinding-event-not-released': ('kernel/service.c', [
        ("\t\t\t\t\t    TBV_NHI_UNBINDING_MAX);\n\t\treturn true;", "\t\t\t\t\t    TBV_NHI_UNBINDING_MAX);\n\t\treturn false;")]),
    'unbinding-marks-twice': ('kernel/service.c', [
        ("\t\tif (state->nhi_unbinding[i] == dev) {\n\t\t\tmarked = true;\n\t\t\tbreak;\n\t\t}\n", "")]),
    'unbinding-overwrites-when-full': ('kernel/service.c', [
        ("\tif (!marked && slot < TBV_NHI_UNBINDING_MAX) {", "\tif (!marked) {\n\t\tslot %= TBV_NHI_UNBINDING_MAX;")]),
    'unbinding-any-device': ('kernel/service.c', [
        ("\t\tfound = state->nhi_unbinding[i] == nhi;", "\t\tfound = state->nhi_unbinding[i] != NULL;")]),
    'unbinding-clear-keeps-slot': ('kernel/service.c', [
        ("\t\t\tstate->nhi_unbinding[i] = NULL;", "\t\t\tbreak;")]),
    # Review 4, finding 3: no removal hands off while its NHI unbinds, and
    # the unbind waits for the removals handed off before.
    'remove-hands-off-while-unbinding': ('kernel/peer.c', [
        ("\treturn ms >= TBV_RAIL_REMOVE_WAIT_MS &&\n\t       !tbv_nhi_is_unbinding(state, rail->nhi);",
         "\treturn ms >= TBV_RAIL_REMOVE_WAIT_MS;")]),
    'remove-never-hands-off': ('kernel/peer.c', [
        ("\treturn ms >= TBV_RAIL_REMOVE_WAIT_MS &&\n\t       !tbv_nhi_is_unbinding(state, rail->nhi);",
         "\treturn false && ms;")]),
    'remove-loop-bounded': ('kernel/peer.c', [
        ("\t\tif (tbv_peer_remove_hands_off(state, rail, ms)) {", "\t\tif (ms >= TBV_RAIL_REMOVE_WAIT_MS) {")]),
    'remove-unbinding-no-abort': ('kernel/peer.c', [
        ("\t\tif (!aborted && ms >= TBV_RAIL_REMOVE_ABORT_MS) {", "\t\tif (!aborted && ms >= TBV_RAIL_REMOVE_ABORT_MS && 0) {")]),
    'handoff-not-listed': ('kernel/peer.c', [
        ("\t\t\tlist_add_tail(&rail->deferred_node, &state->deferred_rails);\n", "")]),
    'handoff-listed-unlocked': ('kernel/peer.c', [
        ("\t\t\tlist_add_tail(&rail->deferred_node, &state->deferred_rails);\n\t\t\tmutex_unlock(&state->lock);",
         "\t\t\tmutex_unlock(&state->lock);\n\t\t\tlist_add_tail(&rail->deferred_node, &state->deferred_rails);")]),
    'free-rail-unlisted-before-destroy': ('kernel/peer.c', [
        ("\ttbv_path_destroy(&rail->path, peer->xd);\n\tif (rail->teardown_deferred) {",
         "\tif (rail->teardown_deferred) {"),
        ("\t\tmutex_unlock(&peer->state->lock);\n\t}\n\tida_free(",
         "\t\tmutex_unlock(&peer->state->lock);\n\t}\n\ttbv_path_destroy(&rail->path, peer->xd);\n\tida_free(")]),
    'free-rail-stays-listed': ('kernel/peer.c', [
        ("\t\tlist_del_init(&rail->deferred_node);\n", "")]),
    'teardown-pending-any-nhi': ('kernel/peer.c', [
        ("\t\tif (rail->nhi == nhi) {", "\t\tif (rail->nhi) {")]),
    'teardown-pending-unlocked': ('kernel/peer.c', [
        ("\tmutex_lock(&state->lock);\n\tlist_for_each_entry(rail, &state->deferred_rails, deferred_node) {",
         "\tlist_for_each_entry(rail, &state->deferred_rails, deferred_node) {"),
        ("\t}\n\tmutex_unlock(&state->lock);\n\treturn pending;", "\t}\n\treturn pending;")]),
    'unbind-no-teardown-wait': ('kernel/service.c', [
        ("\t\ttbv_peer_wait_nhi_teardowns(state, data);\n", "")]),
    'probe-no-rail-nhi': ('kernel/service.c', [
        ("\trail->nhi = nhi;\n", "")]),
    'deferred-list-uninitialized': ('kernel/core.c', [
        ("\tINIT_LIST_HEAD(&state->deferred_rails);\n", "")]),
    # Review 5, finding 2: native work stops before it waits on tb->lock.
    'tunnel-check-ignores-stop': ('kernel/native_control.c', [
        ("\tif (READ_ONCE(rail->native_work_stop) || rail->removing)\n\t\treturn -ESHUTDOWN;",
         "\tif (rail->removing)\n\t\treturn -ESHUTDOWN;")]),
    'tunnel-check-ignores-removing': ('kernel/native_control.c', [
        ("\tif (READ_ONCE(rail->native_work_stop) || rail->removing)\n\t\treturn -ESHUTDOWN;",
         "\tif (READ_ONCE(rail->native_work_stop))\n\t\treturn -ESHUTDOWN;")]),
    'tunnel-check-stop-retries': ('kernel/native_control.c', [
        ("\tif (READ_ONCE(rail->native_work_stop) || rail->removing)\n\t\treturn -ESHUTDOWN;",
         "\tif (READ_ONCE(rail->native_work_stop) || rail->removing)\n\t\treturn -EAGAIN;")]),
    'tunnel-check-reset-first': ('kernel/native_control.c', [
        ("\tif (READ_ONCE(rail->native_work_stop) || rail->removing)\n\t\treturn -ESHUTDOWN;\n\tif (rail->resetting || !rail->native_negotiated)\n\t\treturn -EAGAIN;",
         "\tif (rail->resetting || !rail->native_negotiated)\n\t\treturn -EAGAIN;\n\tif (READ_ONCE(rail->native_work_stop) || rail->removing)\n\t\treturn -ESHUTDOWN;")]),
    'tunnel-check-ignores-reset': ('kernel/native_control.c', [
        ("\tif (rail->resetting || !rail->native_negotiated)\n\t\treturn -EAGAIN;\n\treturn 0;",
         "\tif (!rail->native_negotiated)\n\t\treturn -EAGAIN;\n\treturn 0;")]),
    'tunnel-check-unlocked-assert': ('kernel/native_control.c', [
        ("\tlockdep_assert_held(&state->lock);\n\n\tif (READ_ONCE(rail->native_work_stop) || rail->removing)",
         "\tmutex_lock(&state->lock);\n\tmutex_unlock(&state->lock);\n\n\tif (READ_ONCE(rail->native_work_stop) || rail->removing)")]),
    'tunnel-enable-old-check': ('kernel/native_control.c', [
        ("\tmutex_lock(&state->lock);\n\tret = tbv_native_control_tunnel_check_locked(state, rail);\n\tmutex_unlock(&state->lock);\n",
         "\tret = tbv_native_control_check_negotiated(rail);\n")]),
    'tunnel-check-unlocked': ('kernel/native_control.c', [
        ("\tmutex_lock(&state->lock);\n\tret = tbv_native_control_tunnel_check_locked(state, rail);\n\tmutex_unlock(&state->lock);\n",
         "\tret = tbv_native_control_tunnel_check_locked(state, rail);\n")]),
    # Review 5, finding 3: what holds a rail's references, in the warning.
    'remove-warn-no-users': ('kernel/peer.c', [
        ("\ttbv_ibdev_rail_users(rail->peer->state, rail, &users);", "\tmemset(&users, 0, sizeof(users));")]),
    'remove-unbounded-warn-plain': ('kernel/peer.c', [
        ("\t\tif (ms >= next_warn) {\n\t\t\ttbv_peer_warn_rail_users(rail, ms,",
         "\t\tif (ms >= next_warn) {\n\t\t\tpr_warn(\"%u\", ms);\n\t\t\t(void)(rail, ms,")]),
    'rail-users-every-qp': ('kernel/ibdev.c', [
        ("\t\tif (READ_ONCE(tqp->rail) == rail)\n\t\t\tusers->qps++;", "\t\tif (READ_ONCE(tqp->rail))\n\t\t\tusers->qps++;")]),
    'rail-users-no-works': ('kernel/ibdev.c', [
        ("\tusers->works = !!work_busy(&rail->reset_work) +\n\t\t       !!work_busy(&rail->stale_work);", "")]),
    'publish-put-uncounted': ('kernel/ibdev.c', [
        ("\t\ttbv_rail_put_publish(catchup);", "\t\ttbv_rail_put(catchup);")]),
    'publish-get-uncounted': ('kernel/native_control.c', [
        ("\t\t\ttbv_rail_get_publish(rail);\n\t\t\tmutex_unlock(&state->lock);\n\t\t\ttbv_ibdev_rail_event(state, rail, true);\n\t\t\ttbv_rail_put_publish(rail);\n\t\t} else {\n\t\t\tmutex_unlock(&state->lock);\n\t\t}\n\t}\n\n\tif (state->enable_tunnels &&",
         "\t\t\trefcount_inc(&rail->refcnt);\n\t\t\tmutex_unlock(&state->lock);\n\t\t\ttbv_ibdev_rail_event(state, rail, true);\n\t\t\ttbv_rail_put(rail);\n\t\t} else {\n\t\t\tmutex_unlock(&state->lock);\n\t\t}\n\t}\n\n\tif (state->enable_tunnels &&")]),
    'dmabuf-jobs-not-dropped': ('kernel/verbs_dmabuf.c', [
        ("\tatomic_dec(&job->route->dmabuf_jobs);\n", "")]),
    'dmabuf-jobs-not-counted': ('kernel/verbs_dmabuf.c', [
        ("\tatomic_inc(&rail->dmabuf_jobs);\n", "")]),
    'tunnel-stop-retries': ('kernel/native_control.c', [
        ("\t\tif (ret == -ESHUTDOWN)\n\t\t\tgoto out;\n", "")]),
}


SCRATCH = None


def run(name):
    path, edits, *smoke = MUTANTS[name]
    smoke = smoke[0] if smoke else SMOKE
    with tempfile.TemporaryDirectory(prefix=f'tbv-mutant-{name}-', dir=SCRATCH) as tmp:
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
        env = dict(os.environ, TBV_CI_TMPDIR=str(tree / '.ci-tmp'))
        r = subprocess.run([sys.executable, str(tree / smoke)], capture_output=True, text=True,
                           env=env)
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
    ap.add_argument('--tmpdir', type=Path,
                    default=Path(os.environ.get('TBV_CI_TMPDIR') or ROOT / '.ci-tmp'),
                    help='scratch directory (default: $TBV_CI_TMPDIR, else .ci-tmp/ in the tree)')
    args = ap.parse_args()
    global SCRATCH
    args.tmpdir.mkdir(parents=True, exist_ok=True)
    SCRATCH = str(args.tmpdir)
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
