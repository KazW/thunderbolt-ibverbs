#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Undo one guard of the exclusive-link code at a time: route-exclusive-smoke
(or the smoke a mutant names) must fail on an assertion for each.

Each mutant edits a copy of the tree (kernel/, proto/, tools/) and runs the
smoke on it. A mutant passes when the smoke stops on a C assert() or on a
Python assertion of the smoke; it fails when the smoke passes (SURVIVED),
does not compile, or stops some other way (a sanitizer report, a crash).

    python3 tools/ci/route-exclusive-mutants.py [--list] [-j N] [name...]

Not covered, as the smoke cannot run them: memory ordering (READ_ONCE and
the barriers are no-ops there), RCU (rcu_read_unlock() is a no-op, so a
counter moved after it is not seen), the real NHI PCI and XDomain naming
(tbv_route_rail_excl_id_locked() is a shim). The order of a routed QP's
move, its resend and the grace period before its old binding goes
(tbv_ibdev_check_routed_qps()) is checked in the source only; the choice
and the swap are run.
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
SMOKE = 'tools/ci/route-exclusive-smoke.py'

# name: (file, [(old, new), ...][, smoke]); every old text occurs exactly
# once. The smoke is route-exclusive-smoke unless the mutant names another.
MUTANTS = {
    # --- Advertisements sent and taken (route.c) ---
    # The full set goes over an exclusive rail.
    'send-full-set-on-exclusive': ('kernel/route.c', [(
        "if (!tbv_route_rail_usable_locked(rail) ||\n\t\t\t    tbv_route_path_exclusive(&rail->path))\n\t\t\t\tcontinue;",
        "if (!tbv_route_rail_usable_locked(rail))\n\t\t\t\tcontinue;")]),
    # The own advertisement never carries the flag (both uses of the index).
    'own-adv-unflagged': ('kernel/route.c', [
        ("own_len[excl] > 0", "own_len[excl & 0] > 0"),
        ("own[excl],\n\t\t\t\t\t\t\t    own_len[excl]", "own[excl & 0],\n\t\t\t\t\t\t\t    own_len[excl & 0]")]),
    # Routes to other hosts are taken over an exclusive rail.
    'take-routes-on-exclusive': ('kernel/route.c', [
        ("if (exclusive && !own) {", "if (0 && exclusive && !own) {")]),
    # A neighbour heard only over exclusive links never enters the RIB
    # (the own-entry bandwidth fallback).
    'no-own-bw-fallback': ('kernel/route.c', [
        ("\tif (!link_bw && own)\n\t\tlink_bw = tbv_route_link_bw_locked(state, from, false);\n", "")]),
    # The neighbour's flag, once heard, never clears.
    'remote-flag-sticks': ('kernel/route.c', [
        ("if (READ_ONCE(path->route_exclusive_remote) != remote) {",
         "if (remote && READ_ONCE(path->route_exclusive_remote) != remote) {")]),

    # --- Transit hops and best routes (route.c; findings 2, 3) ---
    # Exclusive rails count as transit rails for the FIB and routed QPs.
    'fib-lists-exclusive': ('kernel/route.c', [
        ("\treturn !tbv_route_path_exclusive(&rail->path);\n", "\treturn true;\n")]),
    # A neighbour heard once is a transit hop for ever (finding 3).
    'transit-heard-never-expires': ('kernel/route.c', [(
        "\treturn last &&\n\t       time_before(jiffies, last + msecs_to_jiffies(TBV_ROUTE_HOLD_MS));",
        "\treturn last;")]),
    # An exclusive link's frames count as transit heard.
    'transit-heard-counts-exclusive': ('kernel/route.c', [(
        "if (!heard || rail->removing ||\n\t\t\t    tbv_route_path_exclusive(&rail->path))",
        "if (!heard || rail->removing)")]),
    # Only the first link to a neighbour decides whether it is a transit hop.
    'transit-first-link-only': ('kernel/route.c', [(
        "\t\t\tif (!last || time_after(heard, last))\n\t\t\t\tlast = heard;\n\t\t}\n\t}\n\treturn last;",
        "\t\t\tif (!last || time_after(heard, last))\n\t\t\t\tlast = heard;\n\t\t}\n\t\treturn last;\n\t}\n\treturn last;")]),
    # Best-route selection ignores whether the next hop is a transit hop.
    'pick-ignores-transit': ('kernel/route.c', [
        ("if (transit && !tbv_route_transit_heard_locked(rs->state, e->via))\n\t\t\tcontinue;",
         "if (0)\n\t\t\tcontinue;")]),
    # The FIB uses the best of all entries (finding 2 as it was).
    'fib-uses-identity-best': ('kernel/route.c', [
        ("if (tbv_route_best_transit_locked(rs, e->host) != e)\n\t\t\tcontinue;\n\t\tif (tbv_route_node_clash_locked(rs, e)) {",
         "if (!tbv_route_is_best_locked(rs, e))\n\t\t\tcontinue;\n\t\tif (tbv_route_node_clash_locked(rs, e)) {")]),
    # Advertised metric from the best of all entries (finding 2 as it was).
    'advertise-identity-best': ('kernel/route.c', [(
        "adv.hops = t && memcmp(t->via, to, 16) ?\n\t\t\t   t->hops : TBV_NATIVE_ROUTE_HOPS_INFINITY;",
        "adv.hops = memcmp(e->via, to, 16) ?\n\t\t\t   e->hops : TBV_NATIVE_ROUTE_HOPS_INFINITY;")]),
    # No poisoned reverse on the route used.
    'advertise-no-poison': ('kernel/route.c', [(
        "adv.hops = t && memcmp(t->via, to, 16) ?",
        "adv.hops = t ?")]),
    # Routed QPs keep a route whose next hop is no transit hop.
    'rib-holds-identity-best': ('kernel/route.c', [(
        "if (tbv_route_best_transit_locked(rs, e->host) == e &&\n\t\t    !tbv_route_node_clash_locked(rs, e))",
        "if (tbv_route_is_best_locked(rs, e) &&\n\t\t    !tbv_route_node_clash_locked(rs, e))")]),
    # Expiry keeps routes through a neighbour that is no transit hop.
    'expire-keeps-non-transit': ('kernel/route.c', [(
        "\t\t    !tbv_route_has_link_locked(rs->state, e->via) ||\n\t\t    (memcmp(e->host, e->via, 16) &&\n\t\t     !tbv_route_transit_heard_locked(rs->state, e->via))) {",
        "\t\t    !tbv_route_has_link_locked(rs->state, e->via)) {")]),

    # --- A flag change past a full RX queue (route.c; finding 6) ---
    'rx-adv-no-changed-bit': ('kernel/route.c', [
        ("\t\t\tatomic_set(&rs->excl_changed, 1);\n", "")]),
    'rx-overflow-no-work': ('kernel/route.c', [(
        "\t\tif (atomic_read(&rs->excl_changed))\n\t\t\tqueue_work(state->workqueue, &rs->rx_work);\n", "")]),
    # rx_work does not rebuild the FIB for a change alone.
    'rx-work-no-excl-rebuild': ('kernel/route.c', [(
        "\tif (changed || excl_changed)\n\t\tfib_changed = tbv_route_fib_update_locked(rs);",
        "\tif (changed)\n\t\tfib_changed = tbv_route_fib_update_locked(rs);")]),
    'rx-work-ignores-bit': ('kernel/route.c', [(
        "\tspin_unlock_irqrestore(&rs->rx_lock, flags);\n\texcl_changed = atomic_xchg(&rs->excl_changed, 0);",
        "\tspin_unlock_irqrestore(&rs->rx_lock, flags);\n\texcl_changed = false;")]),
    'adv-work-ignores-bit': ('kernel/route.c', [(
        "\texcl_changed = atomic_xchg(&rs->excl_changed, 0);\n\tmutex_lock(&state->lock);\n\tfib_changed = tbv_route_expire_locked(rs);",
        "\texcl_changed = false;\n\tmutex_lock(&state->lock);\n\tfib_changed = tbv_route_expire_locked(rs);")]),

    # --- Names (route.c, peer.c; finding 4) ---
    # A new rail is not marked when it is added (the peer.c hook).
    'peer-add-no-hook': ('kernel/peer.c', [
        ("\ttbv_route_rail_added_locked(peer->state, rail);\n", "")]),
    # A runtime change does not mark the rails again.
    'apply-no-remark': ('kernel/route.c', [
        ("\tlist_for_each_entry(peer, &state->peers, node)\n\t\tlist_for_each_entry(rail, &peer->rails, node)\n\t\t\ttbv_route_rail_added_locked(state, rail);\n\ttbv_route_expire_locked(rs);",
         "\t(void)peer;\n\t(void)rail;\n\ttbv_route_expire_locked(rs);")]),
    'parse-route-zero': ('kernel/route.c', [(
        "if (tbv_route_excl_hex(&p, end, 16, U64_MAX, &route) || p != end ||\n\t    !route)",
        "if (tbv_route_excl_hex(&p, end, 16, U64_MAX, &route) || p != end)")]),
    'parse-slot-range': ('kernel/route.c', [
        ("tbv_route_excl_hex(&p, end, 2, 0x1f, &slot)", "tbv_route_excl_hex(&p, end, 2, 0xff, &slot)")]),
    'parse-uuid-zero': ('kernel/route.c', [
        ("\treturn zero ? -EINVAL : 0;", "\t(void)zero;\n\treturn 0;")]),
    'parse-uuid-any-dash': ('kernel/route.c', [
        ("\t\t\tif (s[n] != '-')\n\t\t\t\treturn -EINVAL;\n", "")]),
    # "set" is not all or nothing.
    'cmd-not-atomic': ('kernel/route.c', [
        ("\t\tcount = 0;\n\t\tret = tbv_route_excl_parse_list(cmd, work, &count);\n\t\tif (ret < 0)\n\t\t\treturn ret;",
         "\t\tcount = 0;\n\t\tret = tbv_route_excl_parse_list(cmd, ids, &count);\n\t\tif (ret < 0)\n\t\t\treturn ret;\n\t\tmemcpy(work, ids, count * sizeof(*ids));")]),
    'host-name-any-nhi': ('kernel/route.c', [
        ("\t\t       (set->any_nhi || nhi);", "\t\t       true;")]),
    'host-name-any-uuid': ('kernel/route.c', [
        ("\t\treturn !memcmp(set->uuid, link->uuid, 16) &&\n", "\t\treturn\n")]),
    'port-name-any-route': ('kernel/route.c', [
        ("\treturn nhi && set->route == link->route;", "\treturn nhi;")]),
    'unmatched-never-warned': ('kernel/route.c', [
        ("\t\tif (tbv_route_excl_rails_locked(rs, &rs->excl[i]))\n\t\t\tcontinue;",
         "\t\tif (1)\n\t\t\tcontinue;")]),
    'unmatched-no-rate-limit': ('kernel/route.c', [
        ("\tif (time_before(jiffies, rs->excl_warn_at))\n\t\treturn;\n", "")]),
    'unmatched-not-checked-after-change': ('kernel/route.c', [
        ("\trs->excl_warn_at = jiffies;\n", "")]),
    'unmatched-counts-removed-rails': ('kernel/route.c', [
        ("\t\t\tif (!rail->removing &&\n\t\t\t    tbv_route_rail_excl_id_locked(rail, &id) &&",
         "\t\t\tif (tbv_route_rail_excl_id_locked(rail, &id) &&")]),

    # --- Relay (relay.c; finding 8) ---
    'relay-no-ingress-check': ('kernel/relay.c', [
        ("if (!tbv_relay_exclusive_allows(rs, fe, in, hdr->route_src)) {", "if (0) {")]),
    # "The destination is the neighbour" is enough (one half of the rule).
    'relay-dst-is-neighbour-enough': ('kernel/relay.c', [(
        "return peer && !memcmp(fe->host, peer->remote_host_id, 16) &&\n\t       (src == rs->node_id || src == fe->node_id);",
        "return peer && !memcmp(fe->host, peer->remote_host_id, 16);")]),
    'relay-pick-takes-exclusive': ('kernel/relay.c', [
        ("READ_ONCE(path->multihop) && !tbv_route_path_exclusive(path);", "READ_ONCE(path->multihop);")]),

    # --- Local delivery (route.c, path.c; finding 5) ---
    'local-rx-takes-all': ('kernel/route.c', [
        ("\tif ((peer && src == peer) || src == rs->node_id)\n\t\treturn true;\n\tatomic64_inc",
         "\tif ((peer && src == peer) || 1)\n\t\treturn true;\n\tatomic64_inc")]),
    'local-rx-no-peer-node': ('kernel/route.c', [
        ("\t\tWRITE_ONCE(path->route_peer_node, it->adv.node);\n", "")]),
    # The node id comes from any entry the neighbour sends, routes it
    # relays included (an older build sends them over the link).
    'local-rx-peer-node-from-relayed': ('kernel/route.c', [(
        "\t\tWRITE_ONCE(path->route_peer_node, it->adv.node);\n\t}\n",
        "\t}\n\tWRITE_ONCE(path->route_peer_node, it->adv.node);\n")]),
    'local-rx-not-called': ('kernel/path.c', [(
        "if (ret || !hdr.routed ||\n\t\t\t\t    tbv_route_local_rx_allowed(state, path,\n\t\t\t\t\t\t\t       hdr.route_src))",
        "if (1)")]),

    # --- Routed QPs (ibdev.c; finding 1) ---
    'qp-pick-routed-unfiltered': ('kernel/ibdev.c', [(
        "ready |= tbv_rail_bindable_locked(rail) &&\n\t\t\t\t (!routed || tbv_rail_routed_ok_locked(rail));",
        "ready |= tbv_rail_bindable_locked(rail);")]),
    'qp-rail-routed-unfiltered': ('kernel/ibdev.c', [(
        "if (!tbv_rail_bindable_locked(rail) ||\n\t\t    (routed && !tbv_rail_routed_ok_locked(rail)))\n\t\t\tcontinue;",
        "if (!tbv_rail_bindable_locked(rail))\n\t\t\tcontinue;")]),
    'qp-bind-not-routed': ('kernel/ibdev.c', [
        ("rail = tbv_select_peer_rail_locked(chosen, *route_dst, counted);",
         "rail = tbv_select_peer_rail_locked(chosen, false, counted);")]),
    'qp-relay-pick-not-routed': ('kernel/ibdev.c', [
        ("\t\t\t\t\t\t       NULL, true);\n\t\tif (!chosen) {", "\t\t\t\t\t\t       NULL, false);\n\t\tif (!chosen) {")]),
    'qp-control-unfiltered': ('kernel/ibdev.c', [(
        "if ((routed && !tbv_rail_routed_ok_locked(rail)) ||\n\t\t    !tbv_rail_get_data_ready_locked(rail))\n\t\t\tcontinue;\n\n\t\ttbv_native_control_path_score",
        "if ((routed && 0) ||\n\t\t    !tbv_rail_get_data_ready_locked(rail))\n\t\t\tcontinue;\n\n\t\ttbv_native_control_path_score")]),
    # Data of a routed QP takes its own rail, or the other rails of the
    # host's links, exclusive or not.
    'qp-data-own-unfiltered': ('kernel/ibdev.c', [(
        "\t     (rail && tbv_rail_routed_ok_locked(rail))) &&\n\t    tbv_rail_get_data_ready_locked(rail))",
        "\t     rail) &&\n\t    tbv_rail_get_data_ready_locked(rail))")]),
    'qp-collect-unfiltered': ('kernel/ibdev.c', [
        ("} else if ((routed && !tbv_rail_routed_ok_locked(rail)) ||", "} else if ((routed && 0) ||")]),
    'qp-read-response-unfiltered': ('kernel/ibdev.c', [(
        "\t    tbv_qp_rail_same_host(tqp, rx_path->rail) &&\n\t    tbv_route_rail_heard_locked(rx_path->rail) &&\n\t    !tbv_route_link_exclusive_locked(rx_path->rail->peer)) {",
        "\t    tbv_qp_rail_same_host(tqp, rx_path->rail)) {")]),
    # The response takes the request's lane while another lane of its
    # link is exclusive already (combined review finding 3).
    'qp-read-response-lane-only': ('kernel/ibdev.c', [(
        "\t    tbv_route_rail_heard_locked(rx_path->rail) &&\n\t    !tbv_route_link_exclusive_locked(rx_path->rail->peer)) {",
        "\t    tbv_route_rail_heard_locked(rx_path->rail)) {")]),
    # A routed QP's response takes the request's rail unchecked.
    'qp-read-response-routed-shortcut': ('kernel/ibdev.c', [
        ("\tif (usable && !routed)\n\t\treturn rx_path;", "\tif (usable && (!routed || 1))\n\t\treturn rx_path;")]),
    'qp-rebind-any-link': ('kernel/ibdev.c', [(
        "\t    !rail->peer->remote_host_known ||\n\t    !(tbv_route_path_exclusive(&rail->path) ||\n\t      tbv_route_link_exclusive_locked(rail->peer))) {",
        "\t    !rail->peer->remote_host_known) {")]),
    # Only the QP's own lane's flag moves it (combined review finding 4).
    'qp-rebind-lane-only': ('kernel/ibdev.c', [(
        "\t    !(tbv_route_path_exclusive(&rail->path) ||\n\t      tbv_route_link_exclusive_locked(rail->peer))) {",
        "\t    !tbv_route_path_exclusive(&rail->path)) {")]),
    'qp-rebind-not-called': ('kernel/ibdev.c', [
        ("\t\tif (ok)\n\t\t\tres = tbv_qp_rebind_routed(found, &moved[nmoved]);\n", "")]),

    # --- Routed QPs waiting for a link (ibdev.c, route.c; review 2 A) ---
    # No normal link heard: ERR at once, as before (a reset kills the QP).
    'qp-rebind-no-wait': ('kernel/ibdev.c', [(
        "\t\ttqp->route_rebind_since = jiffies ?: 1;\n\t\treturn TBV_QP_REBIND_WAIT;",
        "\t\ttqp->route_rebind_since = jiffies ?: 1;\n\t\treturn TBV_QP_REBIND_LOST;")]),
    # No bound on the wait: a link heard that takes no QPs keeps it for good.
    'qp-rebind-waits-forever': ('kernel/ibdev.c', [(
        "\tif (time_before(jiffies, since + msecs_to_jiffies(TBV_ROUTE_HOLD_MS)))\n\t\treturn TBV_QP_REBIND_WAIT;\n\treturn TBV_QP_REBIND_LOST;",
        "\treturn TBV_QP_REBIND_WAIT;")]),
    # A move does not end the wait: the next wait starts late.
    'qp-rebind-since-kept': ('kernel/ibdev.c', [(
        "\t\ttqp->route_rebind_since = 0;\n\t\treturn TBV_QP_REBIND_MOVED;",
        "\t\treturn TBV_QP_REBIND_MOVED;")]),
    # The check does not report a waiting QP, or route.c drops the report.
    'qp-check-never-waits': ('kernel/ibdev.c', [
        ("\t\twaiting |= res == TBV_QP_REBIND_WAIT;\n", "")]),
    'qp-work-drops-waiting': ('kernel/route.c', [(
        "\tatomic_set(&rs->qp_rebind_waiting,\n\t\t   tbv_ibdev_check_routed_qps(rs->state));",
        "\ttbv_ibdev_check_routed_qps(rs->state);")]),
    # adv_work does not check again while one waits.
    'adv-work-no-recheck': ('kernel/route.c', [(
        "\tif (fib_changed || excl_changed ||\n\t    atomic_read(&rs->qp_rebind_waiting))\n",
        "\tif (fib_changed || excl_changed)\n")]),

    # --- A link turning exclusive one lane at a time (review 2 B) ---
    # Routed QPs look at the rail alone: a QP moves to a lane that is
    # about to turn exclusive, and frames take it meanwhile.
    'qp-routed-lane-only': ('kernel/ibdev.c', [(
        "\treturn tbv_route_rail_heard_locked(rail) &&\n\t       !tbv_route_link_exclusive_locked(rail->peer);",
        "\treturn tbv_route_rail_heard_locked(rail);")]),
    # A lane that is not live counts with what it heard last.
    'link-excl-counts-dead-lanes': ('kernel/route.c', [(
        "\t\tif (!tbv_route_rail_live_locked(rail))\n\t\t\tcontinue;\n\t\t/* The flags tbv_route_rx_adv() set before route_heard. */\n\t\tsmp_rmb();\n\t\tif (tbv_route_path_exclusive(&rail->path))\n\t\t\treturn true;",
        "\t\tif (tbv_route_path_exclusive(&rail->path))\n\t\t\treturn true;")]),

    # --- A routed QP without an ACK timeout (review 2 E, with fix9) ---
    # Nothing sends again what the exclusive link refused: it hangs.
    'qp-rebind-untimed-kept': ('kernel/ibdev.c', [(
        "\t\tif (res == TBV_QP_REBIND_MOVED || res == TBV_QP_REBIND_WAIT)\n\t\t\ttbv_qp_fail_unresent_on_exclusive(found);\n", "")]),
    # A flush error instead: the ULP is told the QP was in ERR already.
    'qp-rebind-untimed-flushed': ('kernel/ibdev.c', [
        ("failed = tbv_send_fail_posted(send, -ETIMEDOUT);", "failed = tbv_send_fail_posted(send, -ECANCELED);"),
        ("\t\tif (failed) {\n\t\t\ttbv_read_complete(read, -ETIMEDOUT);", "\t\tif (failed) {\n\t\t\ttbv_read_complete(read, -ECANCELED);")]),
    # QPs with an ACK timeout fail too, instead of sending again.
    'qp-rebind-untimed-any-qp': ('kernel/ibdev.c', [(
        "\tif (!tbv_qp_resends_after_reset_locked(tqp) &&\n\t    tbv_qp_reset_loss_status_locked(tqp) == -ETIMEDOUT) {",
        "\tif (tbv_qp_reset_loss_status_locked(tqp) == -ETIMEDOUT) {")]),
    # A request that never left fails as if the link had refused it.
    'qp-rebind-untimed-unsent': ('kernel/ibdev.c', [
        ("\t\t\t\tif (!read->dispatched || read->ready) {", "\t\t\t\tif (read->ready) {")]),
    # A send waiting out an RNR NAK fails, though its RNR timer sends it
    # again (combined review finding 1).
    'qp-rebind-untimed-fails-rnr-wait': ('kernel/ibdev.c', [
        ("\t\t\t\tif (send->rnr_waiting) {\n\t\t\t\t\tsend = NULL;\n\t\t\t\t\tbreak;\n\t\t\t\t}\n", "")],
        'tools/ci/routed-pacing-smoke.py'),
    # It is skipped and the next one fails instead.
    'qp-rebind-untimed-skips-rnr-wait': ('kernel/ibdev.c', [
        ("\t\t\t\tif (send->rnr_waiting) {\n\t\t\t\t\tsend = NULL;\n\t\t\t\t\tbreak;\n\t\t\t\t}\n",
         "\t\t\t\tif (send->rnr_waiting) {\n\t\t\t\t\tsend = NULL;\n\t\t\t\t\tcontinue;\n\t\t\t\t}\n")],
        'tools/ci/routed-pacing-smoke.py'),
    # A send answered meanwhile counts as failed (combined review finding 2).
    'send-fail-posted-counts-answered': ('kernel/ibdev.c', [
        ("\treturn set;\n}", "\treturn true;\n}")],
        'tools/ci/routed-pacing-smoke.py'),
    'complete-ordered-never-sets': ('kernel/ibdev.c', [
        ("\t\t\tset = true;\n", "")],
        'tools/ci/routed-pacing-smoke.py'),

    # --- One wait for all the QPs moved (review 2 B) ---
    # The resend waits for the release: a busy QP's references never drain.
    'qp-rebind-resend-after-wait': ('kernel/ibdev.c', [
        ("\t\t\t/* What it had queued on the old link goes again now. */\n\t\t\ttbv_qp_schedule_timeout_now(found);\n", ""),
        ("\t\ttbv_rail_release_binding(moved[i].old, moved[i].old_counted);\n",
         "\t\ttbv_rail_release_binding(moved[i].old, moved[i].old_counted);\n\t\ttbv_qp_schedule_timeout_now(moved[i].tqp);\n")]),
    # One wait per QP, in series.
    'qp-rebind-wait-per-qp': ('kernel/ibdev.c', [
        ("\t\t\tif (++nmoved == ARRAY_SIZE(moved)) {", "\t\t\tif (++nmoved) {")]),
    # The last batch is never released.
    'qp-rebind-last-batch-kept': ('kernel/ibdev.c', [
        ("\ttbv_qp_rebound_release(moved, nmoved);\n\treturn waiting;", "\treturn waiting;")]),
    # Old bindings go with no grace period (a reader may use a freed rail).
    'qp-rebind-no-grace': ('kernel/ibdev.c', [
        ("\tsynchronize_rcu();\n\tfor (i = 0; i < count; i++) {", "\tfor (i = 0; i < count; i++) {")]),
    # modify_qp's old binding goes at once, or under state->lock (combined
    # review finding 5). Checked in the source only.
    'modify-qp-no-grace': ('kernel/ibdev.c', [
        ("\tif (old_rail) {\n\t\tsynchronize_rcu();\n", "\tif (old_rail) {\n")]),
    'modify-qp-release-locked': ('kernel/ibdev.c', [
        ("\t\ttbv_rail_release_binding(route_rail, route_counted);\n\t\tmutex_unlock(&dev->state->lock);",
         "\t\ttbv_rail_release_binding(route_rail, route_counted);\n\t\ttbv_rail_release_binding(old_rail, old_counted);\n\t\told_rail = NULL;\n\t\tmutex_unlock(&dev->state->lock);")]),
    'foreign-err-no-grace': ('kernel/ibdev.c', [
        ("\tsynchronize_rcu();\n\ttbv_rail_release_binding(rail, counted);", "\ttbv_rail_release_binding(rail, counted);")]),
    # Readers without the locks outside RCU.
    'same-host-no-rcu': ('kernel/ibdev.c', [
        ("\trcu_read_lock();\n\town = READ_ONCE(tqp->rail);", "\town = READ_ONCE(tqp->rail);")]),
    'dmabuf-post-no-ref': ('kernel/ibdev.c', [(
        "\trcu_read_lock();\n\trail = READ_ONCE(ctx->tqp->rail);\n\tif (rail && !refcount_inc_not_zero(&rail->refcnt))\n\t\trail = NULL;\n\trcu_read_unlock();",
        "\trail = READ_ONCE(ctx->tqp->rail);\n\tif (rail && !refcount_inc_not_zero(&rail->refcnt))\n\t\trail = NULL;")]),
    'read-response-unlocked-deref': ('kernel/ibdev.c', [(
        "\t    tbv_qp_rail_same_host(tqp, rx_path->rail) &&",
        "\t    !memcmp(tqp->rail->peer->remote_host_id,\n\t\t    rx_path->rail->peer->remote_host_id, 16) &&")]),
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
    print(f'route exclusive mutants: {len(names) - bad}/{len(names)} killed on an assertion')
    return 1 if bad else 0


sys.exit(main())
