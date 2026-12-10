#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Run the production decisions for an ib_device kept without a link: when
it is kept, which kept device a rail that comes up takes, what becomes of
the QPs of a link that goes away (moved to another link to their host,
waiting unbound for one, or in ERR), where an unbound QP's frames go, the
binding of a waiting QP once a link to its host is back, what becomes of a
send or READ posted while it waits, where a kept device's MADs go, which
port event keep and adopt send in either order, which kept devices a
reboot or an NHI unbind unregisters, and a QP created on a device with no
bindable link of its own (kept without one, or its link resetting or going
away): unbound, then bound at RTR by destination (direct or routed) to any
device's link, failing at RTR with no link or no GRH, and afterwards moved
or waiting as a QP on another device's link, untouched before RTR by its
device's link going or coming back, and which device's GSI QP
takes the MADs this host receives: the first registered with a GSI QP
whose GID table holds the MAD's destination GID, else the first that has
a GSI QP and the RoCE netdev, kept or linked, whatever link they came on,
the next once it is unlisted, a loopback rail's own; and where a reply to a GID no
host lists goes: to the host the last MAD from that GID came from (the
MAD sender cache: noted on receive, bounded in size and age, dropped when
no link leads to the host), with three hosts. A second C program runs
service.c: a probe on a service whose XDomain is unplugged or removed (left
registered, its domain freed, by an NHI unbind on v7.3) is refused before
the domain is read, and the NHI release walks the Thunderbolt bus and
unbinds only our services on that NHI's live XDomains, waiting under each
one's device lock for a probe under way (bound, then unbound; or its
unwind finished).

What the C below cannot run is checked in the source: the order of the
removal (device kept, then its QPs released), the port events with no lock
held, the GIDs left alone by keep and adopt, the NHI unbind and reboot
notifiers (the NHI unbind also unbinds our services on the NHI's
XDomains), the work that binds waiting QPs, the post paths asking whether
their QP waits, the netdev notifier's lock, device_keep read-only, the
lockless dev->rail readers being gone, and create_qp and modify_qp asking
the two decisions for a QP created on a kept device, the receive path
asking tbv_mad_ibdev_locked() and the receive WC's P_Key index,
state->mad_ibdevs kept in registration order under state->lock, the
receive path noting each MAD's sender, and a peer's removal and a host's
restart dropping its senders. Those are
regex checks only: they prove the text is there, not what it does at run
time.

The C is built under $TBV_CI_TMPDIR, else .ci-tmp/ in the tree
(smoke_support.scratch_dir()), never the system temp directory.
"""
import re

from smoke_support import ROOT, run_c

ibdev = (ROOT / 'kernel/ibdev.c').read_text()
peer_c = (ROOT / 'kernel/peer.c').read_text()
native_control_c = (ROOT / 'kernel/native_control.c').read_text()
tbv_h = (ROOT / 'kernel/tbv.h').read_text()
service_c = (ROOT / 'kernel/service.c').read_text()
main_c = (ROOT / 'kernel/main.c').read_text()
core_c = (ROOT / 'kernel/core.c').read_text()
dmabuf_c = (ROOT / 'kernel/verbs_dmabuf.c').read_text()


def func(source, name):
    # The return type may sit on a line of its own above the name (a
    # pointer or an enum); a comment that names the function is no
    # definition.
    matches = re.findall(
        rf"^(?:static (?:enum [a-z_]+|[^\n(;]*\*)\n)?(?![ \t]*/?\*)(?:static )?"
        rf"[^\n]*\b{name}\([^;{{]*?^\{{[\s\S]*?^\}}",
        source, re.M)
    if len(matches) != 1:
        raise RuntimeError(f'Expected one definition of {name}')
    return matches[0]


def at(source, text, what):
    """Where @text is in @source; a missing one fails as an assertion."""
    assert text in source, f'ibdev.c: {what}: {text!r} is gone'
    return source.index(text)


def funcs(source, names):
    found = sorted((source.index(func(source, n)), func(source, n))
                   for n in names)
    return '\n\n'.join(body for _, body in found)


# --- Checked in the source -------------------------------------------------

rail_event = func(ibdev, '__tbv_ibdev_rail_event')
down = rail_event[:at(rail_event, '\n\tmutex_lock(&state->rail_register_lock);\n\tif (!state->register_enabled)', 'the up edge')]
up = rail_event[len(down):]
# Down edge: a kept device leaves the rail under the lock; the kept message
# and the device reference are taken before the lock drops (an NHI unbind
# may free the device after); GIDs, PORT_ERR and the reference's put after.
assert re.search(r'keep = dev && tbv_ibdev_keeps_locked\(state, dev\);\s*'
                 r'if \(keep\) \{\s*gsi_unbound = tbv_ibdev_keep_locked\(', down), \
    'ibdev.c: the down edge keeps a device tbv_ibdev_keeps_locked() allows'
keep_unlock = at(down, 'mutex_unlock(&state->rail_register_lock);', 'the down edge')
for text in ('pr_info("ib_device %s kept without a link',
             'held = ib_device_try_get(&dev->base);'):
    assert at(down, text, 'keep') < keep_unlock, f'ibdev.c: {text} under rail_register_lock'
for text in ('tbv_ibdev_report_port(dev);',
             'ib_device_put(&dev->base);'):
    assert at(down, text, 'keep') > keep_unlock, f'ibdev.c: {text} with no lock held'
assert re.search(r'if \(held\) \{\s*tbv_ibdev_report_port\(dev\);\s*'
                 r'ib_device_put\(&dev->base\);', down), \
    'ibdev.c: the keep reports its port under the registration reference'
# GIDs keep their index: keep and adopt leave the netdev and GID table alone
# (finding 2). The device's only netdev detach is the netdev notifier's and
# the unregister's.
for text in ('roce_del_all_netdev_gids', 'rdma_roce_rescan_port',
             'tbv_ibdev_detach_netdev(', 'tbv_ibdev_attach_netdev(',
             'dev_hold(', 'tbv_ibdev_port_event('):
    assert text not in rail_event, f'ibdev.c: the rail event calls {text} (GIDs churn, or an unserialized port event)'
for name in ('tbv_ibdev_keep_locked', 'tbv_ibdev_adopt_locked'):
    assert 'netdev' not in func(ibdev, name), f'ibdev.c: {name}() touches the netdev'
assert 'roce_del_all_netdev_gids' not in ibdev and 'rdma_roce_rescan_port' not in ibdev, \
    'ibdev.c: GIDs are deleted or rescanned somewhere'
assert re.search(r'if \(gsi_unbound\) \{\s*synchronize_rcu\(\);\s*'
                 r'tbv_rail_release_binding\(rail, gsi_counted\);', down), \
    "ibdev.c: the GSI QP's old binding goes after an RCU grace period"
# Up edge: a kept device of the NHI and lane takes the rail before any new
# registration; PORT_ACTIVE and the GID rescan (RTNL) with no lock held.
adopt = at(up, 'tbv_ibdev_find_kept_locked(state,', 'adoption')
assert adopt < at(up, 'ret = tbv_ibdev_register_one(state, rail, name, &dev);', 'registration'), \
    'ibdev.c: a kept device is looked for before a new one registers'
assert 'rail->path.ring_ops->dma_device(' in up[adopt - 200:adopt + 200] and \
    'rail->native_lane, name)' in up[adopt:adopt + 300], \
    "ibdev.c: the kept device is matched on the rail's NHI, lane and name"
up_unlock = up.index('mutex_unlock(&state->rail_register_lock);', adopt)
for text in ('tbv_ibdev_adopt_locked(state, dev, rail);',
             'pr_info("ib_device %s has a link again',
             'held = ib_device_try_get(&dev->base);'):
    assert adopt < at(up, text, 'adoption') < up_unlock, f'ibdev.c: {text} under rail_register_lock'
assert up_unlock < at(up, 'tbv_ibdev_report_port(dev);', 'adoption') < \
    at(up, 'ib_device_put(&dev->base);', 'adoption'), \
    'ibdev.c: the adopt reports its port with no lock held, under its reference'
# Port events (finding 3): every one goes through tbv_ibdev_report_port(),
# under the device's port_event_lock, from the current dev->rail.
report = func(ibdev, 'tbv_ibdev_report_port')
assert re.search(r'mutex_lock\(&dev->port_event_lock\);\s*mutex_lock\(&dev->state->lock\);\s*'
                 r'linked = !!dev->rail;\s*mutex_unlock\(&dev->state->lock\);', report), \
    'ibdev.c: the port report reads the current rail under port_event_lock'
assert len(re.findall(r'\btbv_ibdev_port_event\(dev,', ibdev)) == 1, \
    'ibdev.c: a port event sent outside tbv_ibdev_report_port()'
register_one = func(ibdev, 'tbv_ibdev_register_one')
assert 'mutex_init(&dev->port_event_lock);\n\tdev->port_reported_active = true;' in register_one, \
    'ibdev.c: a new device starts with its port reported ACTIVE'
# New devices are listed by tbv_ibdev_list_locked() (finding 6).
assert 'tbv_ibdev_list_locked(state, dev);' in up and 'list_add_tail(&dev->node' not in up, \
    'ibdev.c: a new device is listed without the netdev recheck'
# Every published or ready-again rail lets waiting QPs bind.
wrapper = func(ibdev, 'tbv_ibdev_rail_event')
assert re.search(r'int ret = __tbv_ibdev_rail_event\(state, rail, joined\);[\s\S]*'
                 r'if \(joined && state && rail && READ_ONCE\(rail->ibdev\) &&\s*'
                 r'state->workqueue\)\s*queue_work\(state->workqueue, &state->ibdev_unpark_work\);',
                 wrapper), 'ibdev.c: a rail that comes up queues the unpark work'
# The removal keeps the device, then releases the rail's QPs, its own too.
remove = func(peer_c, 'tbv_peer_remove_rail')
assert re.search(r'tbv_ibdev_rail_event\(state, rail, false\);\s*/\*[\s\S]*?\*/\s*'
                 r'tbv_ibdev_release_rail_qps\(state, rail\);', remove), \
    "peer.c: a kept device's QPs are released right after the down edge"
# The NHI's driver unbind (before its remove()) ends the keeping and
# unbinds our services on it.
nhi_event = func(service_c, 'tbv_service_nhi_event')
assert re.search(r'if \(tbv_nhi_note_event\(state, action, data\)\) \{\s*'
                 r'tbv_ibdev_nhi_unbinding\(state, data\);', nhi_event), \
    'service.c: the NHI unbind notifier marks the NHI, then releases what is on it'
unbinding = func(ibdev, 'tbv_ibdev_nhi_unbinding')
# What it marks and picks runs in the C (tbv_ibdev_next_kept_locked()).
start = func(ibdev, 'tbv_ibdev_start')
stop = func(ibdev, 'tbv_ibdev_stop')
assert re.search(r'dev = list_first_entry\(&state->ibdevs, struct tbv_ibdev,\s*node\);\s*'
                 r'tbv_ibdev_unlist_locked\(state, dev\);', stop) and \
    at(stop, 'tbv_ibdev_unregister(dev);', 'stop') < \
    at(stop, 'cancel_work_sync(&state->ibdev_unpark_work);', 'stop'), \
    'ibdev.c: unload unregisters every listed device, kept ones too'
# Review 4, finding 4: the NHI notifier is the services' own, up whenever
# services bind (register_verbs=0 too), before our service driver
# registers, which it does under service_release_lock with
# services_registered; a failure to register it binds no service. Unload
# removes it last, after the driver (under the lock) and the rails.
svc_start = func(service_c, 'tbv_services_start')
svc_stop = func(service_c, 'tbv_services_stop')
assert 'register_verbs' not in svc_start and 'verbs_registered' not in svc_start and \
    at(svc_start, 'if (!bind_services) {', 'services start') < \
    at(svc_start, 'ret = bus_register_notifier(&pci_bus_type, &state->nhi_nb);', 'services start') < \
    at(svc_start, 'ret = tb_register_service_driver(&tbv_service_driver);', 'services start'), \
    'service.c: the NHI notifier is up before our service driver, whenever services bind'
assert re.search(r'ret = bus_register_notifier\(&pci_bus_type, &state->nhi_nb\);\s*'
                 r'if \(ret\) \{[^}]*goto err_unregister_native;\s*\}\s*state->nhi_nb_registered = true;', svc_start), \
    'service.c: no service binds without the NHI notifier'
assert re.search(r'mutex_lock\(&state->service_release_lock\);\s*'
                 r'ret = tb_register_service_driver\(&tbv_service_driver\);\s*'
                 r'if \(!ret\)\s*state->services_registered = true;\s*'
                 r'mutex_unlock\(&state->service_release_lock\);', svc_start) and \
    re.search(r'err_unwatch:\s*bus_unregister_notifier\(&pci_bus_type, &state->nhi_nb\);', svc_start), \
    'service.c: our service driver registers under service_release_lock, and a failure removes the notifier'
assert re.search(r'mutex_lock\(&state->service_release_lock\);\s*if \(state->services_registered\) \{\s*'
                 r'tb_unregister_service_driver\(&tbv_service_driver\);\s*'
                 r'state->services_registered = false;\s*\}\s*mutex_unlock\(&state->service_release_lock\);', svc_stop) and \
    at(svc_stop, 'tb_unregister_service_driver(', 'services stop') < \
    at(svc_stop, 'tbv_peer_wait_rail_teardowns(state);', 'services stop') < \
    at(svc_stop, 'bus_unregister_notifier(&pci_bus_type, &state->nhi_nb);', 'services stop'), \
    'service.c: unload unregisters our service driver under the lock, waits for the rails, then removes the notifier'
assert 'bus_register_notifier' not in ibdev and 'bus_unregister_notifier' not in ibdev, \
    'ibdev.c: a second PCI notifier'
init_fn = func(main_c, 'tbv_init')
assert at(init_fn, 'ret = tbv_services_start(&tbv_driver_state, bind_services,', 'init') < \
    at(init_fn, 'ret = tbv_ibdev_start(&tbv_driver_state, register_verbs);', 'init'), \
    'main.c: the NHI notifier (services) is up before any ib_device registers: nhi_watched is fixed'
assert re.search(r'list_for_each_entry\(dev, &state->ibdevs, node\)',
                 func(ibdev, 'tbv_ibdev_detach_matching_netdev')), \
    'ibdev.c: a netdev change reaches kept devices too'
# A QP waiting for a link drops its old binding after a grace period and
# sends again at once, so its sends count retries until a link is back.
release = func(ibdev, 'tbv_qp_release_foreign_rail')
assert re.search(r'if \(!next && lost == TBV_QP_LOST_WAIT\) \{[\s\S]*?'
                 r'synchronize_rcu\(\);\s*tbv_rail_release_binding\(rail, counted\);'
                 r'[\s\S]*?tbv_qp_schedule_timeout_now\(tqp\);\s*return;', release), \
    'ibdev.c: a waiting QP drops its binding after a grace period and resends'
# A device's rail changes now: no reader without state->lock.
assert 'READ_ONCE(dev->rail)' not in ibdev, 'ibdev.c: dev->rail read without the lock'
assert re.search(r'mutex_lock\(&dev->state->lock\);\s*if \(!dev->rail\)',
                 func(ibdev, 'tbv_get_hw_stats')), \
    'ibdev.c: the hardware counters read dev->rail under state->lock'
assert 'dev->xdomain' in func(ibdev, 'tbv_qp_routes_by_dest') and \
    'dev->rail' not in func(ibdev, 'tbv_qp_routes_by_dest'), \
    'ibdev.c: route by destination does not read dev->rail without the lock'
destroy = ibdev[ibdev.index('\nstatic int tbv_destroy_qp(struct ib_qp *qp,'):]
destroy = destroy[:destroy.index('\n}\n')]
assert re.search(r'struct tbv_ibdev \*dev = tbv_to_ibdev\(qp->device\);\s*'
                 r'mutex_lock\(&tqp->owner->lock\);\s*if \(dev->gsi_qp == tqp\)\s*'
                 r'dev->gsi_qp = NULL;', destroy) and 'tqp->rail->ibdev' not in ibdev, \
    "ibdev.c: a GSI QP's destroy clears its own device, not its rail's"
# An unbound QP: the control path takes the host's links, never tqp->rail.
control = func(ibdev, 'tbv_select_native_control_path_for_qp_locked')
assert re.search(r'if \(!tqp->rail\)\s*goto other_links;\s*peer = tqp->rail->peer;', control), \
    'ibdev.c: the control path of an unbound QP'
assert re.search(r'if \(tqp->rail && !tqp->rail->peer\)\s*return 0;', func(ibdev, 'tbv_qp_select_dest_rail_locked')) and \
    'if (tqp->rail && chosen == tqp->rail->peer)' in func(ibdev, 'tbv_qp_select_dest_rail_locked'), \
    'ibdev.c: INIT to RTR binds an unbound QP by destination'
for name in ('tbv_cancel_send_ctx_packets', 'tbv_cancel_read_ctx_packets'):
    assert not re.search(r'READ_ONCE\((send|read)->tqp->rail\)\)\s*return;', func(ibdev, name)), \
        f'ibdev.c: {name}() cancels the frames of an unbound QP too'
# Kept MADs (finding 2): a GSI QP without a rail resolves its destination.
assert '(!home || home->xd) &&' in func(ibdev, 'tbv_select_gsi_path_locked'), \
    "ibdev.c: a kept device's MADs go by destination"

# A post while its QP waits (finding 1).
post_send = func(ibdev, 'tbv_post_send_normal')
assert re.search(r'bool waits = ret == -ENOTCONN && tbv_qp_post_waits\(tqp\);\s*'
                 r'switch \(tbv_qp_unpost_send\(tqp, ctx, waits\)\)', post_send), \
    'ibdev.c: a send that found no path asks whether its QP waits'
unpost = func(ibdev, 'tbv_qp_unpost_send')
assert re.search(r'result = tbv_unpost_send_decide\(\s*tbv_qp_can_unpost_locked\(tqp, &tqp->pending_sends, &send->node,\s*'
                 r'send->psn\),\s*waits,\s*send->retryable && !tqp->closing &&\s*'
                 r'tqp->state != IB_QPS_ERR &&\s*tbv_qp_tx_timeout_jiffies_locked\(tqp\)\);', unpost), \
    'ibdev.c: tbv_qp_unpost_send() decides with tbv_unpost_send_decide()'
assert re.search(r'if \(result == TBV_UNPOST_DONE\) \{\s*list_del_init\(&send->node\);', unpost) and \
    re.search(r'\} else if \(result == TBV_UNPOST_POSTED\) \{\s*tbv_send_mark_queued\(send, jiffies\);\s*'
              r'tbv_qp_schedule_timeout_locked\(tqp\);', unpost), \
    'ibdev.c: a kept send is queued for its ACK timer'
dispatch = func(ibdev, 'tbv_qp_dispatch_pending_reads')
assert re.search(r'mutex_lock\(&tqp->owner->lock\);\s*path = tbv_select_native_data_path_for_qp_locked\(tqp\);\s*'
                 r'waits = !path && tbv_qp_post_waits_locked\(tqp\);\s*mutex_unlock\(&tqp->owner->lock\);', dispatch), \
    'ibdev.c: a READ that found no path asks whether its QP waits, under state->lock'
assert re.search(r'if \(tbv_read_requeue_decide\(read->retries, waits,\s*'
                 r'tbv_qp_resends_after_reset_locked\(tqp\)\) &&', dispatch), \
    'ibdev.c: the READ requeue decides with tbv_read_requeue_decide()'
assert dispatch.count('bool waits = false;') == 1, 'ibdev.c: waits is reset for every READ'

# Shutdown (finding 4): a reboot notifier ends keeping.
reboot = func(ibdev, 'tbv_ibdev_reboot_event')
assert re.search(r'mutex_lock\(&state->rail_register_lock\);\s*was = tbv_ibdev_reboot_locked\(state\);\s*'
                 r'mutex_unlock\(&state->rail_register_lock\);[\s\S]*tbv_ibdev_unregister_kept\(state, NULL\);', reboot), \
    'ibdev.c: the reboot notifier stops keeping and unregisters the kept devices'
assert at(start, 'register_reboot_notifier(&state->ibdev_reboot_nb)', 'start') < \
    at(start, 'state->register_enabled = true;', 'start') and \
    'state->ibdev_reboot_nb.notifier_call = tbv_ibdev_reboot_event;' in start, \
    'ibdev.c: the reboot notifier is up before any device registers'
assert at(stop, 'tbv_ibdev_unregister(dev);', 'stop') < \
    at(stop, 'unregister_reboot_notifier(&state->ibdev_reboot_nb);', 'stop') < \
    at(stop, 'cancel_work_sync(&state->ibdev_unpark_work);', 'stop'), \
    'ibdev.c: unload removes the reboot notifier'
assert 'tbv_ibdev_unregister_kept(state, nhi);' in unbinding, \
    'ibdev.c: the NHI unbind unregisters its kept devices'
# Our services on the NHI's XDomains are unbound in the notifier, while
# the NHI is mapped: on v7.3 tb_domain_remove() leaves the XDomains and
# their services registered, so tbv_service_remove() would never run and
# the rings would outlive the NHI. The devices are marked first (so the
# rails' removal unregisters their linked devices, not keeps them), and a
# device kept meanwhile goes after.
assert unbinding.count('tbv_ibdev_unregister_kept(state, nhi);') == 2 and \
    at(unbinding, 'tbv_ibdev_unregister_kept(state, nhi);', 'unbinding') < \
    at(unbinding, 'tbv_service_release_nhi(state, nhi);', 'unbinding') < \
    unbinding.rindex('tbv_ibdev_unregister_kept(state, nhi);'), \
    'ibdev.c: the NHI unbind marks its devices, unbinds our services on it, then unregisters what was kept'
release_nhi = func(service_c, 'tbv_service_release_nhi')
# The walk, the lock and the barrier run in the C below; that every path
# out of the walk drops the lock, here.
assert release_nhi.count('return;') == 1 and release_nhi.count('mutex_unlock(') == 1 and \
    re.search(r'mutex_unlock\(&state->service_release_lock\);\s*\}$', release_nhi), \
    'service.c: the NHI release leaves through the unlock'
release_one = func(service_c, 'tbv_service_release_one') + func(service_c, 'tbv_service_on_nhi')
assert 'drvdata' not in release_one and 'binding->' not in release_one and '->tb' not in release_one, \
    'service.c: a service matches by its XDomain\'s NHI, through tbv_service_xd_nhi() (never its binding, freed by a remove under way)'
# Review 5, finding 1: the release walks every device on the Thunderbolt
# bus (through our driver's bus pointer: tb_bus_type is not exported), not
# our driver's list, which a probe under way is not on yet.
assert 'driver_for_each_device' not in service_c and '&tb_bus_type' not in service_c and \
    re.search(r'bus_for_each_dev\(tbv_service_driver\.driver\.bus,\s*NULL, &m,\s*tbv_service_release_one\)', release_nhi), \
    'service.c: the NHI release walks the Thunderbolt bus, not our driver\'s list'
# Review 4, finding 1: a probe on a removed XDomain (left registered by an
# NHI unbind on v7.3, its domain freed) reads nothing of it but its flags,
# and is refused before any ring is allocated. What the check answers runs
# in the C below (tbv_service_probe_check()); here, that the probe asks it
# before anything else of the XDomain, and that it asks the flags first.
probe = func(service_c, 'tbv_service_probe')
probe_check_at = at(probe, 'ret = tbv_service_probe_check(tbv_service_state, xd, &nhi);', 'probe')
assert 'xd->' not in probe[:probe_check_at] and \
    probe_check_at < at(probe, 'binding = kzalloc(', 'probe') and \
    re.search(r'ret = tbv_service_probe_check\(tbv_service_state, xd, &nhi\);\s*if \(ret\) \{[^}]*return ret;', probe), \
    'service.c: the probe checks the XDomain before it reads it or binds'
# Review 4, finding 3: a rail's removal while its NHI unbinds never hands
# off to teardown_work, which would free its rings and tunnel after the
# NHI's remove(); the decision runs in the C below
# (tbv_peer_remove_hands_off()). Removals handed off before are waited
# for by the notifier, after the release: listed under state->lock until
# their path is destroyed. The probe notes the rail's NHI.
remove_loop = remove[at(remove, 'start = jiffies;', 'removal'):]
assert re.search(r'unsigned int ms = jiffies_to_msecs\(jiffies - start\);\s*'
                 r'if \(tbv_peer_remove_hands_off\(state, rail, ms\)\) \{', remove_loop) and \
    'TBV_RAIL_REMOVE_WAIT_MS' not in remove_loop.replace('next_warn = ms + TBV_RAIL_REMOVE_WARN_MS', ''), \
    'peer.c: the removal hands off only as tbv_peer_remove_hands_off() decides'
assert re.search(r'if \(!aborted && ms >= TBV_RAIL_REMOVE_ABORT_MS\) \{[^}]*tbv_path_abort\(&rail->path\);', remove_loop) and \
    re.search(r'tbv_ibdev_release_rail_qps\(state, rail\);\s*tbv_ibdev_kick_rails\(state, aborted\);\s*\}', remove_loop), \
    'peer.c: a removal that waits on stops the rings and keeps releasing QPs'
assert re.search(r'mutex_lock\(&state->lock\);[^}]*\}\s*refcount_inc\(&peer->refcnt\);\s*'
                 r'rail->teardown_deferred = true;\s*'
                 r'list_add_tail\(&rail->deferred_node, &state->deferred_rails\);\s*'
                 r'mutex_unlock\(&state->lock\);', remove_loop), \
    'peer.c: a removal handed off is listed for its NHI\'s unbind, under state->lock'
free_rail = func(peer_c, 'tbv_peer_free_rail')
assert re.search(r'tbv_path_destroy\(&rail->path, peer->xd\);\s*if \(rail->teardown_deferred\) \{\s*'
                 r'(?:/\*[^*]*\*/\s*)?mutex_lock\(&peer->state->lock\);\s*'
                 r'list_del_init\(&rail->deferred_node\);\s*mutex_unlock\(&peer->state->lock\);\s*\}\s*'
                 r'ida_free\(', free_rail), \
    'peer.c: a handed-off rail leaves the list once its path is destroyed, not before'
assert re.search(r'mutex_lock\(&state->lock\);\s*list_for_each_entry\(rail, &state->deferred_rails, deferred_node\) \{'
                 r'[\s\S]*\}\s*mutex_unlock\(&state->lock\);\s*return pending;',
                 func(peer_c, 'tbv_peer_nhi_teardown_pending')), \
    'peer.c: the handed-off removals are walked under state->lock'
wait_nhi = func(peer_c, 'tbv_peer_wait_nhi_teardowns')
assert re.search(r'while \(tbv_peer_nhi_teardown_pending\(state, nhi\)\) \{\s*msleep\(100\);', wait_nhi) and \
    'lock' not in wait_nhi, \
    'peer.c: the unbind waits for its NHI\'s handed-off removals, sleeping with no lock held'
assert 'INIT_LIST_HEAD(&state->deferred_rails);' in func(core_c, 'tbv_core_init'), \
    'core.c: the handed-off removals list is set up at load'
assert re.search(r'rail = tbv_peer_add_rail\(peer, &key, native_lane\);\s*if \(IS_ERR\(rail\)\) \{[^}]*\}\s*'
                 r'rail->nhi = nhi;', probe), \
    'service.c: the probe notes the rail\'s NHI before it allocates rings'
assert re.search(r'if \(tbv_nhi_note_event\(state, action, data\)\) \{\s*'
                 r'tbv_ibdev_nhi_unbinding\(state, data\);\s*'
                 r'tbv_peer_wait_nhi_teardowns\(state, data\);\s*\}', nhi_event), \
    'service.c: the NHI unbind waits for its handed-off rail removals after the release'
# Review 4, finding 5: the probe asks again once set up, as a mark that came
# meanwhile found nothing of it to release; and it unwinds.
assert re.search(r'if \(tbv_nhi_is_unbinding\(tbv_service_state, nhi\)\) \{[^}]*'
                 r'ret = -ENODEV;\s*goto err_remove_rail;\s*\}\s*binding->peer = peer;', probe), \
    'service.c: the probe refuses an NHI marked unbinding while it ran'
probe_check = func(service_c, 'tbv_service_probe_check')
assert re.search(r'\{\s*\*nhi = tbv_service_xd_nhi\(xd\);\s*if \(!\*nhi\)\s*return -ENODEV;', probe_check) and \
    at(probe_check, 'if (!*nhi)', 'probe check') < at(probe_check, 'tbv_service_native_domain_allowed(', 'probe check'), \
    'service.c: the probe check reads the XDomain\'s flags before its domain'
assert at(probe_check, 'if (!*nhi)', 'probe check') < at(probe_check, 'READ_ONCE((*nhi)->driver)', 'probe check'), \
    'service.c: the probe check reads the NHI\'s driver only through a live XDomain'
xd_nhi = func(service_c, 'tbv_service_xd_nhi')
assert at(xd_nhi, 'READ_ONCE(xd->removing)', 'xd nhi') < at(xd_nhi, 'xd->tb', 'xd nhi'), \
    'service.c: tbv_service_xd_nhi() reads the flags before the domain'
# Review 5, finding 2: native work checks the stop right before it enables
# a tunnel (tb->lock), under control_lock and state->lock, the lock the
# stop and removing are written under; what it answers runs in the
# service C half (tbv_native_control_tunnel_check_locked()). A stop ends
# the work with no retry.
tunnel_once = func(native_control_c, 'tbv_native_control_enable_tunnel_once')
assert re.search(r'mutex_lock\(&peer->control_lock\);\s*mutex_lock\(&state->lock\);\s*'
                 r'ret = tbv_native_control_tunnel_check_locked\(state, rail\);\s*'
                 r'mutex_unlock\(&state->lock\);\s*if \(!ret\)\s*'
                 r'ret = tbv_path_enable_tunnel\(&rail->path, peer->xd,\s*rail->remote_transmit_path\);\s*'
                 r'mutex_unlock\(&peer->control_lock\);', tunnel_once) and \
    tunnel_once.count('tbv_path_enable_tunnel(') == 1, \
    'native_control.c: the tunnel is enabled only right after the stop is checked under state->lock'
native_work = func(native_control_c, 'tbv_native_control_work')
assert re.search(r'ret = tbv_native_control_enable_tunnel_once\(peer, rail\);\s*'
                 r'rail->native_last_error = ret;\s*/\*[^*]*\*/\s*if \(ret == -ESHUTDOWN\)\s*goto out;\s*if \(ret\) \{',
                 native_work), \
    'native_control.c: native work that finds its rail stopped ends without a retry'
assert re.search(r'mutex_lock\(&state->lock\);\s*WRITE_ONCE\(rail->native_work_stop, true\);\s*mutex_unlock\(&state->lock\);',
                 func(native_control_c, 'tbv_native_control_cancel_rail')) and \
    re.search(r'mutex_lock\(&state->lock\);\s*rail->removing = true;\s*mutex_unlock\(&state->lock\);[\s\S]*'
              r'tbv_native_control_cancel_rail\(rail\);', remove), \
    'peer.c, native_control.c: removing and the stop are set under state->lock, removing first'
assert 'no tb->lock is held there' not in peer_c, 'peer.c: the false tb->lock comment is back'
# Review 5, finding 3: a removal that waits for its rail's references
# says what holds them: the warning every 10 s of the wait without a
# bound (and of a removal finished in the background) counts the bound
# QPs, data frames in flight, DMA-BUF jobs, ib_device publications and
# reset works.
assert re.search(r'if \(ms >= next_warn\) \{\s*tbv_peer_warn_rail_users\(rail, ms,', remove_loop) and \
    re.search(r'tbv_peer_warn_rail_users\(rail,\s*TBV_RAIL_REMOVE_WAIT_MS \+ waited \* 1000,',
              func(peer_c, 'tbv_peer_rail_teardown_work')), \
    'peer.c: a removal that waits warns with what holds its rail'
warn_users = func(peer_c, 'tbv_peer_warn_rail_users')
assert 'tbv_ibdev_rail_users(rail->peer->state, rail, &users);' in warn_users and \
    all(f'users.{f}' in warn_users for f in ('qps', 'frames', 'dmabuf_jobs', 'publishes', 'works')), \
    'peer.c: the warning prints every count'
rail_users = func(ibdev, 'tbv_ibdev_rail_users')
assert re.search(r'xa_lock_irqsave\(&state->verbs_qps_xa, flags\);\s*xa_for_each\(&state->verbs_qps_xa, index, tqp\)\s*'
                 r'if \(READ_ONCE\(tqp->rail\) == rail\)\s*users->qps\+\+;\s*xa_unlock_irqrestore', rail_users) and \
    'users->frames = tbv_rail_pending_data_frames(rail);' in rail_users and \
    'atomic_read(&rail->dmabuf_jobs)' in rail_users and 'atomic_read(&rail->publishes)' in rail_users and \
    'work_busy(&rail->reset_work)' in rail_users and 'work_busy(&rail->stale_work)' in rail_users, \
    'ibdev.c: tbv_ibdev_rail_users() counts what holds a rail'
for name, src in (('native_control.c', native_control_c), ('ibdev.c', ibdev)):
    assert not re.search(r'tbv_ibdev_rail_event\(state, \w+, true\);\s*tbv_rail_put\(', src) and \
        src.count('tbv_rail_get_publish(') == src.count('tbv_rail_put_publish('), \
        f'{name}: a publication holds its rail reference through tbv_rail_get_publish() and drops it with tbv_rail_put_publish()'
assert re.search(r'refcount_inc\(&rail->refcnt\);\s*atomic_inc\(&rail->dmabuf_jobs\);',
                 func(dmabuf_c, 'tbv_dmabuf_submit')) and \
    re.search(r'atomic_dec\(&job->route->dmabuf_jobs\);\s*tbv_rail_put\(job->route\);',
              func(dmabuf_c, 'tbv_dmabuf_tx_work')), \
    'verbs_dmabuf.c: a DMA-BUF job is counted on its rail for as long as it holds it'
exit_fn = func(main_c, 'tbv_exit')
assert at(exit_fn, 'tbv_ibdev_stop(&tbv_driver_state);', 'exit') < \
    at(exit_fn, 'tbv_services_stop(&tbv_driver_state);', 'exit'), \
    'main.c: unload unregisters the ib_devices before our services go'
unreg_kept = func(ibdev, 'tbv_ibdev_unregister_kept')
assert re.search(r'dev = tbv_ibdev_next_kept_locked\(state, nhi\);\s*if \(dev\)\s*'
                 r'tbv_ibdev_unlist_locked\(state, dev\);\s*mutex_unlock\(&state->rail_register_lock\);'
                 r'[\s\S]*tbv_ibdev_unregister\(dev\);', unreg_kept), \
    'ibdev.c: kept devices are unlisted under the lock and unregistered after'

# device_keep is fixed at load (finding 5).
assert 'module_param(device_keep, bool, 0444);' in ibdev, 'ibdev.c: device_keep writable at runtime'

# The netdev notifier never takes rail_register_lock (finding 6).
for name in ('tbv_ibdev_netdev_event', 'tbv_ibdev_detach_matching_netdev'):
    assert 'rail_register_lock)' not in func(ibdev, name), \
        f'ibdev.c: {name}() takes rail_register_lock under RTNL'
assert re.search(r'mutex_lock\(&state->ibdev_netdev_lock\);\s*list_for_each_entry\(dev, &state->ibdevs, node\)',
                 func(ibdev, 'tbv_ibdev_detach_matching_netdev')), \
    'ibdev.c: the netdev notifier walks the devices under ibdev_netdev_lock'
listing = func(ibdev, 'tbv_ibdev_list_locked')
assert re.search(r'mutex_lock\(&state->ibdev_netdev_lock\);\s*list_add_tail\(&dev->node, &state->ibdevs\);', listing) and \
    re.search(r'ndev = dev_get_by_name\(&init_net, name\);\s*if \(ndev != dev->netdev\) \{[\s\S]*?'
              r'tbv_ibdev_detach_netdev\(dev\);', listing), \
    'ibdev.c: a device listed after a netdev change detaches as the notifier would have'
assert re.search(r'mutex_lock\(&state->ibdev_netdev_lock\);\s*list_del_init\(&dev->node\);\s*'
                 r'mutex_unlock\(&state->ibdev_netdev_lock\);', func(ibdev, 'tbv_ibdev_unlist_locked')), \
    'ibdev.c: a device leaves the list under ibdev_netdev_lock too'
assert len(re.findall(r'list_(?:add_tail|del_init)\(&dev->node', ibdev)) == 2, \
    'ibdev.c: state->ibdevs changed outside tbv_ibdev_list_locked()/tbv_ibdev_unlist_locked()'

# Received MADs (the rdma_cm finding): every one goes to the GSI QP of the
# device tbv_mad_ibdev_locked() names, not the one of the rail it came on.
get_gsi = func(ibdev, 'tbv_path_get_gsi_qp')
assert re.search(r'mutex_lock\(&state->lock\);\s*dev = tbv_mad_ibdev_locked\(state, path->rail, dgid\);\s*'
                 r'if \(dev && dev->gsi_qp && tbv_qp_get_live\(dev->gsi_qp\)\)', get_gsi) and \
    'rail->ibdev' not in get_gsi, \
    'ibdev.c: a received MAD goes to the GSI QP tbv_mad_ibdev_locked() names'
rx_mad = func(ibdev, 'tbv_rx_handle_mad')
# Review finding 3: by the MAD's destination GID, the one the GRH carries,
# looked up in process context under state->lock (the receive path takes
# that mutex), from tbv_mad_ibdev_locked() alone.
assert 'tqp = tbv_path_get_gsi_qp(rx_path, &dgid);' in rx_mad and \
    re.search(r'tbv_gsi_meta_parse\(payload, hdr->length, &sgid, &dgid,', rx_mad) and \
    'grh.dgid = dgid;' in rx_mad, \
    "ibdev.c: a received MAD goes to a device by its destination GID"
assert re.search(r'wc\.pkey_index = 0;\s*wc\.port_num = 1;', rx_mad), \
    "ibdev.c: a received MAD's WC names the receiving device's port and P_Key index"
assert ibdev.count('tbv_ibdev_holds_gid(dev, dgid)') == 1 and \
    'tbv_ibdev_holds_gid(dev, dgid)' in func(ibdev, 'tbv_mad_ibdev_locked') and \
    ibdev.count('tbv_path_get_gsi_qp(') == 2, \
    'ibdev.c: the GID table is looked up for a received MAD only, under state->lock'
# state->mad_ibdevs: registration order, under state->lock, with ibdevs.
assert re.search(r'mutex_unlock\(&state->ibdev_netdev_lock\);\s*(?:/\*[^*]*(?:\*(?!/)[^*]*)*\*/\s*)?'
                 r'mutex_lock\(&state->lock\);\s*list_add_tail\(&dev->mad_node, &state->mad_ibdevs\);\s*'
                 r'mutex_unlock\(&state->lock\);\s*\}$', listing), \
    'ibdev.c: a new device goes last on state->mad_ibdevs, under state->lock'
assert re.search(r'mutex_lock\(&state->lock\);\s*(?:/\*[^*]*\*/\s*)?list_del_init\(&dev->mad_node\);'
                 r'[^}]*?mutex_unlock\(&state->lock\);', func(ibdev, 'tbv_ibdev_unlist_locked')), \
    'ibdev.c: a device leaves state->mad_ibdevs under state->lock when unlisted'
assert len(re.findall(r'list_(?:add_tail|del_init|add|del)\(&dev->mad_node', ibdev)) == 2, \
    'ibdev.c: state->mad_ibdevs changed outside tbv_ibdev_list_locked()/tbv_ibdev_unlist_locked()'
core_init = func(core_c, 'tbv_core_init')
assert 'INIT_LIST_HEAD(&dev->mad_node);' in register_one and \
    'INIT_LIST_HEAD(&state->mad_ibdevs);' in core_init and \
    'INIT_LIST_HEAD(&state->ibdevs);' in core_init and \
    'mutex_init(&state->service_release_lock);' in core_init and \
    'INIT_LIST_HEAD(&state->' not in start, \
    'core.c: the device lists and the release lock are set up at load, before the NHI notifier (services) can walk them'
# tbv_mad_ibdev_locked() reads dev->netdev under state->lock alone.
assert 'WRITE_ONCE(dev->netdev, ndev);' in func(ibdev, 'tbv_ibdev_attach_netdev') and \
    'WRITE_ONCE(dev->netdev, NULL);' in func(ibdev, 'tbv_ibdev_detach_netdev'), \
    "ibdev.c: a device's netdev is written for the receive path's lockless read"

# MAD senders (review finding 2): every received MAD notes the host its
# sender is on, after its GIDs are parsed and before it is handed to the
# MAD device; a host's senders go once no link leads to it.
assert re.search(r'tbv_rx_note_mad_src\(state, rx_path, hdr, &sgid\);\s*'
                 r'tqp = tbv_path_get_gsi_qp\(rx_path', rx_mad) and \
    at(rx_mad, 'ret = tbv_gsi_meta_parse(', 'receive') < at(rx_mad, 'tbv_rx_note_mad_src(', 'receive'), \
    "ibdev.c: a received MAD notes its sender's host"
assert re.search(r'struct tbv_state \{[^}]*?struct tbv_mad_src mad_srcs\[TBV_MAD_SRCS\];', tbv_h), \
    'tbv.h: the MAD sender cache is a bounded array in tbv_state'
assert re.search(r'list_del_init\(&peer->node\);[^}]*?if \(peer->remote_host_known\)\s*'
                 r'tbv_ibdev_forget_host_locked\(state,\s*peer->remote_host_id\);\s*\}\s*'
                 r'mutex_unlock\(&state->lock\);', func(peer_c, 'tbv_peer_put')), \
    "peer.c: a link's removal drops its host's MAD senders under state->lock"
apply_remote = func(native_control_c, 'tbv_native_control_apply_remote')
assert re.search(r'memcpy\(old_host, peer->remote_host_id,\s*sizeof\(old_host\)\);\s*restarted = true;\s*\}\s*'
                 r'memcpy\(peer->remote_host_id, remote->host_id,', apply_remote) and \
    re.search(r'peer->remote_host_known = true;\s*(?:/\*[^*]*(?:\*(?!/)[^*]*)*\*/\s*)?'
              r'if \(restarted\)\s*tbv_ibdev_forget_host_locked\(state, old_host\);', apply_remote), \
    "native_control.c: a restarted host's old ID loses its MAD senders once no link carries it"

# A QP created on a kept device: create_qp lets it be unbound, modify_qp
# binds it at INIT->RTR by destination or refuses RTS without a rail.
create = ibdev[ibdev.index('\nstatic int tbv_create_qp(struct ib_qp *qp,'):]
create = create[:create.index('\n}\n')]
assert re.search(r'mutex_lock\(&state->lock\);\s*tqp->rail = tbv_select_qp_rail_locked\(dev, gsi,\s*'
                 r'&tqp->rail_binding_counted\);\s*(?:/\*[^*]*\*/\s*)?'
                 r'if \(!tqp->rail && !tbv_qp_creates_unbound_locked\(dev, gsi\)\) \{\s*'
                 r'mutex_unlock\(&state->lock\);\s*return -ENOTCONN;', create), \
    'ibdev.c: create_qp on a kept device fails instead of creating the QP unbound'
assert create.count('-ENOTCONN') == 1, 'ibdev.c: create_qp has another -ENOTCONN'
modify = func(ibdev, 'tbv_modify_qp')
needs = at(modify, 'tbv_qp_rtr_needs_dest(tqp, route_rail)', 'modify_qp')
assert re.search(r'if \(cur_state == IB_QPS_INIT && next_state == IB_QPS_RTR &&\s*'
                 r'tbv_qp_rtr_needs_dest\(tqp, route_rail\)\) \{\s*ret = -ENOTCONN;\s*goto out_unlock;', modify), \
    'ibdev.c: INIT->RTR of an unbound QP that routing gives no rail is refused'
assert at(modify, 'ret = tbv_validate_modify_qp_locked(', 'modify_qp') < needs < \
    at(modify, 'old_rail = tqp->rail;', 'modify_qp') and \
    needs < at(modify, 'tqp->state = attr->qp_state;', 'modify_qp'), \
    'ibdev.c: the refusal comes after validation, before the binding and state change'
route_expr = modify[at(modify, 'route = (attr_mask & IB_QP_AV)', 'modify_qp'):]
route_expr = route_expr[:route_expr.index(';')]
assert 'tbv_qp_routes_by_dest(tqp, dev, &attr->ah_attr)' in route_expr and \
    'rail' not in route_expr, \
    'ibdev.c: whether INIT->RTR routes by destination depends on the QP and device, not a rail'
assert re.search(r'ret = tbv_qp_select_dest_rail_locked\(tqp, dev, &attr->ah_attr,[\s\S]*?\);\s*'
                 r'if \(ret\) \{\s*mutex_unlock\(&dev->state->lock\);\s*return ret;', modify), \
    'ibdev.c: INIT->RTR with no link or route to the destination fails, the QP stays in INIT'

# --- Run -------------------------------------------------------------------

lost_enum = re.search(r'^enum tbv_qp_link_lost \{[\s\S]*?^\};', ibdev, re.M).group(0)
mad_src_decl = re.search(r'^#define TBV_MAD_SRCS \d+\nstruct tbv_mad_src \{[\s\S]*?^\};', tbv_h, re.M).group(0)
mad_src_age = re.search(r'^#define TBV_MAD_SRC_MAX_AGE_MS .*$', ibdev, re.M).group(0)
unpost_enum = re.search(r'^enum tbv_unpost \{[\s\S]*?^\};', ibdev, re.M).group(0)
body = funcs(ibdev, (
    'tbv_to_ibdev', 'tbv_qp_rr_distance', 'tbv_ibdev_rail_publish_ready_locked',
    'tbv_rail_bindable_locked', 'tbv_select_peer_rail_locked',
    'tbv_select_qp_rail_locked', 'tbv_rail_release_binding',
    'tbv_peer_is_self_locked', 'tbv_peer_same_nhi',
    'tbv_pick_peer_for_host_locked', 'tbv_qp_sibling_peer_locked',
    'tbv_qp_sibling_rail_locked',
    'tbv_qp_link_lost_locked', 'tbv_qp_unbind_lost_rail_locked',
    'tbv_qp_release_foreign_rail', 'tbv_qp_waits_for_link_locked',
    'tbv_qp_rebind_waiting', 'tbv_rail_get_data_ready_locked',
    'tbv_collect_peer_data_paths_locked',
    'tbv_collect_native_data_paths_for_qp_locked',
    'tbv_collect_qp_paths_locked', 'tbv_pick_least_loaded_path',
    'tbv_select_native_data_path_for_qp_locked',
    'tbv_select_native_control_path_for_qp_locked',
    'tbv_ibdev_port_active', 'tbv_ibdev_keeps_locked',
    'tbv_ibdev_find_kept_locked', 'tbv_ibdev_keep_locked',
    'tbv_ibdev_adopt_locked',
    # Finding 1: a post while its QP waits.
    'tbv_unpost_send_decide', 'tbv_read_requeue_decide',
    # ... or is still bound to a link going away or resetting (hardware T4).
    'tbv_qp_link_going_locked', 'tbv_qp_post_waits_locked',
    'tbv_qp_post_waits',
    # Finding 2: a kept device's MADs.
    'tbv_peer_has_gid_locked', 'tbv_resolve_dest_host_locked',
    'tbv_select_gsi_path_locked',
    # Review finding 2: the MAD sender cache.
    'tbv_mad_src_fresh', 'tbv_mad_src_note_locked', 'tbv_mad_src_host_locked',
    'tbv_ibdev_forget_host_locked', 'tbv_rx_note_mad_src',
    # Finding 3: port events.
    'tbv_ibdev_report_port',
    # Finding 4: reboot and NHI unbind.
    'tbv_ibdev_next_kept_locked', 'tbv_ibdev_reboot_locked',
    # A QP created on a device with no bindable link, bound at RTR.
    'tbv_ibdev_link_bindable_locked',
    'tbv_qp_creates_unbound_locked', 'tbv_qp_rtr_needs_dest',
    'tbv_qp_route_locked', 'tbv_qp_select_dest_rail_locked',
    # Which device's GSI QP takes a received MAD, and the listing and
    # unlisting that set the order.
    'tbv_ibdev_holds_gid', 'tbv_mad_ibdev_locked',
    'tbv_ibdev_unlist_locked', 'tbv_ibdev_list_locked',
))

shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
#define SHIM static __attribute__((unused))
#define U32_MAX 0xffffffffu
#define IB_DEVICE_NAME_MAX 64
#define TBV_NATIVE_MAX_DATA_PATHS 8
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define lockdep_assert_held(l) ((void)(l))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
#define max_t(t,a,b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
/* HZ 1000; the tests move jiffies by hand. */
static unsigned long jiffies = 1000;
#define time_before(a, b) ((long)((a) - (b)) < 0)
#define msecs_to_jiffies(m) ((unsigned long)(m))
/* A lock taken twice, or dropped unheld, fails the run. */
struct mutex { int held; };
SHIM void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
SHIM void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
struct list_head { struct list_head *next, *prev; };
/* Nodes that may join or leave a list only under a given lock. */
static struct { struct list_head *node; struct mutex *lock; } watched[2];
SHIM void list_watch_check(struct list_head *n)
{
	unsigned int i;

	for (i = 0; i < 2; i++)
		if (watched[i].node == n)
			assert(watched[i].lock->held);
}
SHIM void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
SHIM void list_add_tail(struct list_head *n, struct list_head *h)
{
	list_watch_check(n);
	n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n;
}
SHIM void list_del_init(struct list_head *n)
{
	list_watch_check(n);
	n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n);
}
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
typedef struct { int counter; } atomic_t;
SHIM int atomic_read(const atomic_t *v) { return v->counter; }
SHIM void atomic_inc(atomic_t *v) { v->counter++; }
SHIM void atomic_dec(atomic_t *v) { assert(v->counter > 0); v->counter--; }
typedef struct { int refs; } refcount_t;
SHIM void refcount_inc(refcount_t *r) { assert(r->refs > 0); r->refs++; }
SHIM bool refcount_inc_not_zero(refcount_t *r)
{ if (!r->refs) return false; r->refs++; return true; }
enum ib_qp_state { IB_QPS_RESET, IB_QPS_INIT, IB_QPS_RTR, IB_QPS_RTS,
		   IB_QPS_SQD, IB_QPS_SQE, IB_QPS_ERR };
enum ib_qp_type { IB_QPT_GSI = 1, IB_QPT_RC = 2 };
enum ib_event_type { IB_EVENT_PORT_ACTIVE = 9, IB_EVENT_PORT_ERR = 10 };
enum tbv_host_info_state { TBV_HOST_INFO_UNKNOWN, TBV_HOST_INFO_KNOWN };
union ib_gid { u8 raw[16]; };
struct ib_global_route { union ib_gid dgid; };
struct rdma_ah_attr { struct ib_global_route grh; };
SHIM const struct ib_global_route *rdma_ah_read_grh(const struct rdma_ah_attr *a)
{ return &a->grh; }
struct device { int id; };
SHIM const char *dev_name(const struct device *d) { (void)d; return "nhi"; }
struct ib_device { int unused; };
/*
 * The GID tables: gid_devs[i] holds the GIDs whose 16 bytes are each
 * gid_tables[i][j] (0 ends the row). Every lookup's reference is put.
 */
struct ib_gid_attr { int unused; };
/*
 * The RoCE netdev, for tbv_ibdev_list_locked(): dev_get_by_name() finds
 * it by name while roce_ndev_up (not unregistered or renamed).
 */
struct net { int unused; };
static struct net init_net;
struct net_device { char name[16]; };
static struct net_device roce_ndev = { "tbvnet" };
static bool roce_ndev_up = true;
static int ndev_refs, detaches;
SHIM struct net_device *dev_get_by_name(struct net *net, const char *name)
{
	assert(net == &init_net);
	if (!roce_ndev_up || strcmp(name, roce_ndev.name))
		return NULL;
	ndev_refs++;
	return &roce_ndev;
}
SHIM void dev_put(struct net_device *ndev)
{
	assert(ndev == &roce_ndev && ndev_refs > 0);
	ndev_refs--;
}
enum ib_gid_type { IB_GID_TYPE_IB, IB_GID_TYPE_ROCE, IB_GID_TYPE_ROCE_UDP_ENCAP };
#define ERR_PTR(e) ((void *)(long)(e))
#define IS_ERR(p) ((unsigned long)(p) >= (unsigned long)-4095)
static struct ib_device *gid_devs[4];
static u8 gid_tables[4][4];
static int gid_refs;
SHIM const struct ib_gid_attr *rdma_find_gid_by_port(struct ib_device *ib,
						      const union ib_gid *gid,
						      enum ib_gid_type type,
						      u32 port,
						      struct net_device *ndev)
{
	static struct ib_gid_attr attr;
	int i, j;

	/* RoCE v2, the one port, any netdev, as rdma_cm binds addresses. */
	assert(type == IB_GID_TYPE_ROCE_UDP_ENCAP && port == 1 && !ndev);
	for (i = 0; i < 4; i++)
		for (j = 0; gid_devs[i] == ib && j < 4 && gid_tables[i][j]; j++)
			if (gid->raw[0] == gid_tables[i][j]) {
				gid_refs++;
				return &attr;
			}
	return ERR_PTR(-ENOENT);
}
SHIM void rdma_put_gid_attr(const struct ib_gid_attr *attr)
{
	(void)attr;
	assert(gid_refs > 0);
	gid_refs--;
}
struct ib_qp { struct ib_device *device; u32 qp_num; };
struct tb { int unused; };
struct tb_xdomain { struct tb *tb; };
/* Only whether a frame was relayed from a third host. */
struct tbv_native_data_header { u8 routed; };
@MAD_SRC_DECL@
struct tbv_state {
	struct mutex lock;
	struct mutex rail_register_lock;
	struct mutex ibdev_netdev_lock;
	struct list_head peers;
	struct list_head ibdevs;
	struct list_head mad_ibdevs;
	struct tbv_mad_src mad_srcs[TBV_MAD_SRCS];
	u8 native_host_id[16];
	bool register_enabled;
};
struct tbv_peer {
	struct list_head node;
	struct tbv_state *state;
	struct tb_xdomain *xd;
	struct list_head rails;
	u32 peer_id;
	bool remote_host_known;
	u8 remote_host_id[16];
	u32 native_qp_rr_rail_id;
	u8 host_info;
	bool host_info_truncated;
	u8 (*remote_gids)[16];
	u32 remote_gid_count;
};
struct tbv_rail;
struct tbv_path { struct tbv_rail *rail; bool rx_dead; bool busy; };
struct tbv_ibdev;
struct tbv_rail {
	struct list_head node;
	struct tbv_peer *peer;
	struct tbv_path path;
	u32 rail_id;
	bool removing;
	bool ready;
	/* Carries no routes now (tbv_rail_routed_ok_locked() false). */
	bool no_routes;
	struct tbv_ibdev *ibdev;
	atomic_t native_qp_bind_count;
	refcount_t refcnt;
};
struct tbv_qp {
	struct ib_qp base;
	struct tbv_state *owner;
	struct tbv_rail *rail;
	u8 last_host[16];
	bool last_host_known;
	struct mutex post_lock;
	enum ib_qp_type type;
	enum ib_qp_state state;
	u16 route_dst;
	bool rail_binding_counted;
	bool closing;
};
struct tbv_ibdev {
	struct ib_device base;
	struct tbv_state *state;
	struct tbv_qp *gsi_qp;
	struct tbv_rail *rail;
	struct list_head node;
	struct list_head mad_node;
	struct device *nhi;
	u32 lane;
	bool xdomain;
	bool dying;
	bool nhi_watched;
	bool nhi_gone;
	char name[IB_DEVICE_NAME_MAX];
	struct mutex port_event_lock;
	bool port_reported_active;
	/* The RoCE netdev: keep and adopt must leave it alone. */
	struct net_device *netdev;
};
/* The netdev notifier's detach, under ibdev_netdev_lock. */
SHIM void tbv_ibdev_detach_netdev(struct tbv_ibdev *dev)
{
	assert(dev->state->ibdev_netdev_lock.held);
	dev->netdev = NULL;
	detaches++;
}
/* The events sent, in order, for tbv_ibdev_report_port(). */
static enum ib_event_type port_events[8];
static int nport_events;
SHIM void tbv_ibdev_port_event(struct tbv_ibdev *dev, enum ib_event_type type)
{
	(void)dev;
	assert(dev->port_event_lock.held);
	assert(nport_events < 8);
	port_events[nport_events++] = type;
}
static bool dmabuf;
static bool device_keep = true;
/* The roce_netdev parameter: NULL when none is named. */
static const char *netdev_name;
SHIM const char *tbv_ibdev_netdev_name(void) { return netdev_name; }
static int rcu_syncs, timeouts_now, errors;
SHIM bool tbv_dmabuf_verbs_enabled(void) { return dmabuf; }
SHIM bool tbv_dmabuf_rail_ready(struct tbv_rail *r) { (void)r; return true; }
SHIM bool tbv_rail_data_ready(const struct tbv_rail *r) { return r && r->ready; }
SHIM u32 tbv_rail_pending_data_frames(struct tbv_rail *r) { (void)r; return 0; }
/* Only routed QPs ask; route-exclusive-smoke.py runs the real one. */
SHIM bool tbv_rail_routed_ok_locked(const struct tbv_rail *r) { return !r->no_routes; }
/*
 * The routing table: host B is node 0x0b; host C (GIDs 0x0c...), with no
 * link of this host, is node route_node_c (0: no route), through host B.
 */
static u16 route_node_c;
SHIM bool tbv_route_find_gid_locked(struct tbv_state *s, const u8 *gid,
				    u8 host[16], u16 *node)
{
	(void)s;
	if (!route_node_c || gid[0] != 0xc)
		return false;
	memset(host, 0xc, 16);
	*node = route_node_c;
	return true;
}
SHIM u16 tbv_route_host_node_locked(struct tbv_state *s, const u8 host[16])
{ (void)s; return host[0] == 0xc ? route_node_c : host[0]; }
/* No route_force rules. */
SHIM int tbv_route_forced_locked(struct tbv_state *s, u16 dst, u8 via[16],
				 u16 *via_node, u32 *bw)
{ (void)s; (void)dst; (void)via; (void)via_node; (void)bw; return -ENOENT; }
SHIM int tbv_route_next_hop_locked(struct tbv_state *s, u16 dst, u8 via[16],
				   u16 *via_node, u32 *bw)
{
	(void)s;
	if (!route_node_c || dst != route_node_c)
		return -EHOSTUNREACH;
	memset(via, 0xb, 16);
	*via_node = 0x0b;
	*bw = 0;
	return 0;
}
SHIM bool tbv_path_tx_busy(struct tbv_path *p) { return p->busy; }
SHIM void tbv_native_control_path_score(struct tbv_path *p, u32 *d, u32 *c)
{ (void)p; *d = 0; *c = 0; }
/*
 * Loop cables: rail-sibling-smoke.py runs the real one. Here the other end
 * of every rail's cable is loop_other_end (none unless a test sets it).
 */
static struct tbv_peer *loop_other_end;
SHIM struct tbv_peer *tbv_loop_cable_other_end_locked(struct tbv_state *s,
						      const struct tbv_rail *r)
{ (void)s; (void)r; return loop_other_end; }
/* Every rail keeps the reference its peer list holds. */
SHIM void tbv_rail_put(struct tbv_rail *r) { assert(r->refcnt.refs > 1); r->refcnt.refs--; }
SHIM void synchronize_rcu(void) { rcu_syncs++; }
SHIM void tbv_qp_schedule_timeout_now(struct tbv_qp *q) { (void)q; timeouts_now++; }
SHIM bool tbv_qp_mark_error(struct tbv_qp *q) { q->state = IB_QPS_ERR; errors++; return true; }
SHIM void tbv_smoke_log(const char *fmt, ...) { (void)fmt; }
#define pr_info(...) tbv_smoke_log(__VA_ARGS__)
#define pr_debug(...) tbv_smoke_log(__VA_ARGS__)
#define pr_warn_ratelimited(...) tbv_smoke_log(__VA_ARGS__)
static u32 tbv_collect_qp_paths_locked(struct tbv_qp *tqp,
				       struct tbv_path **paths, u32 max_paths,
				       bool any);
'''

test = r'''
/*
 * This host (id 5) with two NHIs, each with one link to host B: link A on
 * NHI 0 (peer 0, rail 0, device 0, "usb4_rdma0"), link B on NHI 1 (peer
 * 1, rail 1, device 1, "usb4_rdma5"). Rail 2: link B again after a rebind
 * (peer 2, not listed until a test adds it). The fault: this host unbinds
 * link B with a QP of device 1 on it.
 */
static struct tbv_state state;
static struct device nhi[2];
static struct tb tbs[2];
static struct tb_xdomain xd[3];
static struct tbv_peer peers[3];
static struct tbv_rail rails[3];
static struct tbv_ibdev devs[2];
static struct tbv_qp qp, gsi;

static void add_peer(int i, int domain, u8 host)
{
	xd[i].tb = &tbs[domain];
	peers[i] = (struct tbv_peer){ .state = &state, .xd = &xd[i],
				      .peer_id = 10 + i,
				      .remote_host_known = true };
	memset(peers[i].remote_host_id, host, 16);
	INIT_LIST_HEAD(&peers[i].rails);
	list_add_tail(&peers[i].node, &state.peers);
	rails[i] = (struct tbv_rail){ .peer = &peers[i], .rail_id = 0,
				      .ready = true, .refcnt = { 1 } };
	rails[i].path.rail = &rails[i];
	list_add_tail(&rails[i].node, &peers[i].rails);
}

static void add_dev(int i, struct tbv_rail *rail, int domain, const char *name)
{
	devs[i] = (struct tbv_ibdev){ .state = &state, .rail = rail,
				      .nhi = &nhi[domain], .lane = 0,
				      .xdomain = true, .nhi_watched = true,
				      .port_reported_active = true,
				      .netdev = &roce_ndev };
	snprintf(devs[i].name, sizeof(devs[i].name), "%s", name);
	list_add_tail(&devs[i].node, &state.ibdevs);
	list_add_tail(&devs[i].mad_node, &state.mad_ibdevs);
	rail->ibdev = &devs[i];
}

/* @qp of device @d on @rail (counted), RTS. */
static void bind_qp(struct tbv_qp *q, int d, struct tbv_rail *rail)
{
	*q = (struct tbv_qp){ .base = { .device = &devs[d].base, .qp_num = 0x100 + d },
			      .owner = &state, .rail = rail, .type = IB_QPT_RC,
			      .state = IB_QPS_RTS, .rail_binding_counted = true };
	refcount_inc(&rail->refcnt);
	atomic_inc(&rail->native_qp_bind_count);
}

static void setup(void)
{
	memset(&state, 0, sizeof(state));
	memset(watched, 0, sizeof(watched));
	roce_ndev_up = true;
	ndev_refs = detaches = 0;
	memset(state.native_host_id, 5, 16);
	INIT_LIST_HEAD(&state.peers);
	INIT_LIST_HEAD(&state.ibdevs);
	INIT_LIST_HEAD(&state.mad_ibdevs);
	state.register_enabled = true;
	netdev_name = "tbvnet";
	memset(gid_devs, 0, sizeof(gid_devs));
	memset(gid_tables, 0, sizeof(gid_tables));
	gid_refs = 0;
	add_peer(0, 0, 0xb);
	add_peer(1, 1, 0xb);
	add_dev(0, &rails[0], 0, "usb4_rdma0");
	add_dev(1, &rails[1], 1, "usb4_rdma5");
	/* The GSI QP of device 1, on its own rail (not counted). */
	gsi = (struct tbv_qp){ .base = { .device = &devs[1].base, .qp_num = 1 },
			       .owner = &state, .rail = &rails[1], .type = IB_QPT_GSI,
			       .state = IB_QPS_RTS };
	refcount_inc(&rails[1].refcnt);
	devs[1].gsi_qp = &gsi;
	bind_qp(&qp, 1, &rails[1]);
	dmabuf = false;
	device_keep = true;
	rcu_syncs = timeouts_now = errors = 0;
	nport_events = 0;
	route_node_c = 0;
	loop_other_end = NULL;
}

/* Link B goes away on this host, as tbv_peer_remove_rail() does it. */
static void remove_link_b(void)
{
	bool gsi_counted = true;

	rails[1].removing = true;
	assert(tbv_ibdev_keeps_locked(&state, &devs[1]));
	assert(tbv_ibdev_keep_locked(&state, &devs[1], &rails[1], &gsi_counted));
	assert(!gsi_counted);
	/* The caller drops the GSI QP's binding after a grace period. */
	tbv_rail_release_binding(&rails[1], gsi_counted);
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
}

static void test_keep(void)
{
	/* Kept: no rail, port DOWN, its GSI QP unbound; device 0 untouched. */
	setup();
	assert(tbv_ibdev_port_active(&devs[1]));
	remove_link_b();
	assert(!devs[1].rail && !rails[1].ibdev && !gsi.rail);
	assert(!tbv_ibdev_port_active(&devs[1]) && tbv_ibdev_port_active(&devs[0]));
	assert(devs[0].rail == &rails[0] && rails[0].ibdev == &devs[0]);
	/* A kept device takes no new QP, and does not warn. */
	{
		bool counted = true;

		assert(!tbv_select_qp_rail_locked(&devs[1], false, &counted) &&
		       !counted);
		assert(!tbv_select_qp_rail_locked(&devs[1], true, &counted));
	}
	/* The lock helpers left nothing held. */
	assert(!state.lock.held && !qp.post_lock.held);

	/* Never kept: NHI going away, unwatched NHI, loopback rail,
	 * unloading, the parameter off, already dying. */
	setup();
	devs[1].nhi_gone = true;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	devs[1].nhi_watched = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	devs[1].xdomain = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	state.register_enabled = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	device_keep = false;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
	setup();
	devs[1].dying = true;
	assert(!tbv_ibdev_keeps_locked(&state, &devs[1]));
}

static void test_qp_moves(void)
{
	/* The hardware fault: link A still reaches host B, the QP moves. */
	setup();
	remove_link_b();
	assert(qp.rail == &rails[0] && qp.rail_binding_counted);
	assert(qp.state == IB_QPS_RTS && !errors && timeouts_now == 1);
	assert(atomic_read(&rails[0].native_qp_bind_count) == 1 &&
	       rails[0].refcnt.refs == 2);
	assert(rails[1].refcnt.refs == 1 &&
	       !atomic_read(&rails[1].native_qp_bind_count));
	/* It stripes over every link to its host, link A included. */
	{
		struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];

		mutex_lock(&state.lock);
		assert(tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8) == 1 &&
		       paths[0] == &rails[0].path);
		mutex_unlock(&state.lock);
		tbv_rail_put(&rails[0]);
	}
}

static void test_qp_waits(void)
{
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];
	struct tbv_path *path;

	/* No other link to host B: unbound, still RTS, sending again. */
	setup();
	rails[0].ready = false;
	remove_link_b();
	assert(!qp.rail && !qp.rail_binding_counted && qp.state == IB_QPS_RTS);
	assert(qp.last_host_known && qp.last_host[0] == 0xb && !errors);
	assert(rcu_syncs == 1 && timeouts_now == 1);
	assert(rails[1].refcnt.refs == 1 &&
	       !atomic_read(&rails[1].native_qp_bind_count));

	/* Its frames find no path: each try counts a retry, not a crash. */
	mutex_lock(&state.lock);
	assert(!tbv_select_native_data_path_for_qp_locked(&qp));
	assert(!tbv_select_native_control_path_for_qp_locked(&qp, NULL));
	assert(!tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8));
	/* Cancels still search host B's links for its frames. */
	rails[0].path.busy = true;
	assert(tbv_collect_qp_paths_locked(&qp, NULL, U32_MAX, true) == 1);
	assert(tbv_qp_waits_for_link_locked(&qp));
	mutex_unlock(&state.lock);
	rails[0].path.busy = false;

	/* Nothing up yet: the work leaves it waiting. */
	tbv_qp_rebind_waiting(&qp);
	assert(!qp.rail && timeouts_now == 1);

	/* Link A is ready again: data and ACKs take it before the rebind. */
	rails[0].ready = true;
	mutex_lock(&state.lock);
	path = tbv_select_native_data_path_for_qp_locked(&qp);
	assert(path == &rails[0].path);
	tbv_rail_put(&rails[0]);
	path = tbv_select_native_control_path_for_qp_locked(&qp, NULL);
	assert(path == &rails[0].path);
	tbv_rail_put(&rails[0]);
	mutex_unlock(&state.lock);

	/* The work binds it, counted, and sends again at once. */
	tbv_qp_rebind_waiting(&qp);
	assert(qp.rail == &rails[0] && qp.rail_binding_counted);
	assert(atomic_read(&rails[0].native_qp_bind_count) == 1 &&
	       rails[0].refcnt.refs == 2 && timeouts_now == 2);
	assert(!state.lock.held && !qp.post_lock.held);
	/* Once bound it is not taken again. */
	tbv_qp_rebind_waiting(&qp);
	assert(rails[0].refcnt.refs == 2 && timeouts_now == 2);

	/* Link B itself comes back (a new rail): the QP waits for it too. */
	setup();
	rails[0].ready = false;
	remove_link_b();
	add_peer(2, 1, 0xb);
	rails[2].ibdev = &devs[1];
	tbv_qp_rebind_waiting(&qp);
	assert(qp.rail == &rails[2] && qp.rail_binding_counted);
}

static void test_qp_fails(void)
{
	/* Routed, DMA-BUF, ERR, or to this host (a loop cable): ERR, unbound. */
	setup();
	rails[0].ready = false;
	qp.route_dst = 0x12;
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && errors == 1);
	assert(rails[1].refcnt.refs == 1 && rcu_syncs == 1 && !timeouts_now);
	mutex_lock(&state.lock);
	assert(!tbv_qp_waits_for_link_locked(&qp));
	mutex_unlock(&state.lock);

	setup();
	dmabuf = true;
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && errors == 1);

	setup();
	rails[0].ready = false;
	qp.state = IB_QPS_ERR;
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && rails[1].refcnt.refs == 1);
	assert(!timeouts_now && rcu_syncs == 1);
	/* In ERR it does not wait: a link back binds nothing. */
	rails[0].ready = true;
	tbv_qp_rebind_waiting(&qp);
	assert(!qp.rail && rails[0].refcnt.refs == 1);

	setup();
	rails[0].ready = false;
	memset(peers[1].remote_host_id, 5, 16);
	remove_link_b();
	assert(!qp.rail && qp.state == IB_QPS_ERR && errors == 1);
}

static void test_qp_today(void)
{
	/*
	 * A QP of device 0 on link B, device 0 keeping link A, which does not
	 * reach host B now: ERR and back to link A, as before.
	 */
	setup();
	rails[1].refcnt.refs--;
	atomic_dec(&rails[1].native_qp_bind_count);
	bind_qp(&qp, 0, &rails[1]);
	rails[0].ready = false;
	rails[1].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(qp.rail == &rails[0] && !qp.rail_binding_counted);
	assert(qp.state == IB_QPS_ERR && errors == 1 && rcu_syncs == 1);
	assert(rails[1].refcnt.refs == 2);	/* the GSI QP's */

	/* Its device is being unregistered: the destroy drops the binding. */
	setup();
	devs[1].dying = true;
	devs[1].rail = NULL;
	rails[1].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(qp.rail == &rails[1] && qp.state == IB_QPS_RTS && !errors);

	/*
	 * Its device's own link is going away at the same time: nothing yet,
	 * no ERR; the next pass finds the device kept or dying.
	 */
	setup();
	rails[1].refcnt.refs--;
	atomic_dec(&rails[1].native_qp_bind_count);
	bind_qp(&qp, 0, &rails[1]);
	rails[0].removing = true;
	rails[1].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(qp.rail == &rails[1] && qp.state == IB_QPS_RTS && !errors);

	/* Bound elsewhere already (its device's live link): nothing. */
	setup();
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&qp, &rails[0]);
	assert(qp.rail == &rails[1] && !errors && !timeouts_now);
	assert(atomic_read(&rails[1].native_qp_bind_count) == 1 &&
	       !atomic_read(&rails[0].native_qp_bind_count));
}

static void test_adopt(void)
{
	struct tbv_ibdev *dev;
	bool gsi_counted;

	/* Link B back on NHI 1: device 1 takes it, its GSI QP binds again. */
	setup();
	remove_link_b();
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	dev = tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5");
	assert(dev == &devs[1]);
	tbv_ibdev_adopt_locked(&state, dev, &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	assert(devs[1].rail == &rails[2] && rails[2].ibdev == &devs[1]);
	assert(gsi.rail == &rails[2] && !gsi.rail_binding_counted &&
	       rails[2].refcnt.refs == 2);
	assert(tbv_ibdev_port_active(&devs[1]));
	/* Linked again: never taken by another rail. */
	mutex_lock(&state.rail_register_lock);
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5"));
	mutex_unlock(&state.rail_register_lock);
	/* And kept again when that rail goes. */
	rails[2].removing = true;
	gsi_counted = true;
	assert(tbv_ibdev_keep_locked(&state, &devs[1], &rails[2], &gsi_counted));
	assert(!gsi.rail && !devs[1].rail);
	tbv_rail_release_binding(&rails[2], gsi_counted);

	/* Only a kept device of the same NHI and lane. */
	setup();
	remove_link_b();
	mutex_lock(&state.rail_register_lock);
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[0], 0, "usb4_rdma5"));
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 1, "usb4_rdma6"));
	/* Another name on that NHI and lane (a route name): still device 1. */
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5_1") ==
	       &devs[1]);
	/* Its NHI going away: never. */
	devs[1].nhi_gone = true;
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5"));
	devs[1].nhi_gone = false;
	devs[1].dying = true;
	assert(!tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5"));
	mutex_unlock(&state.rail_register_lock);

	/*
	 * Two kept on one NHI and lane (a route-named link's device listed
	 * first): the one registered under the rail's own name.
	 */
	setup();
	devs[0].nhi = &nhi[1];
	devs[0].rail = NULL;
	rails[0].ibdev = NULL;
	snprintf(devs[0].name, sizeof(devs[0].name), "usb4_rdma5_1");
	remove_link_b();
	mutex_lock(&state.rail_register_lock);
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5") ==
	       &devs[1]);
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5_1") ==
	       &devs[0]);
	assert(tbv_ibdev_find_kept_locked(&state, &nhi[1], 0, "usb4_rdma5_2") ==
	       &devs[0]);
	mutex_unlock(&state.rail_register_lock);
}

static void test_unbound_paths(void)
{
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];

	/* Unbound with no host known: nothing at all. */
	setup();
	qp.rail = NULL;
	qp.last_host_known = false;
	rails[0].path.busy = rails[1].path.busy = true;
	mutex_lock(&state.lock);
	assert(!tbv_collect_qp_paths_locked(&qp, NULL, U32_MAX, true));
	assert(!tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8));
	assert(!tbv_select_native_data_path_for_qp_locked(&qp));
	assert(!tbv_select_native_control_path_for_qp_locked(&qp, NULL));
	assert(!tbv_qp_waits_for_link_locked(&qp));
	mutex_unlock(&state.lock);

	/* Unbound with host B known: both links to it, not other hosts'. */
	setup();
	qp.rail = NULL;
	qp.last_host_known = true;
	memset(qp.last_host, 0xb, 16);
	add_peer(2, 0, 0xc);
	rails[2].ibdev = &devs[0];
	mutex_lock(&state.lock);
	assert(tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8) == 2);
	assert(paths[0] != &rails[2].path && paths[1] != &rails[2].path);
	mutex_unlock(&state.lock);
	tbv_rail_put(paths[0]->rail);
	tbv_rail_put(paths[1]->rail);

	/* Bound: its own link first, then the host's others, as before. */
	setup();
	mutex_lock(&state.lock);
	assert(tbv_collect_native_data_paths_for_qp_locked(&qp, paths, 8) == 2 &&
	       paths[0] == &rails[1].path && paths[1] == &rails[0].path);
	mutex_unlock(&state.lock);
	tbv_rail_put(&rails[0]);
	tbv_rail_put(&rails[1]);
}


static void test_post_while_waiting(void)
{
	/*
	 * Finding 1. The QP waits (no other link to host B); a fresh send is
	 * last on its queue (can_unpost) and finds no path.
	 */
	setup();
	rails[0].ready = false;
	remove_link_b();
	assert(tbv_qp_post_waits(&qp));
	assert(!state.lock.held);
	/* With an ACK timer: stays posted for the timer, not -ENOTCONN. */
	assert(tbv_unpost_send_decide(true, true, true) == TBV_UNPOST_POSTED);
	assert(tbv_unpost_send_decide(false, true, true) == TBV_UNPOST_POSTED);
	/*
	 * Without one (no timeout means no resend): the post fails at once
	 * and is taken back, or fails as retries exhausted.
	 */
	assert(tbv_unpost_send_decide(true, true, false) == TBV_UNPOST_DONE);
	assert(tbv_unpost_send_decide(false, true, false) == TBV_UNPOST_FAIL);
	/* A READ: requeued for its requester timeout only with a timeout. */
	assert(tbv_read_requeue_decide(false, true, true));
	assert(!tbv_read_requeue_decide(false, true, false));

	/* In ERR, or closing, it no longer waits: decided as before. */
	qp.state = IB_QPS_ERR;
	assert(!tbv_qp_post_waits(&qp));
	qp.state = IB_QPS_RTS;
	qp.closing = true;
	assert(!tbv_qp_post_waits(&qp));
	qp.closing = false;

	/*
	 * A bound QP on a link that is up that finds no path: unchanged. The
	 * last send is taken back, an earlier one stays for its timer or
	 * fails; a READ sent again is requeued, a first one is not.
	 */
	setup();
	assert(!tbv_qp_post_waits(&qp));
	assert(tbv_unpost_send_decide(true, false, true) == TBV_UNPOST_DONE);
	assert(tbv_unpost_send_decide(true, false, false) == TBV_UNPOST_DONE);
	assert(tbv_unpost_send_decide(false, false, true) == TBV_UNPOST_POSTED);
	assert(tbv_unpost_send_decide(false, false, false) == TBV_UNPOST_FAIL);
	assert(!tbv_read_requeue_decide(false, false, true));
	assert(tbv_read_requeue_decide(true, false, false));
	assert(tbv_read_requeue_decide(true, false, true));

	/* Routed or DMA-BUF QPs never wait, so never keep a fresh post. */
	setup();
	qp.rail = NULL;
	qp.last_host_known = true;
	memset(qp.last_host, 0xb, 16);
	qp.route_dst = 0x12;
	assert(!tbv_qp_post_waits(&qp));
	qp.route_dst = 0;
	dmabuf = true;
	assert(!tbv_qp_post_waits(&qp));
	dmabuf = false;
	assert(tbv_qp_post_waits(&qp));
	qp.rail = &rails[1];
}

static void test_post_while_link_going(void)
{
	bool gsi_counted = true;

	/*
	 * Hardware T4: one link to host B (link A down) and link B's far end
	 * unbound. The device is kept at once; the QP stays bound to the rail
	 * going away until the removal parks it (about 10 ms later). A post
	 * in between finds no path and stays posted for the park and the
	 * timer (it failed with -ENOTCONN before).
	 */
	setup();
	rails[0].ready = false;
	rails[1].removing = true;
	assert(tbv_qp_post_waits(&qp));
	assert(!state.lock.held);
	mutex_lock(&state.lock);
	assert(!tbv_qp_waits_for_link_locked(&qp));
	assert(tbv_qp_link_going_locked(&qp));
	mutex_unlock(&state.lock);
	/* Kept: the device leaves the rail, the QP not yet. */
	assert(tbv_ibdev_keep_locked(&state, &devs[1], &rails[1], &gsi_counted));
	assert(qp.rail == &rails[1] && !devs[1].rail);
	mutex_lock(&state.lock);
	assert(tbv_qp_post_waits_locked(&qp));
	mutex_unlock(&state.lock);
	tbv_rail_release_binding(&rails[1], gsi_counted);
	/* With an ACK timer it stays posted; without one, as before. */
	assert(tbv_unpost_send_decide(true, tbv_qp_post_waits(&qp), true) ==
	       TBV_UNPOST_POSTED);
	assert(tbv_unpost_send_decide(true, tbv_qp_post_waits(&qp), false) ==
	       TBV_UNPOST_DONE);
	assert(tbv_read_requeue_decide(false, tbv_qp_post_waits(&qp), true));
	assert(!tbv_read_requeue_decide(false, tbv_qp_post_waits(&qp), false));
	/* Parked by the removal: it waits unbound, and a post still stays. */
	tbv_qp_release_foreign_rail(&qp, &rails[1]);
	assert(!qp.rail && tbv_qp_post_waits(&qp));
	/* In ERR or closing, nothing waits. */
	qp.state = IB_QPS_ERR;
	assert(!tbv_qp_post_waits(&qp));

	/* Link B resetting (not data-ready), no other rail to host B on it. */
	setup();
	rails[1].ready = false;
	assert(tbv_qp_post_waits(&qp));
	rails[1].ready = true;
	assert(!tbv_qp_post_waits(&qp));
	/*
	 * Another rail of link B's peer is up: not resetting. Its own rail
	 * removing still counts (the removal moves it to that rail).
	 */
	rails[2] = (struct tbv_rail){ .peer = &peers[1], .rail_id = 1,
				      .ready = true, .refcnt = { 1 },
				      .ibdev = &devs[1] };
	rails[2].path.rail = &rails[2];
	list_add_tail(&rails[2].node, &peers[1].rails);
	rails[1].ready = false;
	assert(!tbv_qp_post_waits(&qp));
	rails[1].ready = true;
	rails[1].removing = true;
	assert(tbv_qp_post_waits(&qp));

	/* Not for the QPs that never wait: GSI, routed, DMA-BUF, ERR, closing. */
	setup();
	rails[0].ready = false;
	rails[1].removing = true;
	assert(tbv_qp_post_waits(&qp));
	assert(!tbv_qp_post_waits(&gsi));
	qp.route_dst = 0x12;
	assert(!tbv_qp_post_waits(&qp));
	qp.route_dst = 0;
	dmabuf = true;
	assert(!tbv_qp_post_waits(&qp));
	dmabuf = false;
	qp.closing = true;
	assert(!tbv_qp_post_waits(&qp));
	qp.closing = false;
	qp.state = IB_QPS_ERR;
	assert(!tbv_qp_post_waits(&qp));
	qp.state = IB_QPS_RTS;
	assert(tbv_qp_post_waits(&qp));

	/*
	 * Review 4, finding 6, as narrowed by review 5, finding 6: while the
	 * rail is removing, nor on a link the removal neither moves nor
	 * parks a QP of: a peer whose host is not known yet, or a loop cable
	 * back to this host (never parked) with no other link to this host
	 * for the move. Its post is decided as on any bound QP.
	 */
	memset(peers[1].remote_host_id, 5, 16);
	assert(!tbv_qp_post_waits(&qp));
	mutex_lock(&state.lock);
	assert(!tbv_qp_link_going_locked(&qp));
	mutex_unlock(&state.lock);
	/*
	 * A loop cable back to this host with another link to this host up
	 * (link A, another loop cable): the removal moves the QP there
	 * (tbv_qp_sibling_rail_locked()), so the post is kept.
	 */
	memset(peers[0].remote_host_id, 5, 16);
	rails[0].ready = true;
	assert(tbv_qp_post_waits(&qp));
	mutex_lock(&state.lock);
	assert(tbv_qp_link_going_locked(&qp));
	mutex_unlock(&state.lock);
	/* Not when that link is the cable's own other end, which goes with it. */
	loop_other_end = &peers[0];
	assert(!tbv_qp_post_waits(&qp));
	loop_other_end = NULL;
	assert(tbv_qp_post_waits(&qp));
	/* Nor when it has no bindable rail. */
	rails[0].ready = false;
	assert(!tbv_qp_post_waits(&qp));
	memset(peers[0].remote_host_id, 0xb, 16);
	memset(peers[1].remote_host_id, 0xb, 16);
	assert(tbv_qp_post_waits(&qp));
	peers[1].remote_host_known = false;
	assert(!tbv_qp_post_waits(&qp));
	peers[1].remote_host_known = true;
	assert(tbv_qp_post_waits(&qp));
	/*
	 * During a reset (no bindable rail of the peer) the link stays, so a
	 * post is kept whatever host it leads to: this one, or none known.
	 */
	rails[1].removing = false;
	rails[1].ready = false;
	assert(tbv_qp_post_waits(&qp));
	memset(peers[1].remote_host_id, 5, 16);
	assert(tbv_qp_post_waits(&qp));
	memset(peers[1].remote_host_id, 0xb, 16);
	peers[1].remote_host_known = false;
	assert(tbv_qp_post_waits(&qp));
	peers[1].remote_host_known = true;
	rails[1].ready = true;
	assert(!tbv_qp_post_waits(&qp));
}

static void test_kept_mads(void)
{
	union ib_gid dgid;
	struct tbv_path *path;
	void *netdev;

	memset(dgid.raw, 0x42, sizeof(dgid.raw));

	/* Finding 2: GIDs stay; keep and adopt leave the netdev alone. */
	setup();
	netdev = devs[1].netdev;
	remove_link_b();
	assert(devs[1].netdev == netdev);

	/* The kept device's GSI QP has no rail: its MAD to host B takes link A. */
	assert(!gsi.rail);
	mutex_lock(&state.lock);
	path = tbv_select_gsi_path_locked(&gsi, &dgid, false);
	assert(path == &rails[0].path && rails[0].refcnt.refs == 3);
	mutex_unlock(&state.lock);
	tbv_rail_put(&rails[0]);

	/* Host B named by its GIDs: still link A. */
	{
		u8 gids[1][16];

		memcpy(gids[0], dgid.raw, 16);
		peers[0].host_info = peers[1].host_info = TBV_HOST_INFO_KNOWN;
		peers[0].remote_gids = peers[1].remote_gids = gids;
		peers[0].remote_gid_count = peers[1].remote_gid_count = 1;
		mutex_lock(&state.lock);
		path = tbv_select_gsi_path_locked(&gsi, &dgid, false);
		assert(path == &rails[0].path);
		mutex_unlock(&state.lock);
		tbv_rail_put(&rails[0]);
		/* A GID no host owns: no path, no crash. */
		memset(dgid.raw, 0x43, sizeof(dgid.raw));
		mutex_lock(&state.lock);
		assert(!tbv_select_gsi_path_locked(&gsi, &dgid, false));
		mutex_unlock(&state.lock);
		memset(dgid.raw, 0x42, sizeof(dgid.raw));
		peers[0].host_info = peers[1].host_info = TBV_HOST_INFO_UNKNOWN;
		peers[0].remote_gids = peers[1].remote_gids = NULL;
		peers[0].remote_gid_count = peers[1].remote_gid_count = 0;
	}

	/* No other link to host B: no path (the MAD fails, -ENOTCONN). */
	setup();
	rails[0].ready = false;
	remove_link_b();
	mutex_lock(&state.lock);
	assert(!tbv_select_gsi_path_locked(&gsi, &dgid, false));
	mutex_unlock(&state.lock);
	assert(rails[0].refcnt.refs == 1);

	/* A linked device's GSI QP: its own link, as before. */
	setup();
	mutex_lock(&state.lock);
	path = tbv_select_gsi_path_locked(&gsi, &dgid, false);
	assert(path == &rails[1].path);
	mutex_unlock(&state.lock);
	tbv_rail_put(&rails[1]);

	/* Adopted again: the same netdev, so every GID at its index. */
	setup();
	remove_link_b();
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[1], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	assert(devs[1].netdev == netdev);
}

/*
 * Which device's GSI QP takes a MAD for the GID @gid0 (all 16 bytes) that
 * came in on @rail (tbv_mad_ibdev_locked(), as tbv_path_get_gsi_qp() asks
 * it); no GID table holds 0x42 unless a test says so.
 */
static struct tbv_ibdev *mad_dev_for(struct tbv_rail *rail, u8 gid0)
{
	struct tbv_ibdev *dev;
	union ib_gid dgid;

	memset(dgid.raw, gid0, 16);
	mutex_lock(&state.lock);
	dev = tbv_mad_ibdev_locked(&state, rail, &dgid);
	mutex_unlock(&state.lock);
	assert(!gid_refs);
	return dev;
}

static struct tbv_ibdev *mad_dev(struct tbv_rail *rail)
{
	return mad_dev_for(rail, 0x42);
}

/* Device @d's GID table holds the GID @gid0 (all 16 bytes). */
static void hold_gid(int d, u8 gid0)
{
	int j;

	gid_devs[d] = &devs[d].base;
	for (j = 0; gid_tables[d][j]; j++)
		;
	gid_tables[d][j] = gid0;
}

/* As setup(), with device 0's GSI QP too, on its own rail. */
static struct tbv_qp gsi0;

static void setup_mads(void)
{
	setup();
	gsi0 = (struct tbv_qp){ .base = { .device = &devs[0].base, .qp_num = 1 },
				.owner = &state, .rail = &rails[0], .type = IB_QPT_GSI,
				.state = IB_QPS_RTS };
	refcount_inc(&rails[0].refcnt);
	devs[0].gsi_qp = &gsi0;
}

static void unlist(int d)
{
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_unlist_locked(&state, &devs[d]);
	mutex_unlock(&state.rail_register_lock);
	assert(!state.lock.held && !state.ibdev_netdev_lock.held);
}

/*
 * Device @d, unlisted, registers again: listed as the up edge lists a new
 * device after ib_register_device(), on its rail again.
 */
static void relist(int d)
{
	devs[d].dying = false;
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_list_locked(&state, &devs[d]);
	mutex_unlock(&state.rail_register_lock);
	assert(!state.lock.held && !state.ibdev_netdev_lock.held);
	assert(!ndev_refs);
	if (devs[d].rail)
		devs[d].rail->ibdev = &devs[d];
}

/*
 * From now, device @d joins or leaves state->mad_ibdevs only under
 * state->lock, and state->ibdevs only under ibdev_netdev_lock.
 */
static void watch(int d)
{
	watched[0].node = &devs[d].mad_node;
	watched[0].lock = &state.lock;
	watched[1].node = &devs[d].node;
	watched[1].lock = &state.ibdev_netdev_lock;
}

static void test_mad_device(void)
{
	/*
	 * Device 0 (link A) registered first, so rdma_cm binds addresses
	 * there: MADs from either link go to it, not to the device of the
	 * link they came on.
	 */
	setup_mads();
	assert(mad_dev(&rails[0]) == &devs[0]);
	assert(mad_dev(&rails[1]) == &devs[0]);

	/*
	 * The finding: device 0 kept without a link, link B up. Its GSI QP
	 * has no rail, and still takes the MADs that come on link B.
	 */
	setup_mads();
	rails[0].removing = true;
	{
		bool counted = true;

		assert(tbv_ibdev_keep_locked(&state, &devs[0], &rails[0], &counted));
		assert(!counted);
		tbv_rail_release_binding(&rails[0], counted);
	}
	assert(!devs[0].rail && !rails[0].ibdev && !gsi0.rail);
	assert(mad_dev(&rails[1]) == &devs[0]);
	/* Link A back on device 0: no change. */
	add_peer(2, 0, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[0], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	assert(mad_dev(&rails[1]) == &devs[0] && mad_dev(&rails[2]) == &devs[0]);

	/*
	 * Device 0 unregistered (NHI unbind, unload): unlisted before
	 * ib_unregister_device(), device 1 takes MADs from then, from
	 * either link; registered again, it is last and does not take over.
	 */
	setup_mads();
	watch(0);
	unlist(0);
	assert(devs[0].dying && !rails[0].ibdev);
	assert(mad_dev(&rails[1]) == &devs[1] && mad_dev(&rails[0]) == &devs[1]);
	relist(0);
	assert(!devs[0].dying && devs[0].netdev == &roce_ndev && !detaches);
	assert(state.ibdevs.prev == &devs[0].node &&
	       state.mad_ibdevs.prev == &devs[0].mad_node &&
	       state.mad_ibdevs.next == &devs[1].mad_node);
	assert(mad_dev(&rails[0]) == &devs[1]);
	/* The first gone: device 0, listed after it, takes them. */
	watch(1);
	unlist(1);
	assert(mad_dev(&rails[0]) == &devs[0] && mad_dev(&rails[1]) == &devs[0]);
	/* Both gone: no device, and the rail has none. */
	unlist(0);
	assert(!mad_dev(&rails[0]) && !mad_dev(&rails[1]));

	/*
	 * The netdev was unregistered or renamed while device 0 registered
	 * again, before it was listed (the notifier missed it): the listing
	 * detaches it, under ibdev_netdev_lock, so it takes no MADs.
	 */
	setup_mads();
	watch(0);
	unlist(0);
	roce_ndev_up = false;
	relist(0);
	assert(!devs[0].netdev && detaches == 1);
	assert(state.mad_ibdevs.prev == &devs[0].mad_node);
	unlist(1);
	assert(!mad_dev(&rails[1]) && mad_dev(&rails[0]) == &devs[0]);
	/* Still there: no detach. */
	setup_mads();
	unlist(1);
	relist(1);
	assert(devs[1].netdev == &roce_ndev && !detaches);

	/* Registration order decides, not the rail: device 1 first. */
	setup_mads();
	INIT_LIST_HEAD(&state.mad_ibdevs);
	list_add_tail(&devs[1].mad_node, &state.mad_ibdevs);
	list_add_tail(&devs[0].mad_node, &state.mad_ibdevs);
	assert(mad_dev(&rails[0]) == &devs[1] && mad_dev(&rails[1]) == &devs[1]);

	/* Device 0 has no GSI QP: device 1. */
	setup_mads();
	devs[0].gsi_qp = NULL;
	assert(mad_dev(&rails[0]) == &devs[1]);

	/*
	 * Device 0 left the RoCE netdev (unregistered or renamed): it has no
	 * GIDs, rdma_cm binds no address to it, device 1.
	 */
	setup_mads();
	devs[0].netdev = NULL;
	assert(mad_dev(&rails[0]) == &devs[1] && mad_dev(&rails[1]) == &devs[1]);
	/* Neither on it: each rail's own device, as before. */
	devs[1].netdev = NULL;
	assert(mad_dev(&rails[0]) == &devs[0] && mad_dev(&rails[1]) == &devs[1]);
	/* No roce_netdev named, so none has one: the first. */
	netdev_name = NULL;
	assert(mad_dev(&rails[1]) == &devs[0]);

	/*
	 * A software loopback rail: its own device, both ends on this
	 * host; and a loopback device takes no other rail's MADs.
	 */
	setup_mads();
	peers[1].xd = NULL;
	assert(mad_dev(&rails[1]) == &devs[1]);
	setup_mads();
	devs[0].xdomain = false;
	assert(mad_dev(&rails[1]) == &devs[1] && mad_dev(&rails[0]) == &devs[1]);

	/*
	 * Review finding 3: rdma_cm binds an address to the first device
	 * whose GID table holds it. Device 1 holds 0x42, device 0 does not
	 * (yet): MADs for 0x42 go to device 1 from either link, others to
	 * device 0 as before.
	 */
	setup_mads();
	hold_gid(1, 0x42);
	assert(mad_dev_for(&rails[0], 0x42) == &devs[1] &&
	       mad_dev_for(&rails[1], 0x42) == &devs[1]);
	assert(mad_dev_for(&rails[1], 0x43) == &devs[0]);
	/* Both hold it: the first registered. */
	hold_gid(0, 0x42);
	assert(mad_dev_for(&rails[1], 0x42) == &devs[0]);
	/* The first holder has no GSI QP, or is a loopback device: the next. */
	devs[0].gsi_qp = NULL;
	assert(mad_dev_for(&rails[0], 0x42) == &devs[1]);
	devs[0].gsi_qp = &gsi0;
	devs[0].xdomain = false;
	assert(mad_dev_for(&rails[0], 0x42) == &devs[1]);
	devs[0].xdomain = true;
	/* A holder with no GSI QP and nothing else: the fallback. */
	setup_mads();
	hold_gid(1, 0x42);
	devs[1].gsi_qp = NULL;
	assert(mad_dev_for(&rails[1], 0x42) == &devs[0]);
	/* The holder kept without a link: still it. */
	setup_mads();
	hold_gid(1, 0x42);
	remove_link_b();
	assert(!devs[1].rail && mad_dev_for(&rails[0], 0x42) == &devs[1]);
	/* The holder off the netdev: the GID table decides. */
	setup_mads();
	hold_gid(1, 0x42);
	devs[1].netdev = NULL;
	assert(mad_dev_for(&rails[0], 0x42) == &devs[1]);
	/* Unlisted, it takes none: the first device again. */
	unlist(1);
	assert(mad_dev_for(&rails[0], 0x42) == &devs[0]);
	/* A loopback rail's MADs stay on its device, GID or not. */
	setup_mads();
	hold_gid(0, 0x42);
	peers[1].xd = NULL;
	assert(mad_dev_for(&rails[1], 0x42) == &devs[1]);
}

static void test_port_events(void)
{
	/* Finding 3. Keep, then adopt, each reporting in turn. */
	setup();
	tbv_ibdev_report_port(&devs[1]);
	assert(nport_events == 0);	/* registered ACTIVE: nothing to say */
	remove_link_b();
	tbv_ibdev_report_port(&devs[1]);
	assert(nport_events == 1 && port_events[0] == IB_EVENT_PORT_ERR);
	assert(!devs[1].port_reported_active);
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[1], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	tbv_ibdev_report_port(&devs[1]);
	assert(nport_events == 2 && port_events[1] == IB_EVENT_PORT_ACTIVE);
	assert(!devs[1].port_event_lock.held && !state.lock.held);

	/*
	 * The race: the adopt reports first, then the keep's report arrives
	 * late. Both read the current rail: nothing is sent, and the device
	 * is last reported ACTIVE, as it is.
	 */
	setup();
	remove_link_b();
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[1], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	tbv_ibdev_report_port(&devs[1]);	/* the adopt's */
	tbv_ibdev_report_port(&devs[1]);	/* the keep's, late */
	assert(nport_events == 0 && devs[1].port_reported_active);

	/* The keep reports ERR, the adopt's report is late: ACTIVE last. */
	setup();
	remove_link_b();
	tbv_ibdev_report_port(&devs[1]);
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[1], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	tbv_ibdev_report_port(&devs[1]);
	tbv_ibdev_report_port(&devs[1]);
	assert(nport_events == 2 && port_events[0] == IB_EVENT_PORT_ERR &&
	       port_events[1] == IB_EVENT_PORT_ACTIVE);
	/* A device kept again: ERR again. */
	rails[2].removing = true;
	{
		bool gsi_counted = false;

		assert(tbv_ibdev_keep_locked(&state, &devs[1], &rails[2],
					     &gsi_counted));
		tbv_rail_release_binding(&rails[2], gsi_counted);
	}
	tbv_ibdev_report_port(&devs[1]);
	assert(nport_events == 3 && port_events[2] == IB_EVENT_PORT_ERR);
	/* The other device never sent one. */
	tbv_ibdev_report_port(&devs[0]);
	assert(nport_events == 3);
}

static void test_shutdown(void)
{
	/* Finding 4. Device 1 kept (link A up), device 0 linked. */
	setup();
	remove_link_b();
	mutex_lock(&state.rail_register_lock);
	assert(tbv_ibdev_reboot_locked(&state));
	assert(!state.register_enabled);
	/* Nothing is kept from now on, linked devices included. */
	assert(!tbv_ibdev_keeps_locked(&state, &devs[0]));
	/* The kept device goes now; the linked one with its link. */
	assert(tbv_ibdev_next_kept_locked(&state, NULL) == &devs[1]);
	assert(!devs[0].nhi_gone && !devs[1].nhi_gone);
	/* Twice (another notifier pass): no change, nothing to report. */
	assert(!tbv_ibdev_reboot_locked(&state));
	mutex_unlock(&state.rail_register_lock);

	/* No device kept: nothing to unregister at reboot. */
	setup();
	mutex_lock(&state.rail_register_lock);
	assert(tbv_ibdev_reboot_locked(&state));
	assert(!tbv_ibdev_next_kept_locked(&state, NULL));
	mutex_unlock(&state.rail_register_lock);

	/* An NHI unbind: only that NHI's devices, all marked, kept ones go. */
	setup();
	remove_link_b();
	mutex_lock(&state.rail_register_lock);
	assert(!tbv_ibdev_next_kept_locked(&state, &nhi[0]));
	assert(devs[0].nhi_gone && !devs[1].nhi_gone);
	assert(!tbv_ibdev_keeps_locked(&state, &devs[0]));
	assert(tbv_ibdev_next_kept_locked(&state, &nhi[1]) == &devs[1]);
	assert(devs[1].nhi_gone);
	/* The unbind does not stop keeping on other NHIs. */
	assert(state.register_enabled);
	mutex_unlock(&state.rail_register_lock);
}

/* A QP created on device @d, as tbv_create_qp() decides its rail. */
static struct tbv_qp nq;

static int create_qp_on(int d, bool gsi)
{
	struct tbv_rail *rail;
	bool counted = false;
	int ret = 0;

	nq = (struct tbv_qp){ .base = { .device = &devs[d].base, .qp_num = 0x200 + d },
			      .owner = &state, .type = gsi ? IB_QPT_GSI : IB_QPT_RC,
			      .state = IB_QPS_INIT };
	mutex_lock(&state.lock);
	rail = tbv_select_qp_rail_locked(&devs[d], gsi, &counted);
	if (!rail && !tbv_qp_creates_unbound_locked(&devs[d], gsi))
		ret = -ENOTCONN;
	mutex_unlock(&state.lock);
	if (ret) {
		assert(!rail && !counted);
		return ret;
	}
	nq.rail = rail;
	nq.rail_binding_counted = counted;
	return 0;
}

/*
 * INIT->RTR of @q to the GID @gid0 (all 16 bytes), with or without a GRH,
 * as tbv_modify_qp() binds it: by destination, then refused when that
 * gives an unbound QP no rail, then the binding and state.
 */
static int rtr(struct tbv_qp *q, u8 gid0, bool grh)
{
	struct tbv_ibdev *dev = tbv_to_ibdev(q->base.device);
	struct tbv_rail *rail = NULL;
	struct rdma_ah_attr ah;
	bool counted = false;
	u16 dst = 0, via = 0;
	u32 bw = 0;
	int ret = 0;

	assert(q->state == IB_QPS_INIT);
	memset(&ah, 0, sizeof(ah));
	memset(ah.grh.dgid.raw, gid0, 16);
	mutex_lock(&state.lock);
	if (grh)
		ret = tbv_qp_select_dest_rail_locked(q, dev, &ah, false, &rail,
						     &counted, &dst, &via, &bw);
	if (ret) {
		/* modify_qp returns: nothing bound, nothing to drop. */
		assert(!rail && !counted);
		mutex_unlock(&state.lock);
		return ret;
	}
	if (tbv_qp_rtr_needs_dest(q, rail)) {
		assert(!rail);
		mutex_unlock(&state.lock);
		return -ENOTCONN;
	}
	q->route_dst = dst;
	if (rail) {
		/* Never bound before here, so no old binding to drop. */
		assert(!q->rail);
		q->rail = rail;
		q->rail_binding_counted = counted;
	}
	q->state = IB_QPS_RTR;
	mutex_unlock(&state.lock);
	return 0;
}

static void test_create_on_kept(void)
{
	struct tbv_path *paths[TBV_NATIVE_MAX_DATA_PATHS];

	/* Device 1 kept (link B gone), link A up on device 0. */
	setup();
	remove_link_b();
	mutex_lock(&state.lock);
	assert(tbv_qp_creates_unbound_locked(&devs[1], false));
	/*
	 * Never its GSI QP, a linked device's QP (it binds as before), with
	 * DMA-BUF verbs, on a device being unregistered or a loopback one.
	 */
	assert(!tbv_qp_creates_unbound_locked(&devs[1], true));
	assert(!tbv_qp_creates_unbound_locked(&devs[0], false));
	dmabuf = true;
	assert(!tbv_qp_creates_unbound_locked(&devs[1], false));
	dmabuf = false;
	devs[1].dying = true;
	assert(!tbv_qp_creates_unbound_locked(&devs[1], false));
	devs[1].dying = false;
	devs[1].xdomain = false;
	assert(!tbv_qp_creates_unbound_locked(&devs[1], false));
	devs[1].xdomain = true;
	mutex_unlock(&state.lock);

	/* Created: unbound, nothing counted, no host to wait for. */
	assert(create_qp_on(1, false) == 0);
	assert(!nq.rail && !nq.rail_binding_counted && !nq.last_host_known);
	assert(rails[0].refcnt.refs == 2 &&	/* the moved qp's */
	       atomic_read(&rails[0].native_qp_bind_count) == 1);
	mutex_lock(&state.lock);
	assert(!tbv_qp_waits_for_link_locked(&nq));
	assert(!tbv_collect_qp_paths_locked(&nq, NULL, U32_MAX, true));
	assert(!tbv_collect_native_data_paths_for_qp_locked(&nq, paths, 8));
	assert(!tbv_select_native_data_path_for_qp_locked(&nq));
	assert(!tbv_select_native_control_path_for_qp_locked(&nq, NULL));
	mutex_unlock(&state.lock);
	/* The unpark work leaves it alone: it binds at RTR only. */
	tbv_qp_rebind_waiting(&nq);
	assert(!nq.rail && timeouts_now == 1);
	assert(!state.lock.held && !nq.post_lock.held);

	/* GSI and DMA-BUF QPs on a kept device: -ENOTCONN, as before. */
	assert(create_qp_on(1, true) == -ENOTCONN);
	dmabuf = true;
	assert(create_qp_on(1, false) == -ENOTCONN);
	dmabuf = false;

	/* A linked device: bound at create, as before. */
	setup();
	assert(create_qp_on(1, false) == 0 && nq.rail == &rails[1] &&
	       nq.rail_binding_counted);
}

static void test_bind_at_rtr(void)
{
	struct tbv_path *path;
	int refs;

	/* RTR to host B: device 0's link A, counted, direct. */
	setup();
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0x42, true) == 0);
	assert(nq.rail == &rails[0] && nq.rail_binding_counted &&
	       !nq.route_dst && nq.state == IB_QPS_RTR);
	assert(rails[0].refcnt.refs == 3 &&
	       atomic_read(&rails[0].native_qp_bind_count) == 2);
	/* Its frames and ACKs take link A. */
	mutex_lock(&state.lock);
	path = tbv_select_native_data_path_for_qp_locked(&nq);
	assert(path == &rails[0].path);
	tbv_rail_put(&rails[0]);
	path = tbv_select_native_control_path_for_qp_locked(&nq, NULL);
	assert(path == &rails[0].path);
	tbv_rail_put(&rails[0]);
	mutex_unlock(&state.lock);
	/*
	 * Link A goes too, device 1 still kept, no other link to host B: a
	 * QP of device 1 on device 0's link, it waits as on a foreign rail.
	 */
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&nq, &rails[0]);
	assert(!nq.rail && !nq.rail_binding_counted && nq.state == IB_QPS_RTR);
	assert(nq.last_host_known && nq.last_host[0] == 0xb && !errors);
	mutex_lock(&state.lock);
	assert(tbv_qp_waits_for_link_locked(&nq));
	mutex_unlock(&state.lock);
	assert(atomic_read(&rails[0].native_qp_bind_count) == 1);

	/*
	 * Device 1 takes link B again: the QP stays on link A (not moved
	 * back) and keeps running; when link A goes it moves to link B.
	 */
	setup();
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0x42, true) == 0 && nq.rail == &rails[0]);
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[1], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	assert(nq.rail == &rails[0] && nq.state == IB_QPS_RTR);
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&nq, &rails[0]);
	assert(nq.rail == &rails[2] && nq.rail_binding_counted &&
	       nq.state == IB_QPS_RTR && !errors);
	assert(atomic_read(&rails[2].native_qp_bind_count) == 1);

	/* No link to host B at RTR: fails as today, unbound, in INIT. */
	setup();
	rails[0].ready = false;
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	refs = rails[0].refcnt.refs;
	assert(rtr(&nq, 0x42, true) == -ENETUNREACH);
	assert(!nq.rail && nq.state == IB_QPS_INIT && !nq.route_dst);
	assert(rails[0].refcnt.refs == refs &&
	       !atomic_read(&rails[0].native_qp_bind_count));
	/* Link A back: it binds at the next RTR. */
	rails[0].ready = true;
	assert(rtr(&nq, 0x42, true) == 0 && nq.rail == &rails[0]);

	/* A GID no host owns: -EHOSTUNREACH, unbound. */
	setup();
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	{
		u8 gids[1][16];

		memset(gids[0], 0x42, 16);
		peers[0].host_info = peers[1].host_info = TBV_HOST_INFO_KNOWN;
		peers[0].remote_gids = peers[1].remote_gids = gids;
		peers[0].remote_gid_count = peers[1].remote_gid_count = 1;
		assert(rtr(&nq, 0x43, true) == -EHOSTUNREACH && !nq.rail);
		/* Named by its GID: link A. */
		assert(rtr(&nq, 0x42, true) == 0 && nq.rail == &rails[0]);
		peers[0].remote_gids = peers[1].remote_gids = NULL;
	}

	/* No GRH: no destination to bind to, refused, never RTS unbound. */
	setup();
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0x42, false) == -ENOTCONN);
	assert(!nq.rail && nq.state == IB_QPS_INIT);
	/* A bound QP, or one waiting for its last host: as before. */
	mutex_lock(&state.lock);
	assert(!tbv_qp_rtr_needs_dest(&qp, false));
	nq.last_host_known = true;
	memset(nq.last_host, 0xb, 16);
	assert(!tbv_qp_rtr_needs_dest(&nq, false));
	nq.last_host_known = false;
	assert(tbv_qp_rtr_needs_dest(&nq, false));
	assert(!tbv_qp_rtr_needs_dest(&nq, true));
	mutex_unlock(&state.lock);
}

/*
 * Review finding 1: device 1 is the first registered device (rdma_cm's
 * and the MAD device) and still has its rail, but cannot bind a QP to its
 * own link: the rail is going away (removing) or no rail of its link is
 * ready. New connections must still be made there.
 */
static struct tbv_rail rail1b;

static void test_create_on_resetting(void)
{
	/* No rail of link B ready: created unbound, nothing counted. */
	setup();
	rails[1].ready = false;
	mutex_lock(&state.lock);
	assert(!tbv_ibdev_link_bindable_locked(&devs[1]));
	assert(tbv_ibdev_link_bindable_locked(&devs[0]));
	assert(tbv_qp_creates_unbound_locked(&devs[1], false));
	assert(!tbv_qp_creates_unbound_locked(&devs[0], false));
	/* Never its GSI QP, with DMA-BUF verbs, or on a dying device. */
	assert(!tbv_qp_creates_unbound_locked(&devs[1], true));
	dmabuf = true;
	assert(!tbv_qp_creates_unbound_locked(&devs[1], false));
	dmabuf = false;
	devs[1].dying = true;
	assert(!tbv_qp_creates_unbound_locked(&devs[1], false));
	devs[1].dying = false;
	mutex_unlock(&state.lock);
	assert(create_qp_on(1, false) == 0);
	assert(!nq.rail && !nq.rail_binding_counted && !nq.last_host_known);
	assert(!atomic_read(&rails[0].native_qp_bind_count) &&
	       atomic_read(&rails[1].native_qp_bind_count) == 1);	/* qp's */
	/* Nothing waits for it: the unpark work leaves it alone. */
	tbv_qp_rebind_waiting(&nq);
	assert(!nq.rail && !timeouts_now);
	/* RTR to host B: link A, the one link to it that is ready. */
	assert(rtr(&nq, 0x42, true) == 0);
	assert(nq.rail == &rails[0] && nq.rail_binding_counted &&
	       !nq.route_dst && nq.state == IB_QPS_RTR);
	/*
	 * Link B ready again: the QP stays on link A; when link A goes it
	 * moves to link B, its own device's, and keeps running.
	 */
	rails[1].ready = true;
	assert(nq.rail == &rails[0]);
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&nq, &rails[0]);
	assert(nq.rail == &rails[1] && nq.rail_binding_counted &&
	       nq.state == IB_QPS_RTR && !errors);
	assert(!atomic_read(&rails[0].native_qp_bind_count) &&
	       atomic_read(&rails[1].native_qp_bind_count) == 2);

	/*
	 * Link B's rail going away, link A up: created unbound. The removal
	 * finishes (device 1 kept, its bound QP moved to link A): the
	 * unbound QP is not touched. Link B comes back on a new rail, which
	 * device 1 takes: at RTR the QP binds there, its own device's link
	 * (on the same NHI) first.
	 */
	setup();
	rails[1].removing = true;
	assert(create_qp_on(1, false) == 0 && !nq.rail);
	remove_link_b();
	assert(qp.rail == &rails[0] && !devs[1].rail);
	assert(!nq.rail && !nq.rail_binding_counted && !nq.last_host_known &&
	       nq.state == IB_QPS_INIT);
	add_peer(2, 1, 0xb);
	mutex_lock(&state.rail_register_lock);
	tbv_ibdev_adopt_locked(&state, &devs[1], &rails[2]);
	mutex_unlock(&state.rail_register_lock);
	assert(!nq.rail);
	assert(rtr(&nq, 0x42, true) == 0);
	assert(nq.rail == &rails[2] && nq.rail_binding_counted);

	/*
	 * Link B's rail going away, bound at RTR before the removal ends:
	 * link A. Link A goes while link B's rail is still going away: the
	 * QP keeps its binding until the next pass of the removal, which
	 * finds device 1 kept, and then waits for a link to host B.
	 */
	setup();
	rails[1].removing = true;
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0x42, true) == 0 && nq.rail == &rails[0]);
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&nq, &rails[0]);
	assert(nq.rail == &rails[0] && nq.rail_binding_counted && !errors);
	remove_link_b();
	tbv_qp_release_foreign_rail(&nq, &rails[0]);
	assert(!nq.rail && nq.last_host_known && nq.last_host[0] == 0xb &&
	       nq.state == IB_QPS_RTR && !errors);
	mutex_lock(&state.lock);
	assert(tbv_qp_waits_for_link_locked(&nq));
	mutex_unlock(&state.lock);

	/*
	 * Link B's rail going away while another rail of link B is ready:
	 * the device takes no QP on its own link (tbv_select_qp_rail_locked()
	 * returns none for a removing rail), so the QP is created unbound
	 * and binds at RTR, to the ready rail of link B or to link A.
	 */
	setup();
	rail1b = (struct tbv_rail){ .peer = &peers[1], .rail_id = 1,
				    .ready = true, .refcnt = { 1 },
				    .ibdev = &devs[1] };
	rail1b.path.rail = &rail1b;
	list_add_tail(&rail1b.node, &peers[1].rails);
	rails[1].removing = true;
	mutex_lock(&state.lock);
	assert(!tbv_ibdev_link_bindable_locked(&devs[1]));
	mutex_unlock(&state.lock);
	assert(create_qp_on(1, false) == 0 && !nq.rail);
	assert(rtr(&nq, 0x42, true) == 0 &&
	       (nq.rail == &rail1b || nq.rail == &rails[0]));
	/* The other rail ready and its own not going away: bound at create. */
	setup();
	rail1b = (struct tbv_rail){ .peer = &peers[1], .rail_id = 1,
				    .ready = true, .refcnt = { 1 },
				    .ibdev = &devs[1] };
	rail1b.path.rail = &rail1b;
	list_add_tail(&rail1b.node, &peers[1].rails);
	rails[1].ready = false;
	mutex_lock(&state.lock);
	assert(tbv_ibdev_link_bindable_locked(&devs[1]));
	assert(!tbv_qp_creates_unbound_locked(&devs[1], false));
	mutex_unlock(&state.lock);
	assert(create_qp_on(1, false) == 0 && nq.rail == &rail1b);
	assert(!state.lock.held && !nq.post_lock.held);
}

static void test_routed_at_rtr(void)
{
	/* Host C, no link of this host: routed through host B, link A. */
	setup();
	route_node_c = 0x12;
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0xc, true) == 0);
	assert(nq.route_dst == 0x12 && nq.rail == &rails[0] &&
	       nq.rail_binding_counted);
	/* Routed: it never waits for a link, and never moves to a sibling. */
	rails[0].removing = true;
	tbv_qp_release_foreign_rail(&nq, &rails[0]);
	assert(!nq.rail && nq.state == IB_QPS_ERR && errors == 1);

	/*
	 * The routed filters apply: link A carries no routes now, so not
	 * there; another link to host B that does (more loaded) is taken.
	 */
	setup();
	route_node_c = 0x12;
	remove_link_b();
	rails[0].no_routes = true;
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0xc, true) == -ENETUNREACH);
	assert(!nq.rail && !nq.route_dst && nq.state == IB_QPS_INIT);
	add_peer(2, 0, 0xb);
	rails[2].ibdev = &devs[0];
	rails[2].native_qp_bind_count.counter = 3;
	assert(rtr(&nq, 0xc, true) == 0);
	assert(nq.route_dst == 0x12 && nq.rail == &rails[2] &&
	       nq.rail_binding_counted &&
	       atomic_read(&rails[2].native_qp_bind_count) == 4);

	/*
	 * A route to host C, but no link to its relay (link A down too):
	 * fails as a QP with no link does, unbound.
	 */
	setup();
	route_node_c = 0x12;
	rails[0].ready = false;
	remove_link_b();
	assert(create_qp_on(1, false) == 0);
	assert(rtr(&nq, 0xc, true) == -ENETUNREACH);
	assert(!nq.rail && !nq.route_dst && nq.state == IB_QPS_INIT);
}

/*
 * Review finding 2: three hosts, this one, host B on link A (device 0's,
 * the MAD device) and host D on link B (device 1's); neither lists its
 * GIDs in HOST_INFO.
 */
static void setup_three_hosts(void)
{
	setup_mads();
	memset(peers[1].remote_host_id, 0xd, 16);
}

/* A MAD from the GID @gid0 (all 16 bytes) on @rail, as tbv_rx_handle_mad() notes it. */
static void mad_from(u8 gid0, struct tbv_rail *rail, bool routed)
{
	struct tbv_native_data_header hdr = { .routed = routed };
	union ib_gid gid;

	memset(gid.raw, gid0, 16);
	tbv_rx_note_mad_src(&state, &rail->path, &hdr, &gid);
	assert(!state.lock.held);
}

/* The rail device 0's GSI QP sends a MAD for the GID @gid0 on, or NULL. */
static struct tbv_rail *gsi0_rail_to(u8 gid0)
{
	struct tbv_path *path;
	union ib_gid gid;

	memset(gid.raw, gid0, 16);
	mutex_lock(&state.lock);
	path = tbv_select_gsi_path_locked(&gsi0, &gid, false);
	mutex_unlock(&state.lock);
	if (!path)
		return NULL;
	tbv_rail_put(path->rail);
	return path->rail;
}

static int mad_srcs_used(void)
{
	int i, n = 0;

	for (i = 0; i < TBV_MAD_SRCS; i++)
		n += state.mad_srcs[i].used;
	return n;
}

static void test_mad_srcs(void)
{
	union ib_gid gid;
	u8 host[16];
	u8 old[16];
	int i;

	/*
	 * A REQ from host D's GID 0x77 comes in on link B and goes to device
	 * 0: its reply went to host B, behind device 0's own link. Noted on
	 * receive, it goes back to host D.
	 */
	setup_three_hosts();
	assert(gsi0_rail_to(0x77) == &rails[0]);
	mad_from(0x77, &rails[1], false);
	assert(mad_srcs_used() == 1);
	assert(gsi0_rail_to(0x77) == &rails[1]);
	/* Another GID falls back as before. */
	assert(gsi0_rail_to(0x78) == &rails[0]);
	/* A host that lists the GID in HOST_INFO wins over the note. */
	{
		u8 gids[1][16];

		memset(gids[0], 0x77, 16);
		peers[0].host_info = TBV_HOST_INFO_KNOWN;
		peers[0].remote_gids = gids;
		peers[0].remote_gid_count = 1;
		assert(gsi0_rail_to(0x77) == &rails[0]);
		peers[0].host_info = TBV_HOST_INFO_UNKNOWN;
		peers[0].remote_gids = NULL;
		peers[0].remote_gid_count = 0;
	}

	/*
	 * Device 0 kept without a link: with two candidate hosts and no
	 * home, its reply found no host and was dropped, and a QP created
	 * on it failed at RTR. Noted, both go to host D.
	 */
	setup_three_hosts();
	rails[0].removing = true;
	{
		bool counted = true;

		assert(tbv_ibdev_keep_locked(&state, &devs[0], &rails[0], &counted));
		tbv_rail_release_binding(&rails[0], counted);
	}
	assert(!gsi0.rail && !gsi0_rail_to(0x77));
	assert(create_qp_on(0, false) == 0 && !nq.rail);
	assert(rtr(&nq, 0x77, true) == -EHOSTUNREACH && !nq.rail);
	mad_from(0x77, &rails[1], false);
	assert(gsi0_rail_to(0x77) == &rails[1]);
	assert(rtr(&nq, 0x77, true) == 0 && nq.rail == &rails[1] &&
	       nq.rail_binding_counted);

	/*
	 * Not noted: a frame relayed from a third host, a loop cable back
	 * to this host, a software loopback rail, a host not known yet.
	 */
	setup_three_hosts();
	mad_from(0x77, &rails[1], true);
	assert(!mad_srcs_used());
	memset(peers[1].remote_host_id, 5, 16);
	mad_from(0x77, &rails[1], false);
	assert(!mad_srcs_used());
	memset(peers[1].remote_host_id, 0xd, 16);
	peers[1].xd = NULL;
	mad_from(0x77, &rails[1], false);
	assert(!mad_srcs_used());
	peers[1].xd = &xd[1];
	peers[1].remote_host_known = false;
	mad_from(0x77, &rails[1], false);
	assert(!mad_srcs_used());
	peers[1].remote_host_known = true;
	mad_from(0x77, &rails[1], false);
	assert(mad_srcs_used() == 1);

	/*
	 * Age: used until TBV_MAD_SRC_MAX_AGE_MS after the last MAD from the
	 * GID, then dropped; across a jiffies wrap too.
	 */
	setup_three_hosts();
	jiffies = 5000;
	mad_from(0x77, &rails[1], false);
	jiffies += msecs_to_jiffies(TBV_MAD_SRC_MAX_AGE_MS) - 1;
	assert(gsi0_rail_to(0x77) == &rails[1]);
	mad_from(0x77, &rails[1], false);
	jiffies += msecs_to_jiffies(TBV_MAD_SRC_MAX_AGE_MS) - 1;
	assert(gsi0_rail_to(0x77) == &rails[1]);
	jiffies += 1;
	assert(gsi0_rail_to(0x77) == &rails[0] && !mad_srcs_used());
	jiffies = (unsigned long)-10;
	mad_from(0x77, &rails[1], false);
	jiffies += 20;
	assert(gsi0_rail_to(0x77) == &rails[1]);
	jiffies = 1000;

	/* One entry per GID: the link of its latest MAD. */
	setup_three_hosts();
	mad_from(0x77, &rails[1], false);
	mad_from(0x77, &rails[0], false);
	assert(mad_srcs_used() == 1);
	memset(gid.raw, 0x77, 16);
	mutex_lock(&state.lock);
	assert(tbv_mad_src_host_locked(&state, &gid, host) && host[0] == 0xb);
	mutex_unlock(&state.lock);

	/*
	 * At most TBV_MAD_SRCS: a new GID takes the place of the one heard
	 * from longest ago (0x81, as 0x80 was heard from again).
	 */
	setup_three_hosts();
	for (i = 0; i < TBV_MAD_SRCS; i++) {
		jiffies++;
		mad_from(0x80 + i, &rails[1], false);
	}
	assert(mad_srcs_used() == TBV_MAD_SRCS);
	jiffies++;
	mad_from(0x80, &rails[1], false);
	assert(mad_srcs_used() == TBV_MAD_SRCS);
	jiffies++;
	mad_from(0x80 + TBV_MAD_SRCS, &rails[1], false);
	assert(mad_srcs_used() == TBV_MAD_SRCS);
	mutex_lock(&state.lock);
	for (i = 0; i <= TBV_MAD_SRCS; i++) {
		memset(gid.raw, 0x80 + i, 16);
		assert(tbv_mad_src_host_locked(&state, &gid, host) == (i != 1));
	}
	mutex_unlock(&state.lock);
	jiffies = 1000;

	/*
	 * A host's entries go once no link leads to it (its last link's
	 * peer is put), not before; other hosts' stay.
	 */
	setup_three_hosts();
	mad_from(0x77, &rails[1], false);
	mad_from(0x42, &rails[0], false);
	mutex_lock(&state.lock);
	tbv_ibdev_forget_host_locked(&state, peers[1].remote_host_id);
	assert(mad_srcs_used() == 2);
	list_del_init(&peers[1].node);
	tbv_ibdev_forget_host_locked(&state, peers[1].remote_host_id);
	assert(mad_srcs_used() == 1);
	memset(gid.raw, 0x42, 16);
	assert(tbv_mad_src_host_locked(&state, &gid, host) && host[0] == 0xb);
	mutex_unlock(&state.lock);

	/* Host D restarts under a new ID on link B: its old ID's entries go. */
	setup_three_hosts();
	mad_from(0x77, &rails[1], false);
	memset(peers[1].remote_host_id, 0xe, 16);
	memset(old, 0xd, 16);
	mutex_lock(&state.lock);
	tbv_ibdev_forget_host_locked(&state, old);
	mutex_unlock(&state.lock);
	assert(!mad_srcs_used());
}

int main(void)
{
	test_keep();
	test_qp_moves();
	test_qp_waits();
	test_qp_fails();
	test_qp_today();
	test_adopt();
	test_unbound_paths();
	test_post_while_waiting();
	test_post_while_link_going();
	test_kept_mads();
	test_mad_device();
	test_port_events();
	test_mad_srcs();
	test_shutdown();
	test_create_on_kept();
	test_bind_at_rtr();
	test_create_on_resetting();
	test_routed_at_rtr();
	puts("device keep: PASS (a device whose link goes away is kept while its NHI is; its QPs move to another link to their host, or wait unbound and bind to a link that comes back; routed, DMA-BUF, ERR and loop QPs fail; a link back on the NHI and lane takes the kept device; an unbound QP's frames take its host's links; a post on a waiting QP, or on one whose link is resetting, or is going away to another known host or to this host with another link to it, stays for its ACK timer, or fails at once without one; a kept device keeps its netdev and sends its MADs over another link; every MAD received on a link goes to the first registered device with a GSI QP whose GID table holds its destination GID, else the first with a GSI QP on the RoCE netdev, kept or not, the next once it is unlisted, a loopback rail's to its own; a reply to a GID no host lists goes to the host the last MAD from it came from, for a bounded time, until no link leads there; the last port event matches the device's rail in either order; a reboot stops keeping and takes the kept devices; a QP created on a device with no bindable link of its own, kept or with its link resetting or going away, is unbound, binds at RTR by destination to any device's link, direct or routed, fails at RTR with no link or no GRH, and then moves or waits as a QP on another device's link)");
	return 0;
}
'''
run_c('device-keep', shim.replace('@MAD_SRC_DECL@', mad_src_decl) + lost_enum + '\n' +
      unpost_enum + '\n' + mad_src_age + '\n' + body + test)

# --- Run: our services on an NHI that goes away (service.c) ----------------
#
# Review 4: a probe on, and the NHI release's walk over, services left on a
# removed XDomain. On v7.3 an NHI unbind leaves its XDomains registered with
# their domain freed: the freed struct tb may still read as the old NHI's,
# so these tests give a removed XDomain a domain that looks live and check
# that only its flags decide.

svc_body = funcs(service_c, (
    'tbv_service_xd_nhi', 'tbv_service_native_domain_allowed',
    'tbv_service_probe_check', 'tbv_service_on_nhi',
    'tbv_service_release_one', 'tbv_service_release_nhi',
    # Review 4, finding 5: the NHI unbinding marks.
    'tbv_nhi_mark_unbinding', 'tbv_nhi_clear_unbinding',
    'tbv_nhi_is_unbinding', 'tbv_nhi_note_event',
    # Review 5, finding 5: only NHIs are marked.
    'tbv_pci_dev_is_nhi',
)) + '\n\n' + funcs(peer_c, (
    # Review 4, finding 3: a rail's removal while its NHI unbinds.
    'tbv_peer_nhi_teardown_pending', 'tbv_peer_remove_hands_off',
)) + '\n\n' + funcs(native_control_c, (
    # Review 5, finding 2: native work stops before it waits on tb->lock.
    'tbv_native_control_tunnel_check_locked',
))
rail_remove_wait = re.search(r'^#define TBV_RAIL_REMOVE_WAIT_MS\s+\d+$', peer_c, re.M).group(0)
nhi_unbinding_max = re.search(r'^#define TBV_NHI_UNBINDING_MAX \d+$', tbv_h, re.M).group(0)
svc_decls = '\n'.join((
    re.search(r'^struct tbv_service_nhi_match \{[\s\S]*?^\};', service_c, re.M).group(0),
    re.search(r'^#define TBV_NHI_DRIVER_NAME\t"[^"\n]*"$', service_c, re.M).group(0),
))

svc_shim = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
#define SHIM static __attribute__((unused))
#define READ_ONCE(x) (x)
#define BIT(n) (1UL << (n))
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t,m)))
SHIM void tbv_smoke_log(const char *fmt, ...) { (void)fmt; }
#define pr_warn(...) tbv_smoke_log(__VA_ARGS__)
#define pr_warn_ratelimited(...) tbv_smoke_log(__VA_ARGS__)
#define dev_info(d, ...) ((void)(d), tbv_smoke_log(__VA_ARGS__))
/* A warning fails the run. */
#define WARN_ON_ONCE(c) assert(!(c))
#define lockdep_assert_held(l) assert((l)->held)
/* A lock taken twice, or dropped unheld, fails the run. */
struct mutex { int held; };
SHIM void mutex_lock(struct mutex *m) { assert(!m->held); m->held = 1; }
SHIM void mutex_unlock(struct mutex *m) { assert(m->held); m->held = 0; }
typedef struct { int held; } spinlock_t;
SHIM void spin_lock(spinlock_t *l) { assert(!l->held); l->held = 1; }
SHIM void spin_unlock(spinlock_t *l) { assert(l->held); l->held = 0; }
enum bus_notifier_event {
	BUS_NOTIFY_ADD_DEVICE,
	BUS_NOTIFY_DEL_DEVICE,
	BUS_NOTIFY_REMOVED_DEVICE,
	BUS_NOTIFY_BIND_DRIVER,
	BUS_NOTIFY_BOUND_DRIVER,
	BUS_NOTIFY_UNBIND_DRIVER,
	BUS_NOTIFY_UNBOUND_DRIVER,
	BUS_NOTIFY_DRIVER_NOT_BOUND,
};
@NHI_UNBINDING_MAX@
@RAIL_REMOVE_WAIT@
struct list_head { struct list_head *next, *prev; };
SHIM void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
SHIM void list_add_tail(struct list_head *n, struct list_head *h)
{ n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n; }
SHIM void list_del_init(struct list_head *n)
{ n->prev->next = n->next; n->next->prev = n->prev; INIT_LIST_HEAD(n); }
#define list_for_each_entry(pos, h, m) \
	for (pos = container_of((h)->next, typeof(*pos), m); \
	     &pos->m != (h); \
	     pos = container_of(pos->m.next, typeof(*pos), m))
/* The Thunderbolt bus (tb_bus_type, not exported to modules). */
struct bus_type { int unused; };
static struct bus_type tb_bus;
struct device_driver { bool registered; const struct bus_type *bus; const char *name; };
/*
 * service: a tb_service (else another device on the bus, an XDomain).
 * locked: its device lock is held; locks: how often it was taken.
 * probing: a probe under way, which holds the device lock until it
 * returns: bound (probe_binds, it passed its checks before the mark) or
 * unwound (it saw the mark; unwound set once its rail is removed).
 */
struct device {
	struct device_driver *driver;
	bool service;
	bool locked;
	int locks;
	bool probing, probe_binds, unwound;
};
SHIM const char *dev_name(const struct device *d) { (void)d; return "nhi"; }
struct tb_nhi { struct device *dev; };
struct tb { struct tb_nhi *nhi; int index; };
struct tb_xdomain { struct tb *tb; bool is_unplugged; bool removing; };
struct tb_service { struct device dev; struct tb_xdomain *parent; };
SHIM struct tb_service *tb_to_service(struct device *d)
{ return d->service ? container_of(d, struct tb_service, dev) : NULL; }
SHIM struct tb_xdomain *tb_service_parent(struct tb_service *s) { return s->parent; }
struct tb_service_driver { struct device_driver driver; };
static struct tb_service_driver tbv_service_driver;
/* Another driver's (thunderbolt_net's, bound by a sysfs bind). */
static struct device_driver other_driver;
/* The NHIs' driver (nhi_driver in the thunderbolt core). */
static struct device_driver nhi_driver = { .name = "thunderbolt" };
SHIM void device_lock(struct device *d)
{
	assert(!d->locked);
	if (d->probing) {
		/* The probe under way returns first. */
		d->probing = false;
		if (d->probe_binds)
			d->driver = &tbv_service_driver.driver;
		else
			d->unwound = true;
	}
	d->locked = true;
	d->locks++;
}
SHIM void device_unlock(struct device *d) { assert(d->locked); d->locked = false; }
struct tbv_state {
	struct mutex lock;
	u32 native_domain_mask;
	bool services_registered;
	struct mutex service_release_lock;
	spinlock_t nhi_unbinding_lock;
	struct device *nhi_unbinding[TBV_NHI_UNBINDING_MAX];
	struct list_head deferred_rails;
};
struct tbv_rail {
	struct device *nhi;
	struct list_head deferred_node;
	bool native_work_stop, removing, resetting, native_negotiated;
};
static struct tbv_state state;
/*
 * The devices on the tb bus: an XDomain, then the services. A walk while
 * our driver is not registered fails the run.
 */
static struct tb_service svcs[4];
static struct device xd_dev;
static struct device *bus_devs[5];
static int nbus, walks, released[8], nreleased;
SHIM int bus_for_each_dev(const struct bus_type *bus, struct device *start,
			  void *data, int (*fn)(struct device *, void *))
{
	int ret = 0;
	int i;

	assert(bus == &tb_bus && !start);
	assert(tbv_service_driver.driver.registered);
	/* Never beside the driver's registration or unregistration. */
	assert(state.service_release_lock.held);
	walks++;
	for (i = 0; i < nbus && !ret; i++)
		ret = fn(bus_devs[i], data);
	return ret;
}
/* Unbinds @d's driver; it takes the device lock itself. */
SHIM void device_release_driver(struct device *d)
{
	assert(!d->locked && d->service);
	assert(d->driver == &tbv_service_driver.driver);
	assert(state.service_release_lock.held);
	assert(nreleased < 8);
	d->driver = NULL;
	released[nreleased++] = (int)(tb_to_service(d) - svcs);
}
'''

svc_test = r'''
/*
 * Two NHIs; XDomains 0 and 1 on NHI 0's domain (index 0), 2 and 3 on NHI
 * 1's (index 1); one service of ours bound on each.
 */
static struct device nhi[2];
static struct tb_nhi tb_nhis[2] = { { &nhi[0] }, { &nhi[1] } };
static struct tb tbs[2] = { { &tb_nhis[0], 0 }, { &tb_nhis[1], 1 } };
static struct tb_xdomain xds[4];

static void setup(void)
{
	int i;

	nhi[0] = nhi[1] = (struct device){ .driver = &nhi_driver };
	for (i = 0; i < 4; i++) {
		xds[i] = (struct tb_xdomain){ .tb = &tbs[i / 2] };
		svcs[i] = (struct tb_service){
			.dev = { .driver = &tbv_service_driver.driver,
				 .service = true },
			.parent = &xds[i] };
	}
	xd_dev = (struct device){ 0 };
	bus_devs[0] = &xd_dev;
	for (i = 0; i < 4; i++)
		bus_devs[i + 1] = &svcs[i].dev;
	nbus = 5;
	walks = 0;
	nreleased = 0;
	tbv_service_driver.driver.registered = true;
	tbv_service_driver.driver.bus = &tb_bus;
	state = (struct tbv_state){ .native_domain_mask = ~0u,
				    .services_registered = true };
	INIT_LIST_HEAD(&state.deferred_rails);
}

static void test_probe_check(void)
{
	struct device *found;

	/* Live XDomains: bound, with their NHI. */
	setup();
	assert(!tbv_service_probe_check(&state, &xds[0], &found) && found == &nhi[0]);
	assert(!tbv_service_probe_check(&state, &xds[3], &found) && found == &nhi[1]);
	/*
	 * Removed: an NHI unbind on v7.3 left it registered, its domain
	 * freed (here still reading as NHI 0's). A modprobe or sysfs bind
	 * after it is refused, with no NHI.
	 */
	xds[0].removing = true;
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV && !found);
	xds[0].removing = false;
	/* Unplugged (a cable pull whose unregister has not run yet): the same. */
	xds[0].is_unplugged = true;
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV && !found);
	xds[0].is_unplugged = false;
	assert(!tbv_service_probe_check(&state, &xds[0], &found) && found == &nhi[0]);
	/* native_domain_mask still applies to live XDomains. */
	state.native_domain_mask = BIT(1);
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV);
	assert(!tbv_service_probe_check(&state, &xds[2], &found) && found == &nhi[1]);
	/* An allowed domain does not let a removed XDomain through. */
	xds[2].removing = true;
	assert(tbv_service_probe_check(&state, &xds[2], &found) == -ENODEV && !found);

	/*
	 * Review 5, finding 4: an NHI whose driver is gone (an unbind our
	 * notifier never saw, so never marked) takes no service, even on an
	 * XDomain still unflagged; the other NHI's still bind.
	 */
	setup();
	nhi[0].driver = NULL;
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV);
	assert(!tbv_service_probe_check(&state, &xds[2], &found) && found == &nhi[1]);
	/*
	 * The usual case once the NHI has unbound: its XDomain is removed,
	 * and only the flags are read (the NHI is not even reported).
	 */
	xds[0].removing = true;
	found = &nhi[1];
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV && !found);
	xds[0].removing = false;
	nhi[0].driver = &nhi_driver;
	assert(!tbv_service_probe_check(&state, &xds[0], &found) && found == &nhi[0]);
}

static void test_release_nhi(void)
{
	int i;

	/*
	 * NHI 0 unbinds: its two services go, NHI 1's stay, untouched (their
	 * device locks never taken); one walk over the bus, no lock left.
	 */
	setup();
	tbv_service_release_nhi(&state, &nhi[0]);
	assert(!state.service_release_lock.held);
	assert(nreleased == 2 && released[0] == 0 && released[1] == 1);
	assert(svcs[2].dev.driver && svcs[3].dev.driver);
	assert(walks == 1);
	assert(svcs[0].dev.locks == 1 && svcs[1].dev.locks == 1);
	assert(!svcs[2].dev.locks && !svcs[3].dev.locks && !xd_dev.locks);
	for (i = 0; i < 4; i++)
		assert(!svcs[i].dev.locked);

	/*
	 * Review 5, finding 1: a probe under way on NHI 0 is not on our
	 * driver's list yet. One passed its checks before the mark and binds:
	 * the release waits for it under its device lock and unbinds it. One
	 * saw the mark and unwinds: its unwind is done (the rail removed, the
	 * rings stopped) before the release returns, so before the NHI's
	 * remove().
	 */
	setup();
	svcs[0].dev.driver = NULL;
	svcs[0].dev.probing = true;
	svcs[1].dev.driver = NULL;
	svcs[1].dev.probing = true;
	svcs[1].dev.probe_binds = true;
	tbv_service_release_nhi(&state, &nhi[0]);
	assert(svcs[0].dev.unwound && !svcs[0].dev.probing && !svcs[0].dev.driver);
	assert(!svcs[1].dev.probing && !svcs[1].dev.driver);
	assert(nreleased == 1 && released[0] == 1);
	/* Unbound, or bound to another driver: waited for, left alone. */
	setup();
	svcs[0].dev.driver = NULL;
	svcs[1].dev.driver = &other_driver;
	tbv_service_release_nhi(&state, &nhi[0]);
	assert(!nreleased && svcs[1].dev.driver == &other_driver);
	assert(svcs[0].dev.locks == 1 && svcs[1].dev.locks == 1);
	/* A probe under way on the other NHI is not waited for. */
	setup();
	svcs[2].dev.driver = NULL;
	svcs[2].dev.probing = true;
	tbv_service_release_nhi(&state, &nhi[0]);
	assert(svcs[2].dev.probing && !svcs[2].dev.locks && nreleased == 2);

	/*
	 * A service still bound on a removed or unplugged XDomain whose
	 * freed domain reads as NHI 0's: skipped, nothing read past its flags.
	 */
	setup();
	xds[2].tb = &tbs[0];
	xds[2].removing = true;
	xds[3].tb = &tbs[0];
	xds[3].is_unplugged = true;
	tbv_service_release_nhi(&state, &nhi[0]);
	assert(nreleased == 2 && released[0] == 0 && released[1] == 1);
	assert(svcs[2].dev.driver && svcs[3].dev.driver);
	assert(!svcs[2].dev.locks && !svcs[3].dev.locks);
	/* Nor taken for any other NHI. */
	nreleased = 0;
	tbv_service_release_nhi(&state, &nhi[1]);
	assert(!nreleased);

	/*
	 * Our driver unregistered (unload, under the lock): no walk at all,
	 * and the lock is dropped.
	 */
	setup();
	state.services_registered = false;
	tbv_service_driver.driver.registered = false;
	tbv_service_release_nhi(&state, &nhi[0]);
	assert(!walks && !nreleased && !state.service_release_lock.held);
	/* No device. */
	setup();
	tbv_service_release_nhi(&state, NULL);
	assert(!walks && !nreleased);
}

static void test_unbinding_mark(void)
{
	static struct device others[TBV_NHI_UNBINDING_MAX];
	struct device *found;
	unsigned int i;

	/* NHI 0's driver begins to unbind: marked before anything goes. */
	setup();
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[0]));
	assert(!state.nhi_unbinding_lock.held);
	assert(tbv_nhi_is_unbinding(&state, &nhi[0]));
	assert(!tbv_nhi_is_unbinding(&state, &nhi[1]));
	assert(!tbv_nhi_is_unbinding(&state, NULL));
	assert(!state.nhi_unbinding_lock.held);
	/*
	 * A probe on it (after the release, before its remove() takes the
	 * XDomains down) is refused; on the other NHI it binds.
	 */
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV);
	assert(!tbv_service_probe_check(&state, &xds[2], &found) && found == &nhi[1]);
	/* Other events change nothing and release nothing. */
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_BOUND_DRIVER, &nhi[0]));
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_ADD_DEVICE, &nhi[0]));
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_DRIVER_NOT_BOUND, &nhi[0]));
	assert(tbv_nhi_is_unbinding(&state, &nhi[0]));
	/* Unbound: cleared, and a probe (on a rebind's XDomains) binds. */
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_UNBOUND_DRIVER, &nhi[0]));
	assert(!tbv_nhi_is_unbinding(&state, &nhi[0]));
	assert(!tbv_service_probe_check(&state, &xds[0], &found) && found == &nhi[0]);

	/* PCI removal: DEL_DEVICE, then UNBIND_DRIVER; REMOVED_DEVICE clears. */
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_DEL_DEVICE, &nhi[1]));
	assert(tbv_nhi_is_unbinding(&state, &nhi[1]));
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[1]));
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_REMOVED_DEVICE, &nhi[1]));
	assert(!tbv_nhi_is_unbinding(&state, &nhi[1]));
	/* A driver binding the device again clears it too. */
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[1]));
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_BIND_DRIVER, &nhi[1]));
	assert(!tbv_nhi_is_unbinding(&state, &nhi[1]));
	assert(!state.nhi_unbinding_lock.held);

	/*
	 * One slot per device (DEL_DEVICE and UNBIND_DRIVER of NHI 0 take
	 * one). All taken: NHI 1 goes unmarked, but its services and devices
	 * are still released. A slot cleared is taken again.
	 */
	setup();
	for (i = 0; i < TBV_NHI_UNBINDING_MAX; i++)
		others[i] = (struct device){ .driver = &nhi_driver };
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_DEL_DEVICE, &nhi[0]));
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[0]));
	for (i = 0; i + 1 < TBV_NHI_UNBINDING_MAX; i++)
		assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &others[i]));
	for (i = 0; i + 1 < TBV_NHI_UNBINDING_MAX; i++)
		assert(tbv_nhi_is_unbinding(&state, &others[i]));
	assert(tbv_nhi_is_unbinding(&state, &nhi[0]));
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[1]));
	assert(!tbv_nhi_is_unbinding(&state, &nhi[1]));
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_UNBOUND_DRIVER, &others[0]));
	assert(!tbv_nhi_is_unbinding(&state, &others[0]));
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[1]));
	assert(tbv_nhi_is_unbinding(&state, &nhi[1]));
	assert(tbv_nhi_is_unbinding(&state, &others[1]) && tbv_nhi_is_unbinding(&state, &nhi[0]));
	assert(!state.nhi_unbinding_lock.held);
}

/*
 * Review 5, finding 5: only an NHI (bound to the thunderbolt core's PCI
 * driver) is marked and released. Other PCI devices' unbinds take no
 * slot, so any number of them leave room for an NHI's mark.
 */
static void test_unbinding_nhis_only(void)
{
	static struct device_driver xhci = { .name = "xhci_hcd" };
	static struct device_driver nameless;
	static struct device pci[TBV_NHI_UNBINDING_MAX + 1];
	struct device *found;
	unsigned int i;

	setup();
	for (i = 0; i < TBV_NHI_UNBINDING_MAX + 1; i++)
		pci[i] = (struct device){ .driver = &xhci };
	for (i = 0; i < TBV_NHI_UNBINDING_MAX + 1; i++) {
		assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &pci[i]));
		assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_DEL_DEVICE, &pci[i]));
		assert(!tbv_nhi_is_unbinding(&state, &pci[i]));
	}
	/* No driver (removed after an unbind), or one without a name. */
	pci[0].driver = NULL;
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_DEL_DEVICE, &pci[0]));
	pci[0].driver = &nameless;
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &pci[0]));
	assert(!tbv_nhi_is_unbinding(&state, &pci[0]));
	/* Every slot is still free for NHIs. */
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[0]));
	assert(tbv_nhi_is_unbinding(&state, &nhi[0]));
	assert(tbv_service_probe_check(&state, &xds[0], &found) == -ENODEV);
	for (i = 0; i < TBV_NHI_UNBINDING_MAX; i++)
		if (!state.nhi_unbinding[i])
			break;
	assert(i < TBV_NHI_UNBINDING_MAX);
	assert(!state.nhi_unbinding_lock.held);
	/* Their clear events change nothing. */
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_UNBOUND_DRIVER, &pci[1]));
	assert(tbv_nhi_is_unbinding(&state, &nhi[0]));
}

static void test_rail_removal(void)
{
	struct tbv_rail r0 = { .nhi = &nhi[0] };
	struct tbv_rail r1 = { .nhi = &nhi[1] };
	struct tbv_rail loop = { .nhi = NULL };

	/*
	 * No unbind: a removal whose references stay waits
	 * TBV_RAIL_REMOVE_WAIT_MS, then hands the rest to teardown_work (a
	 * cable pull must not wedge the domain).
	 */
	setup();
	assert(!tbv_peer_remove_hands_off(&state, &r0, 0));
	assert(!tbv_peer_remove_hands_off(&state, &r0, TBV_RAIL_REMOVE_WAIT_MS - 1));
	assert(tbv_peer_remove_hands_off(&state, &r0, TBV_RAIL_REMOVE_WAIT_MS));
	/*
	 * NHI 0's driver unbinding: its rails' removals never hand off (the
	 * work would free the rings and tunnel after the NHI is gone); the
	 * other NHI's and a rail without an NHI do, as before.
	 */
	assert(tbv_nhi_note_event(&state, BUS_NOTIFY_UNBIND_DRIVER, &nhi[0]));
	assert(!tbv_peer_remove_hands_off(&state, &r0, TBV_RAIL_REMOVE_WAIT_MS));
	assert(!tbv_peer_remove_hands_off(&state, &r0, 3600u * 1000));
	assert(tbv_peer_remove_hands_off(&state, &r1, TBV_RAIL_REMOVE_WAIT_MS));
	assert(!tbv_peer_remove_hands_off(&state, &r1, TBV_RAIL_REMOVE_WAIT_MS - 1));
	assert(tbv_peer_remove_hands_off(&state, &loop, TBV_RAIL_REMOVE_WAIT_MS));
	/* Unbound: as before. */
	assert(!tbv_nhi_note_event(&state, BUS_NOTIFY_UNBOUND_DRIVER, &nhi[0]));
	assert(tbv_peer_remove_hands_off(&state, &r0, TBV_RAIL_REMOVE_WAIT_MS));
	assert(!state.nhi_unbinding_lock.held);

	/*
	 * Removals handed off before the unbind: the unbind of their NHI
	 * waits for each until its path is destroyed (it leaves the list).
	 */
	setup();
	assert(!tbv_peer_nhi_teardown_pending(&state, &nhi[0]));
	list_add_tail(&r1.deferred_node, &state.deferred_rails);
	assert(!tbv_peer_nhi_teardown_pending(&state, &nhi[0]));
	assert(tbv_peer_nhi_teardown_pending(&state, &nhi[1]));
	list_add_tail(&r0.deferred_node, &state.deferred_rails);
	assert(tbv_peer_nhi_teardown_pending(&state, &nhi[0]));
	list_del_init(&r1.deferred_node);
	assert(!tbv_peer_nhi_teardown_pending(&state, &nhi[1]));
	assert(tbv_peer_nhi_teardown_pending(&state, &nhi[0]));
	list_del_init(&r0.deferred_node);
	assert(!tbv_peer_nhi_teardown_pending(&state, &nhi[0]));
	assert(!state.lock.held);
}

/*
 * Review 5, finding 2: native work asks right before it enables a tunnel
 * (tb_xdomain_enable_paths() takes tb->lock), so a removal that cancels
 * it is not left waiting on tb->lock: a stop or a removal ends it, with
 * no retry; a reset or no negotiation retries as before.
 */
static void test_tunnel_check(void)
{
	struct tbv_rail r = { .native_negotiated = true };

	setup();
	mutex_lock(&state.lock);
	assert(!tbv_native_control_tunnel_check_locked(&state, &r));
	r.native_work_stop = true;
	assert(tbv_native_control_tunnel_check_locked(&state, &r) == -ESHUTDOWN);
	r.native_work_stop = false;
	r.removing = true;
	assert(tbv_native_control_tunnel_check_locked(&state, &r) == -ESHUTDOWN);
	/* A stop wins over a reset: no retry. */
	r.resetting = true;
	assert(tbv_native_control_tunnel_check_locked(&state, &r) == -ESHUTDOWN);
	r.removing = false;
	assert(tbv_native_control_tunnel_check_locked(&state, &r) == -EAGAIN);
	r.resetting = false;
	r.native_negotiated = false;
	assert(tbv_native_control_tunnel_check_locked(&state, &r) == -EAGAIN);
	r.native_work_stop = true;
	assert(tbv_native_control_tunnel_check_locked(&state, &r) == -ESHUTDOWN);
	mutex_unlock(&state.lock);
}

int main(void)
{
	test_probe_check();
	test_release_nhi();
	test_unbinding_mark();
	test_unbinding_nhis_only();
	test_rail_removal();
	test_tunnel_check();
	puts("device keep services: PASS (a probe on an unplugged or removed XDomain is refused before its domain is read, and on an NHI whose driver is unbinding until it has unbound, gone, or bound again, or whose driver is gone; only NHIs' unbinds are marked and released, so no other PCI device takes a slot; the NHI release unbinds only our services on that NHI's live XDomains, waits for a probe under way on one (unbinding it if it bound, after its unwind if it saw the mark), leaves other drivers' alone, and walks nothing once our driver is unregistered; a rail's removal never hands off to teardown_work while its NHI unbinds, and the unbind waits for removals of its rails handed off before; native work enables no tunnel once its rail is stopped or removing, and retries none)");
	return 0;
}
'''
run_c('device-keep-service', svc_shim.replace('@NHI_UNBINDING_MAX@', nhi_unbinding_max)
      .replace('@RAIL_REMOVE_WAIT@', rail_remove_wait) +
      svc_decls + '\n' + svc_body + svc_test)
