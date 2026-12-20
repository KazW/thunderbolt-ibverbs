// SPDX-License-Identifier: GPL-2.0

#define pr_fmt(fmt) "thunderbolt_ibverbs: " fmt

#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/thunderbolt.h>
#include <linux/uuid.h>

#include "tbv.h"
#include "verbs_control.h"

const uuid_t tbv_native_service_uuid =
	UUID_INIT(0x7c2c8f1e, 0x5b4d, 0x4a01, 0x9f, 0x3a,
		  0x2b, 0x8e, 0x6d, 0x4c, 0x1a, 0x07);

static struct tbv_state *tbv_service_state;

static const char * const tbv_native_protocol_keys[TBV_NATIVE_MAX_LANES] = {
	TBV_NATIVE_PROTOCOL_KEY,
	"tbverb1",
	"tbverb2",
	"tbverb3",
};

struct tbv_service_binding {
	struct tbv_peer *peer;
	struct tbv_rail *rail;
};

static const char *tbv_native_protocol_key(u32 lane)
{
	if (lane >= ARRAY_SIZE(tbv_native_protocol_keys))
		return NULL;

	return tbv_native_protocol_keys[lane];
}

static struct tb_property_dir *
tbv_service_create_dir_common(const uuid_t *uuid, u32 prtcid, u32 prtcvers,
			      u32 prtcrevs, u32 prtcstns)
{
	struct tb_property_dir *dir;
	int ret;

	dir = tb_property_create_dir(uuid);
	if (!dir)
		return ERR_PTR(-ENOMEM);

	ret = tb_property_add_immediate(dir, "prtcid", prtcid);
	ret = ret ?: tb_property_add_immediate(dir, "prtcvers", prtcvers);
	ret = ret ?: tb_property_add_immediate(dir, "prtcrevs", prtcrevs);
	ret = ret ?: tb_property_add_immediate(dir, "prtcstns", prtcstns);
	if (ret) {
		tb_property_free_dir(dir);
		return ERR_PTR(ret);
	}

	return dir;
}

static u32 tbv_service_native_lane(const struct tb_service_id *id)
{
	return (u32)id->driver_data;
}

/*
 * The NHI of @xd's domain, or NULL once @xd is unplugged or being removed
 * (tb_xdomain_remove() sets removing). Read nothing else of a removed
 * XDomain: on v7.3 the NHI's removal leaves its XDomains and their
 * services registered after the domain (xd->tb) is freed and the NHI's
 * BAR unmapped, so a probe on such a service (a modprobe or sysfs bind
 * after the NHI unbound) or a walk over our bound services would read
 * freed memory through xd->tb and allocate rings on an NHI that is gone.
 * The flags themselves live in the XDomain, which its device keeps.
 */
static struct device *tbv_service_xd_nhi(const struct tb_xdomain *xd)
{
	if (!xd || READ_ONCE(xd->is_unplugged) || READ_ONCE(xd->removing))
		return NULL;
	if (!xd->tb || !xd->tb->nhi)
		return NULL;
	return xd->tb->nhi->dev;
}

/* @xd is live (tbv_service_xd_nhi() found its NHI). */
static bool tbv_service_native_domain_allowed(const struct tbv_state *state,
					      const struct tb_xdomain *xd)
{
	int index = xd->tb->index;

	if (index < 0 || index >= 32)
		return state->native_domain_mask == ~0u;
	return state->native_domain_mask & BIT(index);
}

static u32 tbv_config_native_lane_count(const struct tbv_state *state)
{
	if (state->cfg.lanes_auto)
		return min_t(u32, 2, TBV_NATIVE_MAX_LANES);

	return state->cfg.lanes_max;
}

static u32 tbv_service_path_id(const struct tb_service *svc,
			       const struct tb_service_id *id)
{
	u32 lane;

	lane = tbv_service_native_lane(id);
	if (!lane)
		return svc->prtcid;

	return (svc->prtcid << 8) | lane;
}

/*
 * Marks @dev's driver as unbinding (state->nhi_unbinding), once: a PCI
 * removal sends BUS_NOTIFY_DEL_DEVICE, then UNBIND_DRIVER. Returns whether
 * @dev is marked; not when every slot is taken (that many unbinds at
 * once).
 */
static bool tbv_nhi_mark_unbinding(struct tbv_state *state,
				   struct device *dev)
{
	unsigned int slot = TBV_NHI_UNBINDING_MAX;
	bool marked = false;
	unsigned int i;

	spin_lock(&state->nhi_unbinding_lock);
	for (i = 0; i < TBV_NHI_UNBINDING_MAX; i++) {
		if (state->nhi_unbinding[i] == dev) {
			marked = true;
			break;
		}
		if (!state->nhi_unbinding[i] && slot == TBV_NHI_UNBINDING_MAX)
			slot = i;
	}
	if (!marked && slot < TBV_NHI_UNBINDING_MAX) {
		state->nhi_unbinding[slot] = dev;
		marked = true;
	}
	spin_unlock(&state->nhi_unbinding_lock);
	return marked;
}

static void tbv_nhi_clear_unbinding(struct tbv_state *state,
				    const struct device *dev)
{
	unsigned int i;

	spin_lock(&state->nhi_unbinding_lock);
	for (i = 0; i < TBV_NHI_UNBINDING_MAX; i++)
		if (state->nhi_unbinding[i] == dev)
			state->nhi_unbinding[i] = NULL;
	spin_unlock(&state->nhi_unbinding_lock);
}

/* Whether the driver of NHI @nhi is unbinding (tbv_nhi_mark_unbinding()). */
bool tbv_nhi_is_unbinding(struct tbv_state *state, const struct device *nhi)
{
	bool found = false;
	unsigned int i;

	if (!nhi)
		return false;
	spin_lock(&state->nhi_unbinding_lock);
	for (i = 0; i < TBV_NHI_UNBINDING_MAX && !found; i++)
		found = state->nhi_unbinding[i] == nhi;
	spin_unlock(&state->nhi_unbinding_lock);
	return found;
}

/*
 * Whether a probe may bind a service on @xd, before anything of it but its
 * flags is read: not once @xd is unplugged or being removed (its domain
 * may be freed, tbv_service_xd_nhi()), nor while its NHI's driver is
 * unbinding (between the release of our services on it and its remove(),
 * tbv_nhi_is_unbinding()), nor once the NHI has no driver, and only on an
 * allowed domain. Returns 0 with the XDomain's NHI in @nhi, else -ENODEV.
 *
 * The NHI's driver is read for an unbind our notifier did not see: one
 * whose BUS_NOTIFY_UNBIND_DRIVER came before the notifier registered (a
 * modprobe during an NHI unbind), so nothing marked it. The driver core
 * clears it (under the NHI's device lock) only after the NHI's remove(),
 * whose tb_stop() has flagged the XDomains removing by then on every
 * kernel we know; this catches an XDomain left unflagged. What it cannot
 * catch: a probe from such a modprobe between that UNBIND_DRIVER and the
 * NHI's remove() flagging the XDomain, while the driver is still set.
 * That service stays bound past the remove(), as before the notifier.
 * The NHI's struct device outlives its driver (it goes with the PCI
 * device), and is reached only through a live XDomain.
 */
static int tbv_service_probe_check(struct tbv_state *state,
				   const struct tb_xdomain *xd,
				   struct device **nhi)
{
	*nhi = tbv_service_xd_nhi(xd);
	if (!*nhi)
		return -ENODEV;
	if (tbv_nhi_is_unbinding(state, *nhi))
		return -ENODEV;
	if (!READ_ONCE((*nhi)->driver))
		return -ENODEV;
	if (!tbv_service_native_domain_allowed(state, xd))
		return -ENODEV;
	return 0;
}

static int tbv_service_probe(struct tb_service *svc,
			     const struct tb_service_id *id)
{
	struct tb_xdomain *xd = tb_service_parent(svc);
	struct tbv_service_binding *binding;
	struct tbv_rail_key key;
	struct tbv_peer *peer;
	struct tbv_rail *rail;
	struct device *nhi;
	u32 native_lane = tbv_service_native_lane(id);
	u32 path_id;
	int ret;

	if (!tbv_service_state)
		return -ENODEV;

	if (!tbv_service_state->native_data)
		return -ENODEV;

	if (native_lane >= tbv_config_native_lane_count(tbv_service_state))
		return -ENODEV;

	ret = tbv_service_probe_check(tbv_service_state, xd, &nhi);
	if (ret) {
		dev_dbg(&svc->dev, "not bound: its XDomain or NHI is going away, or its domain is not allowed\n");
		return ret;
	}

	binding = kzalloc(sizeof(*binding), GFP_KERNEL);
	if (!binding)
		return -ENOMEM;

	peer = tbv_peer_get_or_create(tbv_service_state, xd);
	if (IS_ERR(peer)) {
		ret = PTR_ERR(peer);
		goto err_free_binding;
	}

	path_id = tbv_service_path_id(svc, id);
	tbv_rail_key_init(&key, xd->route, xd->link, xd->depth, path_id);
	rail = tbv_peer_add_rail(peer, &key, native_lane);
	if (IS_ERR(rail)) {
		ret = PTR_ERR(rail);
		goto err_put_peer;
	}

	rail->nhi = nhi;
	rail->link_speed = xd->link_speed;
	rail->link_width = xd->link_width;

	if (tbv_service_state->allocate_rings) {
		if (tbv_service_state->start_rings &&
		    tbv_service_state->negotiate_native &&
		    !tbv_dmabuf_verbs_enabled() &&
		    tbv_rail_native_e2e_defer_rings(rail)) {
			ret = tbv_path_prepare_deferred_rings(&rail->path, xd,
							      -1);
			if (ret)
				goto err_remove_rail;

			pr_debug("deferred ring allocation service id=%d native_lane=%u out_hop=%d\n",
				 svc->id, native_lane,
				 rail->path.local_transmit_path);
			tbv_native_control_queue_rail(tbv_service_state, rail);
		} else {
			ret = tbv_path_alloc_rings(&rail->path, xd, -1);
			if (ret)
				goto err_remove_rail;

			if (!rail->path.tx_ring || !rail->path.rx_ring) {
				ret = -EIO;
				goto err_remove_rail;
			}

			pr_debug("allocated rings service id=%d native_lane=%u tx_hop=%d rx_hop=%d out_hop=%d\n",
				 svc->id, native_lane,
				 rail->path.tx_ring->hop,
				 rail->path.rx_ring->hop,
				 rail->path.local_transmit_path);

			if (tbv_service_state->start_rings) {
				ret = tbv_path_start_rings(&rail->path);
				if (ret)
					goto err_remove_rail;

				pr_debug("started rings service id=%d native_lane=%u tx_hop=%d rx_hop=%d\n",
					 svc->id, native_lane,
					 rail->path.tx_ring->hop,
					 rail->path.rx_ring->hop);

				if (tbv_service_state->negotiate_native)
					tbv_native_control_queue_rail(
						tbv_service_state, rail);
			}
		}
	}

	/*
	 * The NHI's driver began to unbind while this probe ran: unwind here,
	 * under the service's device lock, which the release waits for
	 * (tbv_service_release_one()); the NHI stays mapped until the unwind
	 * is done. A mark set after this check finds the service bound once
	 * the release has its device lock, and unbinds it.
	 */
	if (tbv_nhi_is_unbinding(tbv_service_state, nhi)) {
		dev_info(&svc->dev, "its NHI %s is going away; not binding\n",
			 dev_name(nhi));
		ret = -ENODEV;
		goto err_remove_rail;
	}

	binding->peer = peer;
	binding->rail = rail;
	tb_service_set_drvdata(svc, binding);
	pr_info("bound native service id=%d key=%s native_lane=%u route=0x%llx link_speed=%uGb/s width=0x%x rail=0x%x path_id=%u\n",
		svc->id, svc->key, native_lane,
		xd->route, xd->link_speed, xd->link_width,
		tbv_rail_key_hash(&key), path_id);
	return 0;

err_remove_rail:
	tbv_peer_remove_rail(rail);
err_put_peer:
	tbv_peer_put(tbv_service_state, peer);
err_free_binding:
	kfree(binding);
	return ret;
}

static void tbv_service_remove(struct tb_service *svc)
{
	struct tbv_service_binding *binding = tb_service_get_drvdata(svc);

	if (tbv_service_state && binding) {
		tbv_peer_remove_rail(binding->rail);
		tbv_peer_put(tbv_service_state, binding->peer);
	}
	tb_service_set_drvdata(svc, NULL);
	kfree(binding);
}

/*
 * Reboot/poweroff hook, as thunderbolt_net has. Without it the rings stay
 * allocated through device_shutdown() and the NHI's own shutdown warns about
 * every one of them. Stops new TX and the control ring, stops the data rings
 * (tbv_path_quiesce(): the native_rx_progress worker first), then runs the
 * same path teardown as tbv_service_remove(): tunnel disabled, frames
 * unmapped, rings freed. tbv_path_destroy() is idempotent, so the later
 * remove finds nothing left to do. Never waits for verbs users: userspace is
 * already gone, and a hung shutdown needs a power cycle. If the data rings
 * cannot be stopped within the bounded wait, they are left for remove.
 */
static void tbv_service_shutdown(struct tb_service *svc)
{
	struct tbv_service_binding *binding = tb_service_get_drvdata(svc);
	struct tbv_rail *rail;
	int ret;

	if (!tbv_service_state || !binding)
		return;
	rail = binding->rail;
	mutex_lock(&tbv_service_state->lock);
	rail->removing = true;
	mutex_unlock(&tbv_service_state->lock);
	tbv_native_control_send_rail_down(rail);
	tbv_control_stop(binding->peer);
	tbv_native_control_cancel_rail(rail);
	ret = tbv_path_quiesce(&rail->path);
	if (!ret)
		tbv_path_destroy(&rail->path, binding->peer->xd);
	dev_info(&svc->dev, "shutdown: rings stopped%s, status %d\n",
		 ret ? "" : " and freed", ret);
}

static const struct tb_service_id tbv_service_ids[] = {
	{ TB_SERVICE(TBV_NATIVE_PROTOCOL_KEY, TBV_NATIVE_PRTCID),
	  .driver_data = 0 },
	{ TB_SERVICE("tbverb1", TBV_NATIVE_PRTCID), .driver_data = 1 },
	{ TB_SERVICE("tbverb2", TBV_NATIVE_PRTCID), .driver_data = 2 },
	{ TB_SERVICE("tbverb3", TBV_NATIVE_PRTCID), .driver_data = 3 },
	{ },
};
MODULE_DEVICE_TABLE(tbsvc, tbv_service_ids);

#ifdef TBV_TB_SERVICE_PROBE_WITHOUT_ID
static int tbv_service_probe_without_id(struct tb_service *svc)
{
	const struct tb_service_id *id;

	/*
	 * The new callback omits the matched ID. Recover the same table entry
	 * so driver_data continues to select the native lane.
	 */
	for (id = tbv_service_ids; id->match_flags; id++) {
		if ((id->match_flags & TBSVC_MATCH_PROTOCOL_KEY) &&
		    strcmp(id->protocol_key, svc->key))
			continue;
		if ((id->match_flags & TBSVC_MATCH_PROTOCOL_ID) &&
		    id->protocol_id != svc->prtcid)
			continue;
		if ((id->match_flags & TBSVC_MATCH_PROTOCOL_VERSION) &&
		    id->protocol_version != svc->prtcvers)
			continue;
		if ((id->match_flags & TBSVC_MATCH_PROTOCOL_REVISION) &&
		    id->protocol_revision != svc->prtcrevs)
			continue;
		return tbv_service_probe(svc, id);
	}
	return -ENODEV;
}
#endif

static struct tb_service_driver tbv_service_driver = {
	.driver = {
		.owner = THIS_MODULE,
		.name = TBV_DRV_NAME,
	},
#ifdef TBV_TB_SERVICE_PROBE_WITHOUT_ID
	.probe = tbv_service_probe_without_id,
#else
	.probe = tbv_service_probe,
#endif
	.remove = tbv_service_remove,
	.shutdown = tbv_service_shutdown,
	.id_table = tbv_service_ids,
};

static int tbv_register_native_dir(struct tbv_state *state, u32 lane,
				   u32 prtcstns)
{
	const char *key = tbv_native_protocol_key(lane);
	int ret;

	if (!key)
		return -EINVAL;

	state->native_dirs[lane] =
		tbv_service_create_dir_common(&tbv_native_service_uuid,
					      TBV_NATIVE_PRTCID,
					      TBV_NATIVE_PRTCVERS,
					      TBV_NATIVE_PRTCREVS,
					      prtcstns);
	if (IS_ERR(state->native_dirs[lane])) {
		ret = PTR_ERR(state->native_dirs[lane]);
		state->native_dirs[lane] = NULL;
		return ret;
	}

	ret = tb_register_property_dir(key, state->native_dirs[lane]);
	if (ret) {
		tb_property_free_dir(state->native_dirs[lane]);
		state->native_dirs[lane] = NULL;
	}

	return ret;
}

static void tbv_unregister_native_dirs(struct tbv_state *state)
{
	u32 lane;

	for (lane = 0; lane < TBV_NATIVE_MAX_LANES; lane++) {
		const char *key = tbv_native_protocol_key(lane);

		if (!state->native_dirs[lane])
			continue;

		tb_unregister_property_dir(key, state->native_dirs[lane]);
		tb_property_free_dir(state->native_dirs[lane]);
		state->native_dirs[lane] = NULL;
	}
	state->native_dir_count = 0;
}

static int tbv_register_native_dirs(struct tbv_state *state, u32 prtcstns)
{
	u32 count;
	u32 lane;
	int ret;

	if (!state->native_data)
		return 0;

	count = tbv_config_native_lane_count(state);

	if (!count || count > TBV_NATIVE_MAX_LANES) {
		pr_err("native lanes request %u exceeds supported maximum %u\n",
		       count, TBV_NATIVE_MAX_LANES);
		return -EINVAL;
	}

	for (lane = 0; lane < count; lane++) {
		ret = tbv_register_native_dir(state, lane, prtcstns);
		if (ret) {
			tbv_unregister_native_dirs(state);
			return ret;
		}
		state->native_dir_count = lane + 1;
	}

	pr_info("advertised %u native service%s\n", count,
		count == 1 ? "" : "s");
	return 0;
}

static int tbv_service_nhi_event(struct notifier_block *nb,
				 unsigned long action, void *data);

int tbv_services_start(struct tbv_state *state, bool bind_services,
		       const struct tbv_service_config *service_cfg)
{
	int ret;

	state->allocate_rings = service_cfg->allocate_rings;
	state->start_rings = service_cfg->start_rings;
	state->negotiate_native = service_cfg->negotiate_native;
	state->enable_tunnels = service_cfg->enable_tunnels;

	if (!bind_services) {
		pr_info("Thunderbolt service binding disabled\n");
		return 0;
	}

	tbv_service_state = state;

	ret = tbv_native_control_start(state);
	if (ret)
		goto err_clear;

	ret = tbv_register_native_dirs(state, service_cfg->native_prtcstns);
	if (ret)
		goto err_clear;

	/*
	 * The NHI notifier comes first, whether verbs register or not: from
	 * the first probe on, an NHI unbind must unbind our services on it
	 * before its MMIO goes (tbv_service_release_nhi()). Without it no
	 * service binds. The driver registers, and its first probes run,
	 * under service_release_lock: an NHI unbind meanwhile waits, then
	 * finds services_registered and unbinds what was bound.
	 */
	state->nhi_nb.notifier_call = tbv_service_nhi_event;
	ret = bus_register_notifier(&pci_bus_type, &state->nhi_nb);
	if (ret) {
		pr_err("cannot watch NHI driver unbinds (%d); not binding services\n",
		       ret);
		goto err_unregister_native;
	}
	state->nhi_nb_registered = true;

	mutex_lock(&state->service_release_lock);
	ret = tb_register_service_driver(&tbv_service_driver);
	if (!ret)
		state->services_registered = true;
	mutex_unlock(&state->service_release_lock);
	if (ret)
		goto err_unwatch;

	pr_info("Thunderbolt service binding enabled\n");
	return 0;

err_unwatch:
	bus_unregister_notifier(&pci_bus_type, &state->nhi_nb);
	state->nhi_nb_registered = false;
err_unregister_native:
	tbv_unregister_native_dirs(state);
err_clear:
	tbv_native_control_stop(state);
	tbv_service_state = NULL;
	return ret;
}

struct tbv_service_nhi_match {
	const struct device *nhi;
	const struct device_driver *drv;
};

/*
 * Whether @dev is a service on a live XDomain of NHI @nhi. Asked of every
 * device on the Thunderbolt bus, any driver's or none, at every NHI
 * unbind: one on a removed or unplugged XDomain (tbv_service_xd_nhi()) is
 * skipped without reading its domain, which may be freed.
 */
static bool tbv_service_on_nhi(struct device *dev, const struct device *nhi)
{
	struct tb_service *svc = tb_to_service(dev);

	return svc && tbv_service_xd_nhi(tb_service_parent(svc)) == nhi;
}

/*
 * The barrier for one device of the Thunderbolt bus while NHI m->nhi
 * unbinds, marked already (tbv_nhi_note_event()): for a service on that
 * NHI, its device lock waits for a probe under way on it, the probe's
 * unwind included (a probe that saw the mark removes its rail before it
 * returns), and for a remove. Bound to our driver then, it is unbound.
 * A probe that starts after the lock is dropped sees the mark and binds
 * nothing. Lock order: the NHI's device lock (held by the driver core
 * here), service_release_lock, then the service's device lock, a
 * descendant of the NHI.
 */
static int tbv_service_release_one(struct device *dev, void *data)
{
	struct tbv_service_nhi_match *m = data;
	bool ours;

	if (!tbv_service_on_nhi(dev, m->nhi))
		return 0;
	device_lock(dev);
	ours = dev->driver == m->drv;
	device_unlock(dev);
	if (!ours)
		return 0;
	dev_info(dev, "its NHI %s is going away; unbinding the service now\n",
		 dev_name(m->nhi));
	device_release_driver(dev);
	return 0;
}

/*
 * The driver of NHI @nhi is about to unbind, and @nhi is marked unbinding:
 * unbinds this driver from every service on an XDomain of that NHI now,
 * while the NHI is still bound and mapped, so tbv_service_remove() removes
 * the rail and stops and frees its rings. The NHI's removal does not do it
 * on every kernel: on v7.3 tb_domain_remove() stops the connection
 * manager, whose router removal calls tb_xdomain_remove() on each XDomain,
 * and nothing then unregisters the XDomains or their services. Their
 * drivers' remove() never runs, and their rings outlive the NHI's MMIO
 * (thunderbolt_net then panics on its next transmit).
 *
 * The walk is over every device on the Thunderbolt bus (our service
 * driver's bus: tb_bus_type is not exported), not over our driver's list,
 * which a probe joins only once it has returned: a probe under way when
 * the mark was set is waited for under the service's device lock
 * (tbv_service_release_one()), and is unbound if it bound, or has
 * finished its unwind if it saw the mark. So once this returns no probe
 * of ours on the NHI's live XDomains is running or bound, and none binds
 * there until the mark goes.
 *
 * A service unbound here stays registered on such a kernel, on an XDomain
 * that is removed next (and whose domain is freed): a later bind of it, a
 * modprobe or a sysfs bind, is refused by tbv_service_probe_check(). A
 * service on an XDomain already removed or unplugged is skipped (its
 * domain may be freed); a probe on one that is unplugged while it runs is
 * not waited for. Called from the PCI bus notifier with no lock of ours
 * held.
 */
void tbv_service_release_nhi(struct tbv_state *state, struct device *nhi)
{
	struct tbv_service_nhi_match m = {
		.nhi = nhi,
		.drv = &tbv_service_driver.driver,
	};

	if (!nhi)
		return;
	mutex_lock(&state->service_release_lock);
	if (state->services_registered)
		WARN_ON_ONCE(bus_for_each_dev(tbv_service_driver.driver.bus,
					      NULL, &m,
					      tbv_service_release_one) < 0);
	mutex_unlock(&state->service_release_lock);
}

/* The thunderbolt core's PCI driver for NHIs (nhi_driver, not exported). */
#define TBV_NHI_DRIVER_NAME	"thunderbolt"

/*
 * Whether PCI device @dev is an NHI: bound to the thunderbolt core's
 * driver. Asked at BUS_NOTIFY_UNBIND_DRIVER and BUS_NOTIFY_DEL_DEVICE,
 * before the driver core clears dev->driver; the driver it points to is
 * the core's own, registered as long as a device is bound to it.
 */
static bool tbv_pci_dev_is_nhi(const struct device *dev)
{
	const struct device_driver *drv = READ_ONCE(dev->driver);

	return drv && drv->name && !strcmp(drv->name, TBV_NHI_DRIVER_NAME);
}

/*
 * Notes PCI bus event @action of @dev in the unbinding marks. Returns
 * whether @dev is an NHI whose driver is about to unbind
 * (BUS_NOTIFY_UNBIND_DRIVER, or BUS_NOTIFY_DEL_DEVICE before a removed
 * device's), marked first so no probe binds on it from here on; the mark
 * goes once the driver has unbound, the device is gone, or a driver binds
 * it again. Other PCI devices are neither marked (they would take the
 * slots an NHI needs) nor released.
 */
static bool tbv_nhi_note_event(struct tbv_state *state, unsigned long action,
			       struct device *dev)
{
	switch (action) {
	case BUS_NOTIFY_DEL_DEVICE:
	case BUS_NOTIFY_UNBIND_DRIVER:
		if (!tbv_pci_dev_is_nhi(dev))
			return false;
		if (!tbv_nhi_mark_unbinding(state, dev))
			pr_warn_ratelimited("%s: over %d NHI unbinds at once; a service may bind on it until its XDomains go\n",
					    dev_name(dev),
					    TBV_NHI_UNBINDING_MAX);
		return true;
	case BUS_NOTIFY_BIND_DRIVER:
	case BUS_NOTIFY_UNBOUND_DRIVER:
	case BUS_NOTIFY_REMOVED_DEVICE:
		/* dev->driver may be gone already: cleared whatever it is. */
		tbv_nhi_clear_unbinding(state, dev);
		return false;
	default:
		return false;
	}
}

/*
 * PCI bus events. BUS_NOTIFY_UNBIND_DRIVER comes before a driver's
 * remove() (and BUS_NOTIFY_DEL_DEVICE before a removed device's), so for
 * an NHI before nhi_remove() takes the domain down and its BAR is
 * unmapped: the NHI is marked unbinding (tbv_nhi_note_event()), then our
 * services on it and its ib_devices go (tbv_ibdev_nhi_unbinding()), and
 * the removals of its rails finished in the background end
 * (tbv_peer_wait_nhi_teardowns()). Every PCI device's unbind comes here;
 * only an NHI's (tbv_pci_dev_is_nhi()) is marked and released. Registered
 * and removed with no lock of ours held: the callback takes
 * rail_register_lock and service_release_lock under the bus notifier's
 * rwsem.
 */
static int tbv_service_nhi_event(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	struct tbv_state *state = container_of(nb, struct tbv_state, nhi_nb);

	if (tbv_nhi_note_event(state, action, data)) {
		tbv_ibdev_nhi_unbinding(state, data);
		tbv_peer_wait_nhi_teardowns(state, data);
	}
	return NOTIFY_DONE;
}

void tbv_services_stop(struct tbv_state *state)
{
	mutex_lock(&state->service_release_lock);
	if (state->services_registered) {
		tb_unregister_service_driver(&tbv_service_driver);
		state->services_registered = false;
	}
	mutex_unlock(&state->service_release_lock);
	tbv_peer_wait_rail_teardowns(state);
	/*
	 * Last: until every service is unbound and every rail freed, an NHI
	 * unbind must still be seen.
	 */
	if (state->nhi_nb_registered) {
		bus_unregister_notifier(&pci_bus_type, &state->nhi_nb);
		state->nhi_nb_registered = false;
	}

	tbv_native_control_stop(state);
	tbv_unregister_native_dirs(state);

	tbv_service_state = NULL;
}
