# Donnerkeule (`thunderbolt-ibverbs`)

> [!NOTE]
> Donnerkeule is a fork of [thunderbolt-ibverbs](https://github.com/hellas-ai/thunderbolt-ibverbs) for **AMD Strix Halo** systems connected with two USB4 cables. It stripes RDMA transfers across all four USB4 DMA rails so applications using a single QP (such as [gufo-rdma](https://github.com/neuhaus/gufo)) reach ~95% of FDR InfiniBand performance.
> Requires **Linux ≥ 7.2** (tested on 7.2.x and 7.3.x).

> [!WARNING]
> Research driver — not hardened for production or untrusted peers.

![Two Strix Halo hosts connected over USB4](docs/img/strix-strix.jpeg)

## Build and Install with DKMS

### 1. Install build prerequisites

Fedora:

```sh
sudo dnf install dkms gcc git kernel-devel kernel-headers kmod make rdma-core perftest
```

Debian / Ubuntu:

```sh
sudo apt install build-essential dkms git kmod "linux-headers-$(uname -r)" rdma-core perftest
```

Arch Linux:

```sh
sudo pacman -S --needed base-devel dkms git kmod linux-headers rdma-core perftest
```

### 2. Build and install the kernel module

```sh
git clone https://github.com/neuhaus/donnerkeule.git
cd donnerkeule

sudo make dkms-add
sudo make dkms-build
sudo make dkms-install
```

`dkms-build` and `dkms-install` target the running kernel by default; pass `KVER=<kernel-release>` to target another installed kernel. DKMS automatically rebuilds the module after kernel upgrades.

To uninstall:

```sh
sudo make dkms-remove
```

On Strix Halo hosts, `tools/install-strix-halo.sh` does this step and also
installs the patched `thunderbolt` driver
([tools/thunderbolt-ringfix](tools/thunderbolt-ringfix/README.md): fixes ~75 ms
stalls and a use-after-free that are not in mainline yet) and, on the
Sixunited AXB35-02 (Bosgame M5), the USB4 host-to-host setting
([tools/usb4-h2h](tools/usb4-h2h/README.md)). Run it on both hosts, then
continue with step 3 and reboot:

```sh
sudo tools/install-strix-halo.sh          # --no-ringfix / --no-h2h to leave one out
```

### 3. Configure `modprobe.d`, dummy RoCE netdev, and udev

`thunderbolt_net` automatically binds to USB4 peer links and claims DMA rings that RDMA rails need, so blacklist it and point `thunderbolt_ibverbs` at a dummy netdev for RoCE GID addressing:

```text
# /etc/modprobe.d/thunderbolt-ibverbs.conf
blacklist thunderbolt_net
options thunderbolt_ibverbs roce_netdev=tbv0

# /etc/modules-load.d/thunderbolt-ibverbs.conf
thunderbolt_ibverbs
```

Create the dummy netdev (use a different IP on the second host, e.g. `192.168.240.2/24`):

```sh
sudo nmcli connection add type dummy ifname tbv0 con-name tbv0 \
  ipv4.method manual ipv4.addresses 192.168.240.1/24 ipv6.method disabled
```

Prevent `rdma-core`'s udev rule from renaming `usb4_rdma*` devices (the userspace provider matches by name):

```sh
sudo cp /usr/lib/udev/rules.d/60-rdma-persistent-naming.rules /etc/udev/rules.d/
# Edit /etc/udev/rules.d/60-rdma-persistent-naming.rules so the rename rule excludes usb4_rdma*:
# KERNEL!="hfi1*", KERNEL!="usb4_rdma*", PROGRAM="rdma_rename %k NAME_FALLBACK"
```

### 4. Load and verify

Connect both USB4 cables between the two hosts and load the module on both:

```sh
sudo modprobe thunderbolt_ibverbs
ibv_devices
# device       node GUID
# usb4_rdma0   ...
# usb4_rdma1   ...
# usb4_rdma5   ...
# usb4_rdma6   ...
```

Test bandwidth (replace `<peer-ip>` with the peer's Ethernet/management IP):

```sh
# Host A (server)
ib_write_bw -d usb4_rdma0 -x 1 -s 4194304 --report_gbits

# Host B (client)
ib_write_bw -d usb4_rdma0 -x 1 -s 4194304 --report_gbits <peer-ip>
```

---

## Module Parameters

All Strix Halo optimizations are enabled by default. A standard build exposes five parameters:

| Parameter | Default | Description |
| --- | --- | --- |
| `roce_netdev` | *(none)* | Netdev used for RoCE GID metadata (e.g. `tbv0`). |
| `dmabuf_verbs` | `1` | `1` = DMA-BUF descriptor verbs mode (default, lowest CPU, GPU DMA-BUF MRs); `0` = native framed mode (lower small-message latency, supports RDMA READ). |
| `lanes` | `"2"` | Lanes per cable (`2`, `1`, `auto`, or `MIN-MAX`). Two cables × two lanes = four rails. |
| `native_domain_mask` | `~0u` | Bitmask of Thunderbolt domain indices to use (e.g. `1` or `2` to isolate a single cable). |
| `device_keep` | `1` | An `ib_device` belongs to its NHI and lane: when its link goes away (unbind, cable pull) it stays registered with its port DOWN while the NHI is present, its QPs move to another link to their host or wait for one, QPs created on it meanwhile (rdma_cm may pick it, as it keeps its GIDs) bind at RTR to a link to their destination on any device, and the next link on that NHI and lane takes it back. `0` = unregister it with its link, as before. Read-only once loaded: set it at `modprobe`. |

To switch to native framed mode for a session:

```sh
sudo modprobe -r thunderbolt_ibverbs
sudo modprobe thunderbolt_ibverbs dmabuf_verbs=0
```

Development and A/B tuning knobs (`dmabuf_batch_doorbell`, `dmabuf_post_burst`, `dmabuf_poll_us`, `native_write_striping`, `native_tx_max_inflight`, `qp_timeout_ms`, `nhi_interrupt_throttle_ns`, etc.) are compiled in behind `TBV_DEV_PARAMS=1`:

```sh
make TBV_DEV_PARAMS=1 modules
```

Run `modinfo thunderbolt_ibverbs` after a build for the authoritative list of parameters compiled into your module.

---

## Performance Overview

![Bandwidth by verb and message size with the busy CPU cores of both hosts, 1 QP: usb4_rdma over two USB4 cables with the USB4 H2H setting and the patched thunderbolt driver, in native mode with write striping and in DMA-BUF verbs mode, vs InfiniBand FDR on PCIe 3.0 x4](docs/img/bw_vs_size.svg)

![One-way latency by verb and message size with the busy CPU cores of both hosts, 1 QP: usb4_rdma over two USB4 cables with the USB4 H2H setting and the patched thunderbolt driver, in native and DMA-BUF verbs mode vs InfiniBand FDR on PCIe 3.0 x4](docs/img/lat_vs_size.svg)

The charts are measured with AMD's USB4 host-to-host setting (H2H) applied
(see [below](#usb4-host-to-host-setting-h2h)) and the patched `thunderbolt`
driver from [tools/thunderbolt-ringfix](tools/thunderbolt-ringfix/README.md).
Without H2H each DMA path is capped at about 10 Gb/s and both modes stop at
~42–45 Gb/s. With the stock `thunderbolt` driver native mode reaches ~54 Gb/s
instead of ~74, and both modes stall for ~75 ms now and then.

- **DMA-BUF verbs mode (`dmabuf_verbs=1`, default):** ~62 Gb/s at 4 MiB and ~66 Gb/s at 8–16 MiB (~130 Gb/s bidirectional) on only 1.4–1.9 busy CPU cores. Supports GPU DMA-BUF MRs directly (used by `gufo`). Does not implement RDMA READ; small WRITE/SEND latency is ~28 µs and small messages are slow (see [TODO.md](TODO.md)). See [docs/GPU_VERBS.md](docs/GPU_VERBS.md).
- **Native framed mode (`dmabuf_verbs=0`):** ~74.5 Gb/s on 4–16 MiB WRITEs (104–116 Gb/s bidirectional) and much faster below 1 MiB, but CPU-bound at ~6 busy cores on the sender and ~4 on the receiver. ~7 µs 64 B and ~9 µs 4 KiB WRITE latency, RDMA READ at ~31 Gb/s from 64 KiB, full frame-level retransmission.

Results and method: [bench/results/2026-11-22-usb4-h2h.md](bench/results/2026-11-22-usb4-h2h.md).
How the charts are generated: [bench/README.md](bench/README.md#readme-charts).

---

## USB4 Host-to-Host Setting (H2H)

On the Sixunited AXB35-02 (Bosgame M5) with a BIOS before 1.10, AMD's "USB4 H2H
Enhancement" is off, which caps each USB4 DMA path at about 10 Gb/s.
[tools/usb4-h2h](tools/usb4-h2h/README.md) (from StrixFold) sends the setting to
the SMU at runtime and restarts the USB4 routers, as a DKMS module plus a boot
service. It lifts DMA-BUF mode from ~39 to ~61–65 Gb/s and RDMA READ from ~10
to ~26 Gb/s. Read the risk section there first: it talks to the SMU, and it is
verified only on the AXB35-02. Apply it on both hosts.

---

## Running `gufo` TP=2 Over Two USB4 Cables

With the module loaded and `tbv0` configured on both hosts:

```sh
# Rank 0
gufo serve llm --model MODEL.gguf --tp-world-size 2 --tp-rank 0 \
  --tp-bootstrap-port 18515 --tp-control-port 18516 \
  --tp-control-token SHARED_TOKEN --tp-rdma-device usb4_rdma0

# Rank 1
gufo serve llm --model MODEL.gguf --tp-world-size 2 --tp-rank 1 \
  --tp-bootstrap-host RANK0_ADDRESS --tp-bootstrap-port 18515 \
  --tp-control-port 18516 --tp-control-token SHARED_TOKEN \
  --tp-rdma-device usb4_rdma0
```

Any of the four `usb4_rdma*` devices can be passed; its QP stripes across all four rails automatically.

---

## Checking USB4 Link Speed and Diagnostics

USB4 links occasionally train at 10 Gb/s instead of 20 Gb/s per lane after boot. Check both ends:

```sh
for d in /sys/bus/thunderbolt/devices/*-*; do
  [ -e "$d/rx_speed" ] && echo "$(basename "$d") rx $(cat "$d/rx_speed") x $(cat "$d/rx_lanes")" \
    "tx $(cat "$d/tx_speed") x $(cat "$d/tx_lanes")"
done
```

Full-speed USB4 40 Gb/s links report `20.0 Gb/s` × `2` lanes in both directions. If a link trains down, replug the cable.

Runtime counters and per-rail state live in debugfs:

```sh
sudo cat /sys/kernel/debug/thunderbolt_ibverbs/summary
sudo cat /sys/kernel/debug/thunderbolt_ibverbs/peers
```

Load with `dyndbg=+p` to log rail bring-up details (works even under Secure Boot kernel lockdown).

### Exclusive links

A link can be kept to traffic between the two hosts at its ends: direct QPs between them stripe over it as usual, but
no host routes through it, so a third host cannot reach one of them by way of the other over that link. Transit over
other paths still works: in a ring A-B exclusive, A-C and C-B normal, a host behind A reaches B through C.

A link has two names, both in the `route_exclusive` debugfs readout:

- By port: the PCI address of the local NHI and the XDomain route of the remote host, in hex as in the thunderbolt
  device names (`/sys/bus/thunderbolt/devices/<domain>-<route>`), e.g. `0000:67:00.0/1`. It stays the same while the
  cable stays in the same port; moved to another port, the link is no longer exclusive at this end.
- By host: `host:<uuid>`, with the UUID of the remote host router as that device's `unique_id` shows it, e.g.
  `host:31933804-5145-d549-ffff-ffffffffffff`. It names every link to that remote router (one per remote NHI) in any
  port here; `host:<uuid>/<NHI PCI address>` only those on one local NHI. Linux builds the UUID from the router's
  unique ID (the `ffff-ffffffffffff` tail shows that), so it should stay the same across reboots and reloads; check it
  once after a reboot. (The `remote_host` id in the debugfs `peers` file is random per load: not a name.)

All rails (lanes) of a link share the setting. **Set it at both ends**, preferably by host: either end is enough to
keep transit off the link, but each end only knows its own names, and a cable moved to another port, or a name with a
typo, leaves that end open without the other. A name that matches no link is logged as a warning (at once after a
change, 30 s after load, then once a minute) and shown as `matches no link` in the readout.

```sh
# At load time, comma-separated:
sudo modprobe thunderbolt_ibverbs route_exclusive=host:31933804-5145-d549-ffff-ffffffffffff
sudo modprobe thunderbolt_ibverbs route_exclusive=0000:67:00.0/1,0000:67:00.0/3
# At runtime (add, del, set <names>, clear); takes effect at once:
echo 'add host:31933804-5145-d549-ffff-ffffffffffff/0000:67:00.0' | sudo tee /sys/kernel/debug/thunderbolt_ibverbs/route_exclusive
# The names set, the rails each matches, and each rail with its names and state ("remote": the other end set it):
sudo cat /sys/kernel/debug/thunderbolt_ibverbs/route_exclusive
```

`/sys/module/thunderbolt_ibverbs/parameters/route_exclusive` keeps showing the list given at load; the debugfs file
shows the current one.

A neighbour on a build that predates exclusive links cannot parse the flag this host sends over such a link: it
counts `adv_rx_bad` once per round on each rail of the link and never routes over it. This host counts
`adv_rx_exclusive_filtered` for the routes that neighbour still sends over the link, and ignores them. Both counters
(in the debugfs `routes` file) grow by design in that case and are no fault.

**Upgrade both ends before you flag a link between two hosts that also have a normal link.** A neighbour on an older
build binds its routed QPs (to hosts behind this one) to any of its links to this host, the flagged one included, and
sends their ACKs, NAKs and other control frames over it. This host refuses those frames, so the neighbour's QPs retry
until they fail. With only the flagged link between the two hosts nothing routes through it either way, and the order
does not matter.

A routed QP bound to a link when it turns exclusive moves to a normal link to the same neighbour (`moved to peer`
in the kernel log). While none is heard (a normal link that is only resetting), it keeps its binding, sending
nothing over the flagged link, for up to the route hold time (3.5 s), and goes to error after that.

Board-specific notes for Sixunited AXB35 (Bosgame M5, GMKtec EVO-X2, etc.) and Framework Desktop are in [docs/STRIX_HALO_BOARDS.md](docs/STRIX_HALO_BOARDS.md).

---

## Userspace Provider & Containers

The kernel module runs on the host. Inside a container (PyTorch, vLLM, llama.cpp), install the `usb4-rdma-provider` package so stock `libibverbs` enumerates `usb4_rdma*`:

```sh
docker run --rm -it \
    --device=/dev/infiniband \
    --cap-add=IPC_LOCK --ulimit memlock=-1 \
    pytorch/pytorch:latest bash

apt install -y ibverbs-utils ./usb4-rdma-provider_<version>.<codename>_amd64.deb
ibv_devices
```

Pre-built provider packages are published on the [upstream releases page](https://github.com/hellas-ai/thunderbolt-ibverbs/releases).

---

## Alternative Builds (Without DKMS / Nix)

One-off build against the running kernel without DKMS:

```sh
make KVER="$(uname -r)"
sudo make KVER="$(uname -r)" modules_install
sudo depmod -a
```

Nix flake outputs (Linux):

```sh
nix build .#thunderbolt-ibverbs   # kernel module
nix build .#rdma-core-usb4        # libibverbs + usb4_rdma provider
nix build .#perftest              # ib_write_bw / ib_send_bw / ib_read_bw
nix build .#bench-tools           # verification and benchmark helpers
```

On NixOS, import `nixosModules.default` and set `hardware.thunderbolt-ibverbs.enable = true`.

---

## License

The kernel module is licensed under `GPL-2.0-only` (`MODULE_LICENSE("GPL")`). Small userspace-facing test and protocol helper files marked `GPL-2.0 OR BSD-3-Clause` may be used under either license.
