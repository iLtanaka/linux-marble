# Pixel 5a (barbet) cameras: the TITAN_TOP power domain is held on

SM7250 (lito) CAMSS, with the CPAS CDM that programs the VFE write-master
image addresses (`drivers/media/platform/qcom/camss/camss-cdm.c`).

## The workaround

The CDM takes a runtime PM reference at probe and keeps it until the driver
is removed. That keeps `titan_top_gdsc` on from boot, so `pm_genpd_summary`
shows it `on` at idle. The cost is the idle leakage of the powered camera
domain, all the time, including when no camera is open.

The hold is the power domain only. The CDM's clocks (the GCC camera AHB and
AXI clocks, CPAS AHB and CAMNOC, and so `cam_cc_pll0` and the XO vote under
them) are gated once probe is done and run only while the CAMSS device is
runtime active (`camss_cdm_clk_get()`/`camss_cdm_clk_put()` from CAMSS's
runtime PM). Gating a clock keeps the state the domain hold protects: the
IMX363 streams the same, before and after s2idle, with no SMMU faults.

With the hold the rear cameras stream. Without it every frame is black.

## The failure without it

Once TITAN_TOP_GDSC has powered off after boot, every later session fails the
same way:

- the write master is enabled and its buffer-done interrupts keep arriving at
  the sensor frame rate;
- the first frames fault the SMMU: IFE writes (SID 0x880) at IOVA 0, the
  write master's reset address;
- after that the write master never issues a memory write again for the rest
  of the stream (a buffer canary stays untouched), so every buffer is zeroed.

Neither a CDM-written nor a CPU-written image address takes effect in that
state, while the neighbouring write-master registers accept writes normally.

## What is identical between working and failing

Compared mid-stream, with the hold (works) and without it (black):

- every readable register of the VFE, CSID, CSIPHY and CDM, every CAMNOC port
  the vendor `cam_cpas` driver touches, and the CPAS top;
- the whole camera clock tree and its rates;
- the interconnect votes.

The only difference in VFE0 (`0xacaf000`) and CSID0 (`0xacb3000`) is the CDM
ring address. So whatever the collapse loses is not reachable through any
register write we know about.

## Fixes tried that do not work

Each was built into the same second-round CDM/VFE code and run on the phone
(boot_b), main camera (IMX363). All stay black with IFE faults at IOVA 0:

| Tried | Result |
|---|---|
| Nothing (CDM held only while a VFE streams) | black |
| A full VFE global reset, without `global_reset_keep` | black |
| Taking the CDM's runtime PM in `vfe_get()`, before the VFE powers up | black |
| A CAMSS to CDM runtime PM device link (`DL_FLAG_PM_RUNTIME`); the domain does go off at idle | black |
| The device link plus one CDM resume and suspend at probe | black |
| Pinning the GDSC and the CDM on through sysfs `power/control=on` after boot | black |
| **CDM `pm_runtime_resume_and_get()` at probe, never dropped** | **works** |
| The hold at probe plus a CDM reset forced at every session start | works |

The last row shows the CDM reset itself is harmless: what matters is that the
domain never powers off after boot. Pinning it on later, from sysfs, is too
late: one collapse after boot is enough.

Tested results: without the hold (devices35) ten SMMU write faults and black
frames; with it (devices45, 47 and 48) none. On 7.3.7-devices48-barbet (Image
`be60ac1a6565f6003404b65336921128d01a8d479b1a13b1e673185f91ab013e`) IMX363 and
IMX481 both deliver frames and `braunctl shot` writes a 4032x3024 JPEG.

## How to test a real fix

- Build the camss files into an image that already has the camera stack and
  flash `boot_b` only.
- `braunctl preview imx363 /tmp/p.ppm`. Black frames have a pixel mean and
  standard deviation of 0.0/0.0; a good frame in a dim room is around
  5.2/9.6.
- `dmesg | grep -c "context fault"`: failing runs show IFE `SID=0x880` write
  faults at `iova=0`.
- A fix is done when both rear cameras stream with zero faults and
  `pm_genpd_summary` shows `titan_top_gdsc` off at idle.

## Where to look next

- CAMNOC state, or the HF TBU/SMMU path behind the CAMNOC. The vendor
  `cam_cpas` driver reprograms the lito CAMNOC settings (`cpastop_v175_*`) on
  every power-up; compare with those.
- Do not dump `0xac40000`-`0xac47fff` through `/dev/mem` in one go: it hung the
  bus and rebooted the phone. Read smaller sub-ranges that are known to be
  clocked (CPAS top, CAMNOC) one at a time, in both states.
- Once the lost state is found and restored on each power-up, drop the hold
  at probe and keep the CDM held only while a VFE streams.

Found and bisected by Bronson Mathews (denialwm/linux-perpetua#74).
