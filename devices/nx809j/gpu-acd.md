# RedMagic 11 Pro (nx809j) GPU clocks with ACD

Adreno 840, chip 0x44050a01 (downstream gen8_2_0), GMU firmware
gen80200 5.3.39. The same SoC is in the Pad 4 (iceland).

## Status on 2026-12-01 (devices-456)

ACD is on and every GPU level from 160 to 1200 MHz delivers its clock.
At 1200 MHz the vkload lighting pass takes 5.55 ms; before the fix it took
11.09 ms, the time 600 MHz would take.

What it takes, all in perpetua:

- The GPU OPP table that stock uses on this phone (Nubia's own: 160 to
  1200 MHz with 539 and 967, ACD from 461 up), in `nx809j.dts`.
- The MX dependency vote looks the GPU's OPPs up on the GPU device. Upstream
  used the GMU device, which gave MX index 0 for every level. Our votes now
  match stock's byte for byte.
- On the first GMU boot, TrustZone gets the request 0xF (ALWAYS_EN, BCL,
  CLX, TSENSE), as kgsl's `gen8_scm_gpu_init_cx_regs` sends it.
- On every GMU boot, the first one included: LOG_EVENT_ON 44, BCL, CLX with
  the gen8_2_0 CLX table, and IFF_PCLX with the limits table.
- The first GMU vote goes to perf index 1 (160 MHz, which has no ACD), not
  to the top level.
- The GMU's debug queue (HFI queue 2) is read, and its F2H_MSG_ERR messages
  are logged. A waiting HFI message then fails at once instead of timing out.
- `gpucc-kaanapali` keeps GPU_CC_CB_CLK and GPU_CC_SLEEP_CLK on, as stock's
  gpucc-canoe does.

### The first GMU boot

Since 2026-12-18 (devices-573) msm does not load the GPU for its own
in-kernel clients (`drm/msm: don't load the GPU for in-kernel DRM clients`).
The first GMU boot comes from Denial's open, at about 4.4 s, after the
display scans out, and it succeeds: no GMU error in the uptime.

Before that, the first boot came from msm's fbdev client while the driver
probed, at about 2 s, and failed on every boot:

    GMU error 115 at line 1713 in ResMgrCalibrateDcvsLvl
    GMU failed while coming up; the GPU comes up on the next open
    gpu hw init failed: -11

The GMU failed the DCVS calibration of the first level it was asked for,
then stopped answering; the next open loaded the GPU. That fallback stays:
an open made before the display is up would still hit it. GPU recoveries
and runtime suspends come up cleanly.

A level whose calibration fails stays halved by ACD for the whole uptime.
That is why the first vote goes to 160 MHz, which has no ACD.

## How to measure

Use vkload, our own Vulkan load, run inside Droidloom's Android with devfreq
pinned at each level in turn. Its lighting pass is ALU-bound, so its time
× MHz is constant when a level delivers its clock: about 6655 here. A level
that gives about 13310 is running at half clock.

Re-run the sweep after any change to the GMU, the OPP table or the GPU
clocks.

Stock Android (kgsl) scales at every level with the same load.

## Findings

- The halving came from ACD: `msm.disable_acd=1` alone made every level
  scale.
- What decides it is the first GMU boot after power-on, which must have
  CLX on, as kgsl does. Hold CLX back until after the zap shader, and every
  ACD level from 500 MHz up is halved for the whole uptime, even across GPU
  recoveries.
- Made inside msm's probe, the calibration of the first level failed on
  every boot we tried:
  - The level does not matter: 1200 and 160 MHz both fail.
  - Neither does the response timeout: 10 s gives no answer either.
- Stock's first boot logs no error. Its GMU firmware loads at 3.64 s and the
  zap shader at 3.75 s, after the display is up. Ours load at about 1.9 s,
  inside msm's probe, before the display scans out.
- No retry inside the same load works:
  - at once;
  - after 50 to 1600 ms;
  - after activating the LLC slices;
  - after halting the bus as suspend does;
  - after a full runtime power-down of the GPU device of 100 to 1600 ms.
    The GPU SMMU (3da0000.iommu) shares the GPU CX GDSC, so only this one
    powers CX down.

  The first open after the failed load returns always works, even when it
  comes right after six failed attempts spanning 3.3 s.

## Tried, did not change the first failure

| Release | Change | Result |
|---|---|---|
| 439 | GPU_CC_CB_CLK and SLEEP_CLK kept on | same (kept anyway, as stock) |
| 441 | HFI response timeout 10 s | no answer |
| 443 | stock's DCVS_DATA and GMU_SCALING tables | same 115/1713 |
| 444 | no GPU vote before the zap shader | GX stays off, GPU_SET times out |
| 445 | IFF/PCLX limits held back | CLX alone triggers it |
| 446 | stock-style GMU DCVS on the first boot (MIN/MAX perf index 4..7, no host votes) | error 101 line 669 `FmQuantizeAb`: needs the GMU's AB/DDR channel setup |
| 447 | a CLX warm-up GMU boot, forced off, before the real one | the real first vote still fails |
| 448 | stock's pre-start GMU setup: XOCLK throttle counter selects, VRB page in GENERAL_11, CX AHB timeout and AO counter seed, MINBW, THERMAL table | same |
| 449 | stock's bandwidth table word for word (12 DDR levels, AB 0, ACV bit only from level 6) and its per-level bus index | same; with 446's GMU DCVS, 101/669 again |
| 451 | boot the GMU again at once in the same open | fails 9 ms later |
| 452 | again after 50, 100, 200, 400, 800, 1600 ms | all fail |
| 453 | again after LLC activation, bus halt, a GPU_SET OOB | all fail; the OOB wedges the next boot |
| 454, 455 | full runtime power-down of the GPU device for 100 to 1600 ms, then hw_init again | all fail; the next open works |

## Next lead

What failed was the first GMU boot made inside msm's probe. Any open made
after that load had returned worked, however soon after. The difference we
could see was the display: it starts scanning out right after the failed
load, and stock boots its GMU after its display is up. It raises MMCX and MX,
and the DDR and LLCC bandwidth.

The decisive test, skipping the GPU load in msm's in-kernel client open so
that the first boot comes from Denial's open, passed on devices-573: that
boot succeeds. So the calibration depends on something the running display
provides. What is left is to isolate which display vote it needs (MX level,
MMCX, or the bus bandwidth) and vote it before the first GMU boot, so that
the GPU no longer depends on the display being up. Not yet re-run on
devices-573: the vkload sweep.
