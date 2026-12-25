# Barbet fingerprint sensor

The Pixel 5a's rear fingerprint reader is an FPC1020-family sensor whose
SPI bus TrustZone owns. Linux never touches the sensor's bus: it resets the
module, waits for its interrupt, and relays command frames between one
userspace worker and the `fpctzappfingerprint` trusted application.

## Kernel side

`drivers/misc/fpc-qsee.c` binds to the `fpc,fpc1020` node in the barbet
device tree (reset on GPIO 16, interrupt on GPIO 112, the phone's own
`fpctzappfingerprint.mbn` as firmware) and:

- loads and starts the trusted application through QSEECOM
  (`qcom_scm_qseecom_app_start()`); the image must come from the
  QSEECOM heap, which the device tree reserves and hands to the SCM as a
  region named `qseecom` (`memory-region-names`),
- registers the TA's two host services with
  `qcom_scm_qseecom_listener_register()`: the plain file service (ID
  `0xa`, 20 KiB) and the GlobalPlatform secure-file service (ID `0x7000`,
  504 KiB) that carries the template database. The GPFS buffer is
  allocated first so it starts at the 1 MiB-aligned pool base: TZ accepts
  the registration anywhere, but the TA's secure-file layer fails every
  store and load (`-6`, no request sent) unless the buffer is there.
  Every call into the TA, its start included, passes the driver's listener
  callback, so a file request made while a call runs goes to the listener
  node,
- exposes two misc devices:
  - `/dev/fpc_qsee`: the TAC command channel: send a frame to the TA,
    plus ioctls to pulse reset and wait for the sensor interrupt,
  - `/dev/fpc_qsee_listener`: one file-service request at a time; the
    worker reads it, answers, and the TA call continues.

The only SCM addition is the application start and shutdown; the listener
calls are the ones `/dev/qseecom_app` already uses. The tzmem pool only
grows to cover a trusted-application image on a device whose SCM node
names a `qseecom` region; every other QSEECOM user keeps its current pool.

## keymaster64

The enrollment commit needs an authentication token from Gatekeeper,
which runs inside keymaster64; the bootloader loads it. Userspace reaches
it, and serves its RPMB listener (`0x2000`), through the generic
`/dev/qseecom_app` (`CONFIG_QCOM_QSEECOM_APP`), as on the other QSEECOM
phones. No barbet-specific kernel code is involved.

## Userspace

The worker behind `/dev/fpc_qsee*`, the Gatekeeper backend and the
libfprint entry live in Phonewave (`services/fingerprint`).

## Testing

Boot a kernel with `CONFIG_FPC_QSEE` and `CONFIG_QCOM_QSEECOM_APP` and the
phonewave image, then check:

- `dmesg | grep fpc`: the driver probes, prints the TA build info, and
  `... started, app id N`; no `listener` warnings.
- `/dev/fpc_qsee`, `/dev/fpc_qsee_listener` and `/dev/qseecom_app` exist.
- The phonewave worker opens both nodes; fprintd lists the device.
- Touching the sensor raises the interrupt; the worker captures frames.
- The TA stores and reloads its template database through `0x7000`.
- Enroll a finger, reboot, and unlock with it.
