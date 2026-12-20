=========================
NXP SNxxx NCI driver UAPI
=========================

The NXP SNxxx NCI driver exposes a character device (``/dev/nq-nci``) with
the legacy Android HAL ioctl interface defined in
``include/uapi/linux/nfc/nfcinfo.h`` and
``include/uapi/linux/nfc/sn_uapi.h``.

The ioctl magic value is ``0xE9`` (``NFCC_MAGIC``, also exposed as
``NFC_MAGIC`` for the Android HAL). The command encodings and numbers are
inherited from the vendor driver and must be kept for compatibility with
existing userspace.

Legacy ioctl argument conventions
=================================

The historical Android HAL commands use ``_IOW()`` or ``_IOR()`` encoding
even where the driver does not copy a 32-bit value from or to userspace.
For ``NFC_SET_PWR``, ``ESE_SET_PWR``, ``ESE_GET_PWR`` and
``NFC_SET_RESET_READ_PENDING`` the third ioctl argument is an immediate
integer value, not a pointer. ``ESE_GET_PWR`` returns the power state
directly from ``ioctl()``.

``NFC_GET_GPIO_STATUS`` copies one ``__u32`` GPIO status word to the
userspace pointer passed as the third argument.

``NFCC_GET_INFO`` uses the historical ``_IOW()`` encoding, ignores its
argument and returns the ``union nqx_uinfo`` value directly as the
``ioctl()`` return value. New userspace interfaces must not use this
convention.

.. c:macro:: NFCC_GET_INFO

   Return the controller ``union nqx_uinfo`` information word. The
   command number is ``_IOW(NFCC_MAGIC, 0x09, __u32)``.

``NFC_SECURE_ZONE`` is reserved for the vendor secure-peripheral feature.
It is only handled when the driver is built with
``NFC_SECURE_PERIPHERAL_ENABLED``; otherwise it returns
``-ENOIOCTLCMD``.

ESE cold reset
==============

.. c:macro:: ESE_COLD_RESET

   Request an eSE cold-reset operation. The argument is a pointer to
   ``struct ese_ioctl_arg``::

       struct ese_ioctl_arg {
           __aligned_u64 buf;
           __u32 buf_size;
           __u8 type;
           __u8 reserved[3];
       };

   ``buf`` points to ``struct ese_cold_reset_arg``, ``buf_size`` must be
   ``sizeof(struct ese_cold_reset_arg)``, ``type`` must be
   ``ESE_ARG_TYPE_COLD_RESET`` and ``reserved`` must be zero. The command
   number uses the historical ``_IOWR()`` encoding even though no data is
   copied back to userspace; the result is returned directly by
   ``ioctl()``.

   ::

       struct ese_cold_reset_arg {
           __u8 src;
           __u8 sub_cmd;
           __u16 rfu;
       };

   ``src`` is one of ``enum ese_cold_reset_origin``, ``sub_cmd`` is one
   of ``enum ese_cold_reset_sub_cmd`` and ``rfu`` must be zero.

Fingerprint
===========

The FPC 1540 fingerprint driver does not add a UAPI header or ioctl
interface; it exposes the vendor FPC HAL sysfs ABI.
