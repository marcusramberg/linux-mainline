.. SPDX-License-Identifier: GPL-2.0-only

=====================================
Samsung Exynos Modem 5300/5400 driver
=====================================

The s5xxx_modem driver supports the Samsung Exynos Modem 5300 and 5400, which
are connected over PCIe in phones with the Google Tensor SoCs. It boots the
modem, and boots it again after a crash. It does not implement any of the
control protocols, which is the job of a user space application like
ModemManager.

Firmware
========
The modem has no storage. Besides the image that the devicetree names, the driver
loads these files from ``google/s5300/`` or ``google/s5400/``. Most of them
depend on the board or on the device.

``handover.bin``
  64 bytes with the identifiers of the board, which the firmware uses to select
  its configuration. The IMEIs of the device can follow them, as two strings of
  16 bytes each that are padded with zeros, the second of which is empty if the
  device has one IMEI. Without them the driver takes the IMEIs from the
  properties ``imei1`` and ``imei2`` of the devicetree node ``/chosen/config``,
  which only the bootloader of the phone adds.

``rf_cfg.bin`` (5400 only)
  configuration of the RF part

``efs/nv_normal.bin`` and ``efs/nv_protected.bin``
  settings and calibration of the device

``persist/modem/cpsha``
  signature of the IMEIs

``replay_region.bin`` (optional)
  state of the firmware from an earlier boot

``kepler.bin`` (optional)
  firmware of the GNSS receiver

``kepler_config.bin`` (optional)
  configuration of the GNSS receiver, which replaces the one in ``kepler.bin``

Control ports
=============
The driver creates these WWAN ports:

- ``at0``: AT commands
- ``sit0`` and ``sit1``: the main control protocol, for each of the SIM cards
- ``rfs0``: the modem reads and writes files of the host
- ``oem0`` to ``oem3``: protocols of the phone's vendor
- ``gnss0`` and ``gnss1``: control and assistance data of the GNSS receiver

A read returns one message, and a write sends one.

The modem asks for its configuration on some of the ports only once. The driver
waits up to two seconds for an application to open one of the ``sit`` ports
before it lets the modem continue to boot.

Network interfaces
==================
There can be up to 30 network interfaces with raw IP packets. The link ID is the
number of the PDP context minus one. The interface with link ID 0 always exists.
Others can be created with the ip tool::

  ip link add dev wwan0.1 parentdev wwan0 type wwan linkid 1

Tracing
=======
The trace events ``s5xxx:s5xxx_tx`` and ``s5xxx:s5xxx_rx`` have the messages of all
control ports.
