# Lite3 time modes

The deployment has two explicit modes. Do not mix their services.

## Contents

- [Wired PTP](#wired-ptp)
- [Wireless source time](#wireless-source)
- [Inspect or change modes](#inspect-or-change-modes)

## `wired-ptp`

- PC: Chrony disciplines `CLOCK_REALTIME`; `lite3-phc2sys-pc` disciplines the
  Ethernet PHC; `lite3-ptp4l-pc` is the PTP grandmaster.
- Dog: `lite3-ptp4l` disciplines the dog PHC, bootstrap performs the only
  allowed system-clock step before sensors start, and `lite3-phc2sys` is
  slew-only at runtime.
- Sensor publication requires the peer clock to be qualified.
- Command freshness may compare synchronized system clocks.

## `wireless-source`

- PTP, phc2sys, bootstrap and monitor units are stopped and disabled on the
  hosts where they exist. Every wired-time unit also has a systemd unit
  condition tied to `/etc/lite3/wired-ptp.enabled`, preventing dependencies,
  dispatcher jobs or manual starts in wireless mode without interacting badly
  with the units' `Restart=` policies.
- Dog Chrony remains masked. Sensor fusion uses the dog source timeline, not
  network arrival time or absolute UTC.
- Camera and transfer services start independently of PTP bootstrap.
- Sensor publication requires only local source-time qualification.
- Command freshness uses session/sequence and the dog-local steady watchdog.

## Inspect or change modes

`/etc/lite3/time-mode` records the selected mode on each host. The mode scripts
are intentionally separate because each host has different services:

```bash
sudo scripts/time_modes/set_pc_time_mode.sh status
sudo scripts/time_modes/set_pc_time_mode.sh wired-ptp
sudo scripts/time_modes/set_pc_time_mode.sh wireless-source

# Run on the dog:
sudo scripts/time_modes/set_dog_time_mode.sh status
sudo scripts/time_modes/set_dog_time_mode.sh wired-ptp
sudo scripts/time_modes/set_dog_time_mode.sh wireless-source
```

Do not switch modes while the sensor gateway, RealSense or transfer service is
actively being used. Stop mapping/control first, switch both hosts, then start
the matching gateway configuration.
