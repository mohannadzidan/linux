# CPU frequency and voltage scaling for the Xiaomi Redmi Note 5 Pro (whyred)

An experimental, whyred-only addition on top of `v7.2.15-sdm660` of
[sdm660-mainline/linux](https://github.com/sdm660-mainline/linux). It drives the
SDM636 OSM and CPRh hardware, so cpufreq changes both the CPU clock and the CPU
voltage.

| Cluster | Speeds (MHz) | Voltage range |
|---|---|---|
| Power | 600, 633.6, 902.4, 1113.6, 1401.6, 1536, 1612.8 | 636 to 896 mV |
| Performance | 600, 1113.6, 1401.6, 1747.2, 1804.8 | 724 to 896 mV |

## Warning

**This code controls CPU voltages. Use it at your own risk.**

- The voltages were computed from the fuses of **one** phone. The driver checks
  only the speed bin (3). Another phone of the same bin may need different
  voltages, which can cause crashes, hangs or silent data corruption.
- It is not meant for any other device, including other SDM636/660 phones.
- The built-in voltage monitor reacts after the fact; it cannot prevent a wrong
  voltage.

## Not done

- No CPR closed loop (live voltage tuning), no temperature margins, no ACD and
  no LMh setup, all of which the vendor kernel has.
- One PMIC rail (S2) refuses the extra upper voltage limit.
- Suspend and resume have not been tested.
- Not suitable for upstream: tables, voltages and some register addresses are in
  the driver, and the compatible string is a local one
  (`local,sdm636-whyred-cpu-osm-fixed-voltage`; the "fixed-voltage" part of the
  name is historical).

## Thermal

The device tree raises the CPU passive (throttling) trip points from 70 to
80 degrees C. The 110 degrees C critical trip points are unchanged.

## Tested

On one phone (tianma panel, postmarketOS edge, headless): clock speeds measured
with the CPU cycle counter, rail voltages read from the PMIC, short (about five
minute) stress tests and a throttling test, and installed use since December
2026. No long-term testing.

## Building

Enable `CONFIG_CLK_CPU_OSM_WHYRED=y` on top of the sdm660 configuration. If you
install the kernel under its own release name (set `CONFIG_LOCALVERSION`),
install its modules too and run `depmod <release>` on the phone: a build
container with BusyBox `depmod` writes empty index files for compressed modules.

Keep a copy of your original boot partition, and make sure you can reach
fastboot with the buttons, before flashing anything.

## Related

[sdm660-mainline/linux#239](https://github.com/sdm660-mainline/linux/pull/239)
adds an OSM driver for the whole SDM660 family. Both drivers use the same
hardware, so only one can be enabled.
