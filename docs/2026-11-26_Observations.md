# 2026-11-26 Observations: communication_constraints_violation while recording a bag

## Symptom

With the real FER driver active, starting `ros2 bag record` aborted the running motion:

```
libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
[FrankaMultiHardwareInterface]: Arm 'fer' is in an error state; commands are not reaching the robot.
```

The launch logs show it in 23 runs since 2026-10-13. Just before each abort the controller
manager reports overruns with hardware read/write times of 0.5–3.3 ms instead of a few µs.

## Cause

The robot's network packets were processed on core 0, together with almost everything else.

- All `eno1` interrupts (robot link, `nvethernet`, IRQs `eno1.vm0`–`vm4`) were delivered to
  core 0. So were the interrupts of the USB controller that carries the AX88179 USB Ethernet
  adapter to the laptop (192.168.50.x).
- On the PREEMPT_RT kernel these handlers run as threads `irq/<n>-eno1.vm` at SCHED_FIFO 50.
  Under load, network receive work moves to `ksoftirqd/0`, which runs at normal priority.
- Recording a bag loads core 0: DDS serialization and sending, disk writes, and with the bag
  on the laptop all recorded traffic through the USB adapter. Robot packets queue behind it,
  libfranka misses several 1 ms cycles in a row, and the robot aborts.

Pinning `ros2_control_node` to an isolated core alone did not help: the control thread was
isolated, but its packets were still handled on core 0.

## Fix

Move the `eno1` interrupts to isolated core 9 and raise their priority above the controller
manager (50), below libfranka's control thread (99):

```bash
for i in 163 164 165 166 167; do echo 9 | sudo tee /proc/irq/$i/smp_affinity_list; done
for p in $(pgrep 'irq/16[3-7]-eno1'); do sudo chrt -f -p 90 $p; done
```

Check:

```bash
grep eno1 /proc/interrupts                      # new interrupts count up in the CPU9 column
ps -eLo psr,cls,rtprio,comm | grep 'irq/.*eno1' # PSR 9, FF, 90
```

Confirmed on the real robot: with this setting, recording a bag no longer triggers the
violation.

**Not persistent.** Both settings are lost on reboot. The IRQ numbers (163–167) can also change
between boots or kernel updates; look them up by name (`grep eno1 /proc/interrupts`) rather
than relying on the numbers.

## Real-time layout on the robot Orin

| Core | Used for |
|------|----------|
| 0–7  | Everything else: system, MoveIt, behavior trees, world model, DDS of other nodes, USB |
| 8    | `ros2_control_node`, all threads (`prefix='taskset -c 8'` in `fer_real_ros2_control.launch.py`). Controller manager update thread FIFO 50, libfranka control thread FIFO 99 |
| 9    | `eno1` interrupt threads, FIFO 90 (runtime setting, see above) |
| 10–11 | Free |

- Cores 8–11 are isolated with `isolcpus=8-11` in the `real-time` entry of
  `/boot/extlinux/extlinux.conf` (kernel `5.15.148-rt-tegra`, PREEMPT_RT).
- `isolcpus` also disables load balancing between the isolated cores: `taskset -c 8-11` puts
  every thread on core 8. Pin to a single core per process or thread.
- Container limits for real-time scheduling are set in `docker/run_container.sh`
  (`--ulimit rtprio=99`, `--ulimit memlock=-1`, `--cap-add=sys_nice`).

## Open items

- Make the `eno1` interrupt setting persistent (systemd unit at boot that finds the IRQs by
  name).
- CPU frequency: governor is `schedutil`; `jetson_clocks` would fix the clocks and remove
  frequency-change jitter. Not tried yet.
- Optional: move the libfranka control thread to its own core so it no longer shares core 8 with
  the controller manager thread.
