# QB3rt fleet provisioning status

Generated 2026-10-15. "Fully provisioned" = stamped (serials pinned) +
`base-config.yml` converged + `update_project.sh` payload + convention
probe verified (baseline in `ansible/convention-results/`).

Units 1–15 were stamped under the legacy process before the current
ansible pipeline existed; their serial pinning is real but they still
need `base-config` + payload + probe to reach current standard.

| Unit | Net | Profile | Serials | base-config | Payload | Probe | Conventions | Notes |
|---:|---|---|---|---|---|---|---|---|
| 1  | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — `.2.101` on ROS_NET_5 (special-case — `.2.1` is the gateway; playbook var-shadowing bug fixed), ODD fallback; serials verified (rplidar→ttyUSB1, wave_rover→ttyUSB0); probe verified by eye (forward + CCW correct; IMU under threshold — probable flipped IMU-x, lidar delta decisive) |
| 2  | even | yes | re-pinned 2026-10-21 (hw swapped; serials re-captured) | done | done | done | `drive_inverted=true, lidar_yaw=π` | **fully provisioned** — ROS_NET_5 profile was stamp-deleted mid-process (WIFI_KEEP lacked it — fixed fleet-wide), recovered via serial + `nmcli connect`; `.2.2` on ROS_NET_5, EVEN fallback; probe verified by eye (weak IMU signal: launch/rotation under threshold, lidar + eyeball decisive); lidar rear-facing |
| 3  | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — verified by eye (weak IMU signal on its floor) |
| 4  | even | yes | none | no | no | no | — | profile only, never stamped |
| 5  | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — verified by eye; rover adapter was flapping on USB (re-seated), renesas fw added, lidar rear-facing |
| 6  | even | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — base-config + payload + ROS_NET_5 (`.2.6`, EVEN fallback created) 2026-10-21; probe verified by eye — IMU-x flipped vs body-x (probe wrote `true`, lidar delta showed motion toward nose obstacle; eyeball caught it, re-pulse forward under `false`) |
| 7  | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **⚠ DOWN 2026-12-18 — unit completely out of action** (see Pending fleet actions) — last known good: verified by eye (forward + CCW); original source of fleet `drive_inverted: true` default, but with current board mounting `false` is correct |
| 8  | even | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** |
| 9  | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — verified by eye (probe misclassified; lidar tracked a non-nose obstacle); shipped without `renesas_usb_fw.mem` — dead USB fixed |
| 10 | even | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — reference unit (SLAM/Nav2/YOLOE verified) |
| 11 | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — manual verify (battery issue, unit held): wheels forward under `false`; yaw from scan cluster at nose obstacle. Adapter serials re-captured (hardware swap) |
| 12 | even | yes | pinned | done | done | done | `drive_inverted=true, lidar_yaw=0` | **fully provisioned** — verified by eye; probe sensors under threshold (soft floor) but two backward pulses under `false` + forward under `true` were unambiguous |
| 13 | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — verified by eye; Wi-Fi radio was disabled (only dock ethernet); renesas fw was missing but ROM fallback kept USB alive |
| 14 | even | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — clean probe run; all pulses forward under `false`; nose object at raw +117° (rear hemisphere) → lidar rear-facing |
| 15 | odd  | yes | pinned (verified vs hardware 2026-10-21) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — provisioned over phone hotspot (`Brians iPhone` profile); `ROS_NET_5` staged at `.2.15` priority 20 — auto-migrates in range; ODD fallback; base-config full completion incl. https-time-sync; serials verified (rplidar→ttyUSB0, wave_rover→ttyUSB1); probe verified by eye — IMU-x flipped vs body-x; lidar rear-facing |
| 16 | even | yes | pinned | done | done | done | `drive_inverted=true, lidar_yaw=π` | **fully provisioned** — full-stack verified: eyeball + RF2O bidirectional + raw scan; lidar rear-facing; dead IMU healed by sensor-watch |
| 17 | odd  | yes | pinned | done | done | done | `drive_inverted=true, lidar_yaw=0` | **fully provisioned** — IMU-x flipped vs body-x |
| 18 | even | yes | pinned 2026-10-22 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — `.2.18` on ROS_NET_5, EVEN fallback; apt tree repaired via new role task; serials verified (rplidar→ttyUSB1, wave_rover→ttyUSB0); probe: linear pulse drove forward into the nose object (crashed it — eyeball confirms `false`); lidar yaw measured manually from standing scan (object at raw −177°) — rear-facing lidar |
| 19 | odd  | yes | pinned 2026-10-21 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — `.2.19` on ROS_NET_5, ODD fallback; stamp stranded it on ODD (fixed in `_stamp_on_device.sh`), recovered via UART; probe verified by eye — IMU-x flipped vs body-x (probe wrote `true`; eyeball + lidar delta → `false`, forward confirmed on carpet with stronger pulse) |
| 20 | even | yes | pinned 2026-10-22 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — `.2.20` on ROS_NET_5 (was DHCP `.2.209`), EVEN fallback; serials verified (rplidar→ttyUSB1, wave_rover→ttyUSB0); probe misclassified via flipped IMU-x (−0.38 dv during forward motion); eyeball: backward under `true`, forward under `false`; lidar yaw from side-bearing test (object at physical left read raw −90° → rear-facing; nose direction blocked by ~5 cm mast self-returns) |
| 21 | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — verified by eye; stale serial-TX commands replayed as multi-phase motion (bridge now writes non-blocking) |
| 22 | even | yes | pinned | done | done | done | `drive_inverted=true, lidar_yaw=0` | **fully provisioned** — board mounted backwards, conventions compensate. **2026-11-09: onboard wave_rover bridge died** — the CP2102N behind the driver board's `USB` port stopped enumerating (zero bus events, two hosts). Repaired with an external CH343 adapter (`1a86:55d4`, serial-less) wired to the host UART (GPIO18/19 path); udev rule on the unit edited to match VID:PID — **a re-stamp reverts it, see 22.conf note**. Bridge + motor pulse verified. |
| 23 | odd  | yes | pinned 2026-10-21 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — `.2.23` on ROS_NET_5, ODD fallback; apt tree repaired; serials verified (rplidar→ttyUSB1, wave_rover→ttyUSB0); probe verified by eye 2026-10-24 — forward under `false` on manual re-pulse; lidar front-facing (object at 0.40 m, raw −84°) |
| 24 | even | yes | pinned | done | done | done | `drive_inverted=true, lidar_yaw=0` | **fully provisioned** — verified by eye (weak IMU signal on carpet) |
| 25 | odd  | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=0` | **fully provisioned** — probe misclassified on a stray return (0.83 m vs the ~0.5 m obstacle) + likely flipped IMU-x; eyeball check caught it |
| 26 | even | yes | pinned 2026-10-24 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — `.2.26` on ROS_NET_5 (was DHCP `.2.173`), EVEN fallback; serials verified (rplidar→ttyUSB1, wave_rover→ttyUSB0); probe misclassified via flipped IMU-x (−0.37 dv during forward motion); eyeball: forward/CCW/backward → backward under `true`, forward under `false`; lidar yaw from mast-shadow inference (camera mast confirmed between lidar and nose → raw ±180° = nose → rear-facing; same signature as unit 20) |
| 27 | odd  | yes | pinned 2026-11-04 (first capture) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **⚠ DOWN 2026-12-18 — RB3 broken + wave rover base missing, unit out of service** (see Pending fleet actions) — last known good: provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.2, autoconnect re-enabled after stamp's ODD switch dropped it — recovered via UART); `ROS_NET_ODD` staged at `.1.27`; serials verified (rplidar→ttyUSB1, wave_rover→ttyUSB0); probe verified by eye (forward + CCW correct, verify pulse forward); lidar rear-facing |
| 28 | even | yes | pinned 2026-11-12 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.2; stamp's EVEN switch dropped it, self-healed via pre-armed rejoin timer — no UART needed); serials identified without unplugging — ttyUSB1 answered RPLIDAR GET_INFO (same port order as 20/26/27/29/30/32); `ROS_NET_EVEN` staged at `.2.28`, `ROS_NET_5` staged at `.2.28` prio 20 + DDS peer; probe verified by eye (forward + CCW + verify pulse forward); **IMU-x flipped vs body-x** (probe trusted lidar delta — accel −0.33 during forward motion); lidar rear-facing |
| 29 | odd  | yes | pinned 2026-11-06 (first capture — conf serials were blank) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.2; stamp's ODD switch dropped it, recovered via UART, autoconnect re-enabled); serials identified without unplugging — ttyUSB1 answered RPLIDAR GET_INFO (same port order as 20/26/27); `ROS_NET_ODD` staged at `.1.29`; probe verified by eye (forward + CCW + verify pulse forward); lidar rear-facing |
| 30 | even | yes | pinned 2026-11-06 (first capture — new conf created) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **⚠ DEGRADED 2026-12-18 — wave rover base missing, unit not drivable** (see Pending fleet actions) — last known good: provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.2; stamp's EVEN switch dropped it, recovered via UART, autoconnect re-enabled); serials identified without unplugging — ttyUSB1 answered RPLIDAR GET_INFO (same port order as 20/26/27/29); `ROS_NET_EVEN` staged at `.2.30`; probe verified by eye (forward + CCW + verify pulse forward; weak gyro +0.030 under +z — flagged, CCW confirmed by eye); lidar rear-facing |
| 31 | odd  | yes | pinned 2026-11-06 (first capture — new conf created) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.2; stamp's ODD switch dropped it, recovered via UART, autoconnect re-enabled); serials identified without unplugging — ttyUSB0 answered RPLIDAR GET_INFO (**opposite port order to 20/26/27/29**); `ROS_NET_ODD` staged at `.1.31`; probe verified by eye (forward + CCW + verify pulse forward; weak gyro +0.024 under +z — flagged, CCW confirmed by eye); lidar rear-facing; **⚠ DEGRADED 2026-11-24 — base not drivable, suspected short damage** (see Pending fleet actions) |
| 32 | even | yes | pinned 2026-11-10 (first capture — new conf created) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.2; stamp's EVEN switch dropped it, **self-healed via a pre-armed rejoin timer — no UART needed**); serials identified without unplugging — ttyUSB1 answered RPLIDAR GET_INFO (same port order as 20/26/27/29/30); `ROS_NET_EVEN` staged at `.2.32`, `ROS_NET_5` staged at `.2.32` prio 20 + DDS peer; unit rebooted mid-probe (probable power jostle when floored — watch the battery connector); probe verified by eye (forward + CCW + verify pulse forward; weak gyro +0.036 under +z — flagged, CCW confirmed by eye); lidar rear-facing |
| 33 | odd  | yes | pinned 2026-11-12 (first capture — new conf created) | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — provisioned entirely over phone hotspot (`Brians iPhone` at 172.20.10.3; stamp's ODD switch dropped it, self-healed via pre-armed rejoin timer — no UART needed); serials identified without unplugging — ttyUSB0 answered RPLIDAR GET_INFO (**opposite port order to 20/26/27/29/30/32**, same as 31); `ROS_NET_ODD` staged at `.1.33`, `ROS_NET_5` staged at `.2.33` prio 20 + DDS peer; probe verified by eye (forward + CCW + verify pulse forward; healthy gyro +0.138 under +z); lidar rear-facing |
| 34 | even | yes | pinned 2026-11-24 (first capture — new conf created) | done 2026-11-24 | done | done 2026-11-24 | `drive_inverted=false, lidar_yaw=π` | **fully provisioned except ROS_NET_5 staging (2026-11-24)** — provisioned over phone hotspot (`Brians iPhone` at 172.20.10.2; stamp's EVEN switch dropped it, self-healed via pre-armed 60s rejoin timer — no UART needed; still on the hotspot, `ROS_NET_EVEN` staged at `.2.34`, `ROS_NET_5` not staged); serials identified without unplugging — ttyUSB0 answered RPLIDAR GET_INFO (same port order as 31/33, **opposite to 20/26/27/29/30/32**); wlan0 MAC `f0:74:e4:82:00:bc`; base-config run over the hotspot (`-e ansible_host=172.20.10.2`; 70 ok / 0 failed) — power save off, https-time-sync bootstrapped (clock corrected from Sep 2026), qb3rt-up/down/status + sensor-watch installed; added to `ansible/inventory/hosts.ini` at `.2.34`; probe verified by eye (forward + CCW; verify pulse forward; weak gyro +0.045 under +z — flagged, CCW confirmed by eye); lidar rear-facing; **TODO:** `ROS_NET_5` staging + DDS peer (`wifi-ros-net-5.yml`) |
| 42 | even | yes | pinned | done | done | done | `drive_inverted=false, lidar_yaw=π` | **fully provisioned** — golden sample / dev target (domain 42); serials captured + stamped same day; IMU-x flipped vs body-x (probe trusted lidar delta); lidar rear-facing |

## Pending fleet actions

- **Compressed-camera republish payload** — `perception.launch.py` gained an
  `image_transport republish` node (`/image_raw/compressed`, arg
  `enable_compressed` default true) on 2026-10-17. Deployed and verified on
  units 7 and 42 only; the other 15 provisioned units need a payload rerun
  (`deploy/update_project.sh --host ubuntu@192.168.2.<N>`) when next online.
- **Unit 31 — Wave Rover USB link down after a short (2026-11-24)** — the robot
  shorted earlier that day. Health check over the phone hotspot (`172.20.10.3`,
  read-only; wlan0 MAC `f0:74:e4:82:03:3f` matches `units/31.conf`):
  - **RB3 itself is OK:** boots, load ~0, 43–44 °C, root disk 13% used, no
    filesystem/I/O errors, WiFi −16 to −28 dBm with 0% loss. journald reported an
    unclean shutdown on boot (consistent with power loss; clock is unreliable so it
    can't be tied to the short). WiFi power save is on (`iw dev wlan0 get power_save`).
  - **Lidar OK at USB level:** CP2102N `f0a5c491…` (= `USB_RPLIDAR_SERIAL`) enumerates
    as `ttyUSB0` / `/dev/rplidar`. Not functionally tested (no `GET_INFO`).
  - **Wave Rover not on the USB bus:** `USB_WAVE_ROVER_SERIAL=a04841093e7fef11…`
    absent, so `/dev/wave_rover` does not exist and the base cannot be driven.
    Before the cable was moved, hub port `1-1-port2` logged `attempt power cycle` /
    `unable to enumerate USB device` every ~5 min; after moving it, no device appears
    on any port and those errors stopped.
  - **The ESP32 driver board is alive:** its `UGV` AP is broadcasting (BSSID
    `D0:EF:76:0C:5F:F1`, strong signal) and the board's OLED shows `ST: OFF` (meaning
    not confirmed — probably WiFi station mode off, which is normal over serial). So
    the fault looks confined to the USB-UART path (cable, connector, or the board's
    CP2102N), not the whole driver board. Motors/encoders/IMU on the board untested.
  - **Not verified:** whether the cable is data-capable, whether the board's USB
    bridge works at all, and whether the stack/lidar/IMU run (`qb3rt-stack-exec` was
    not started; no motion commands were sent).
  - **Next:** plug the rover's USB cable into the workstation and look for
    `10c4:ea60` with serial `a04841093e7fef11a9871e1cedd322a4`; try a known-data cable;
    inspect the driver board's USB connector/CP2102N area and the battery connector.
    If the bridge is dead, replace the board and update `USB_WAVE_ROVER_SERIAL` in
    `units/31.conf` and the udev rule. Mark unit 31 as not drivable until then.
  - Side findings on this unit: `/var/persist` fails to mount (no `persist`
    label — unknown whether pre-existing), and `https-time-sync` fails on the
    hotspot (clock reads Jul 28).
- **Unit 27 — RB3 broken + wave rover base missing, unit out of service
  (2026-12-18)** — the board was reflashed in an attempt to recover it, but
  still shows no signs of life: no UART console response on the bench and no
  `Brians iPhone` hotspot join (the reflashed-image profile should
  autoconnect). The wave rover base is no longer on the unit — whereabouts
  unconfirmed (possibly cannibalized). What remains is the mast/sensor stack.
  - **Next:** needs a working RB3 *and* a WAVE ROVER chassis to come back.
    On a replacement board + base: flash the golden image, recapture
    `USB_WAVE_ROVER_SERIAL` for the new chassis adapter
    (`read_serials.sh --unit 27 --assign --write`), `stamp_unit.sh --unit 27`,
    `base-config.yml`, `update_project.sh --unit 27`, then the convention
    probe. Prior conventions on record (`drive_inverted=false, lidar_yaw=π`,
    `ansible/convention-results/qb3rt-27.yaml`) are a starting guess only —
    a new base may differ. Mark unit 27 as down until then.
- **Unit 30 — wave rover base missing, unit not drivable (2026-12-18)** —
  the base is off the unit entirely (first reported as broken, now confirmed
  absent — whereabouts unconfirmed, possibly cannibalized). RB3 believed OK;
  mast/sensor stack intact. `USB_WAVE_ROVER_SERIAL` in `units/30.conf`
  describes the missing base's adapter — update it when a replacement lands.
  - **Next:** fit a WAVE ROVER chassis, then recapture serials
    (`read_serials.sh --unit 30 --assign --write`), `stamp_unit.sh --unit 30`
    for the new udev rule, and rerun the convention probe — a new base means
    new `drive_inverted`/`lidar_yaw` measurements. Mark unit 30 as not
    drivable until then.
- **Unit 7 — completely out of action (2026-12-18)** — reported on the bench;
  failure mode not yet characterized (board, base, or power all unknown).
  Notably the only unit running the LLM agent stack (`[qb3rt_agent]` in
  inventory) — agent-stack work has no fleet target while it's down.
  - **First diagnostic:** power + UART console on the bench. If the board
    boots, check the hotspot/`ROS_NET_*` join, then `qb3rt-preflight`
    (CP2102N `e4c4c512c2d9ef11985a4f3dc8728757` for the rover,
    `7c01dbe6f173ef1185bbd08c8fcc3fa0` for the lidar). Mark unit 7 as down
    until triaged.

## Network layout (2026-10-17)

- **All 17 provisioned units are on ROS_NET_5** at `192.168.2.<unit#>` —
  profile `ROS_NET_5` (priority 20, static IP, gw 192.168.2.1) pushed via
  `playbooks/wifi-ros-net-5.yml` and switched fleet-wide (`switch_now=true`).
  Inventory `ansible_host`s now reflect the .2 addresses.
- **Fallbacks**: each unit's dedicated net stays autoconnect at priority 10 —
  evens on ROS_NET_EVEN (same .2.x fabric as ROS_NET_5), odds on ROS_NET_ODD
  at their original `192.168.1.<id>` statics. ROS_NET_ODD's AP now DHCPs on
  192.168.3.0/24 but .1.x still works at L2 — to reach a fallen-back odd
  unit, join ROS_NET_ODD and add a .1 alias:
  `nmcli device modify wlp4s0 +ipv4.addresses 192.168.1.175/24`.
- **Unit 1 exception**: `192.168.2.1` is the ROS_NET_5 gateway, so its
  ROS_NET_5 address is `192.168.2.101` (host var `ros_net_5_static_ip` in
  inventory).
- **DDS peer**: `/etc/qb3rt/dds_peer_ros_net_5` = `192.168.2.175` (laptop's
  ROS_NET_5 DHCP lease) written on all 17 units. If the laptop's lease
  changes, re-run `wifi-ros-net-5.yml -e ros_net_5_laptop_ip=<new>` — or
  reserve the laptop's IP on the AP.

## Fleet-wide known issues

- **No WAN on ROS_NET_EVEN or ROS_NET_ODD** — `https-time-sync` fails on
  every unit; clocks drift ~2 weeks stale and must be set manually (or a
  local NTP/chrony peer configured). TLS and DDS time alignment suffer.
- **`drive_inverted` is mostly `false`** (true: 2, 12, 16, 17, 22, 24; false:
  1, 3, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 19, 21, 25, 42). Fleet default in `wave_rover_bridge.yaml` is now
  `false`; the eyeball verify step in the probe is still not optional —
  lidar delta has misread non-nose obstacles (unit 9) and IMU-x sign is
  not fleet-consistent (unit 17).
- **Missing `renesas_usb_fw.mem` = dead USB bus** — unit 9's image lacked
  the Renesas uPD720201 host-controller firmware; no ttyUSB devices at
  all. Fixed by installing the blob + PCI rebind; `qb3rt_base` now stages
  `renesas_usb_fw.mem` fleet-wide. If a unit shows zero `/dev/ttyUSB*`,
  check `dmesg | grep renesas` first.
- **Units 6, 17, 19, 20, 26, 28 and 42 have IMU-x flipped vs body-x** — IMU accel sign is not a
  reliable forward indicator fleet-wide; the probe's lidar-range delta is
  the primary discriminant for exactly this reason.
- **Carpet/high-friction floors** produce sub-threshold motion in the
  probe pulse — classification then falls back to IMU which may read the
  wrong sign. Verify by eye on soft floors.
