# sickopilot

sickopilot = Matt's customized sunnypilot (github.com/mattsicko/sickopilot, branch `sickopilot`).

## Local changes

Based on sunnypilot `sync-20251218-tici` @ 5ac1602 (0.10.3), for a **comma 3** in a Toyota RAV4 TSS2.
Newer sunnypilot releases dropped comma 3 support (AR0231 camera driver, STM32F4 panda), so this branch stays on 0.10.3.

| # | Change | Files | Off switch |
|---|--------|-------|------------|
| 1 | MADS border colours in the raylib UI (lateral-only = cyan, long-only = purple) | `selfdrive/ui/ui_state.py`, `selfdrive/ui/onroad/augmented_road_view.py` | — |
| 2 | True (GPS) speed + planner set speed in the HUD (÷1.0113) | `selfdrive/ui/onroad/hud_renderer.py` | factor in `/data/panda_fw/true_speed_factor` |
| 3 | NNLC: restore 0.10.1 constant torque PID gains (kp 1.0, ki 0.3) — 0.10.3 double-counts low-speed gain | `selfdrive/controls/lib/latcontrol_torque.py` | `rm /data/panda_fw/nnlc_legacy_pid` |
| 4 | Matt Menu (quick settings: all working settings in one place) | `selfdrive/ui/sunnypilot/layouts/settings/quick.py`, `settings.py` | — |
| 5 | Offline navigation: navd (Valhalla + SQLite geocoder, phone page :8082), split-screen map, Navigation panel | `sunnypilot/navd/`, `selfdrive/ui/sunnypilot/onroad/nav_map.py`, `.../settings/navigation.py`, `selfdrive/ui/layouts/main.py`, `selfdrive/ui/sunnypilot/ui_state.py`, `system/manager/process_config.py` | navd runs only if `/data/nav/valhalla.json` exists; map: `/data/panda_fw/nav_map_enabled` |
| 7 | Display name "sickopilot" (home screen + every translated UI string; internal names stay sunnypilot) | `system/ui/lib/multilang.py`, `selfdrive/ui/layouts/home.py` | - |
| 8 | sunnylink removed: its 5 services never start, UI stops polling its servers, panel hidden (code kept, re-enable via SICKOPILOT_DISABLED in process_config.py) | `system/manager/process_config.py`, `selfdrive/ui/sunnypilot/ui_state.py`, `.../settings/settings.py` | - |
| 9 | No crash reports to sunnypilot (Sentry off; crashes still logged on the device). Nothing is sent to sunnypilot servers; comma.ai uploads unchanged | `system/sentry.py` | set env SICKOPILOT_SENTRY=1 to re-enable |
| 6 | Panda: use the 0.10.1 F4 firmware (branch firmware hangs once car CAN starts) | `panda` submodule → mattsicko/panda | — (pending) |

Not in git (device/data state, re-apply after AGNOS updates):
- NVMe line in `/etc/fstab`: `/dev/nvme0n1 /data/media auto discard,nosuid,nodev,nofail,x-systemd.device-timeout=5s 0 0`
- Restored learned torque (`LiveTorqueParameters`) — params, not code.
- Nav data in `/data/nav` (built on the home server with `tools/nav_build/`).

`tools/nav_build/` = data build + install scripts, `tools/scripts/` = drive analysis.

## 10. Matt Menu is the settings menu (2026-12-03)
The settings sidebar is the Matt Menu: General, Steering (sub-pages Lane Change & Blinker, Torque Tuning), Cruise (sub-page Speed Limit),
Navigation (+ map on/off), Display, Recording (sub-page Firehose), then stock Device, Network, Vehicle, Models, Maps (OSM), Software, Developer.
Removed: Toggles (all of it now in sections, with the stock Experimental Mode confirmation, longitudinal check and restart-locks ported),
Firehose as its own page, and the empty Steering/Cruise/Visuals/Display/Trips stubs. Jumps to removed pages redirect (Toggles -> General,
Firehose -> Recording > Firehose). Settings open on General. Duplicate copyparty toggle removed from Developer.

## 11. Driving-screen extras ported from sunnypilot v2026.002.004 (2026-12-03)
sunnypilot's 2026 releases don't run on the comma 3, so these were ported by hand (Matt Menu > Display):
blind-spot warnings + turn-signal arrows, standstill timer (also shows the green-light / lead-departure circle when those
alerts fire), road name (needs OSM data), hide speedometer, steering arc, acceleration bar, lead-car info, rainbow path,
and Display > Screen & Brightness (onroad brightness/screen off after a delay, settings auto-close).
Road name / steering arc / acceleration bar have no param key in this build -> flag files road_name, steering_arc,
accel_bar in /data/panda_fw. ChevronInfo is written as 0 (off) if unset (stock default would be All).
Every extra is wrapped so a failure disables only that extra. Also: gui_app.texture(flip_x=), mici TorqueBar updated to the
2026 version (scale/always args), Developer UI buttons fixed (Off/Right/Bottom/Right+Bottom; Bottom was missing).
Not ported: post-blinker delay, torque tune presets, camera offset, Plan+ / lateral maneuver mode, Toyota SNG hack.

## 12. Lead-car speed badge (2026-12-03)
Lead Car Info defaults to Speed (written as 2 when unset). Label redesigned for reading while driving: 80 px bold number +
small unit on a dark rounded badge with a light outline (was 40 px white text with a thin shadow). Lead speed shown in true
speed (divided by TRUE_SPEED_FACTOR) to match the corrected speedometer.

## 13. Adjacent-lane speeds + red when slower (2026-12-03)
Display only. adjacent_leads.py reads raw radar tracks (liveTracks, added to the UI SubMaster) + model lane lines and badges
the nearest moving (>2 m/s, 4-90 m) target in each neighbouring lane (own lane line to 1.1 lane widths beyond), smaller badge
above the car. Any speed badge (lead or adjacent) turns red when that car is >1 mph slower than you (hysteresis 0.45 mph).
On by default; Matt Menu > Display > Adjacent Lane Speeds (inverted flag file adjacent_speeds_off). Fails closed per session.
Needs TSS2 radar tracks on the RAV4 - verify liveTracks has points on the first drive.

## 14. Panda firmware pin now in git (2026-12-03)
The panda submodule points at github.com/mattsicko/panda branch sickopilot (6823073): ships the known-good comma 3 F4
firmware from sunnypilot staging-tici 1f7233cb (sig 1eb681e4..., same file as /data/panda_fw/panda_f4_sp0.10.1.bin.signed)
and constants.py F4 app_fn points at it. The /data/panda_fw constants.py hand patch is no longer needed after the switch.

## 15. Magnifier search buttons (2026-12-03)
Round magnifying-glass button on the home header and on the driving screen (left of the experimental-mode button).
Tap -> Settings > Navigation with the destination keyboard already up. Enabled only when parked/stopped (<0.5 m/s),
dimmed while moving. From the driving screen, picking GO returns to the driving view. nav_search.py (button + handler);
MainLayout registers the handler; HudRendererSP.user_interacting includes it so taps do not toggle the sidebar.

## 16. Learned curve speed (2026-12-03)
sunnypilot/selfdrive/controls/lib/smart_cruise_control/curve_learned.py. Flag file curve_learned (Matt Menu > Cruise, under SCC-Vision):
replaces SCC-V target. Capacity = lateral accel at full torque, learned per speed band from torqueState (|actualLateralAccel|/|output| at
output>=0.45), seeded from torqued latAccelFactor, saved to FLAG_DIR/curve_capacity.json. Slows only if the model curve ahead needs
>85% of capacity, with a 1.0 m/s^2 braking profile, and only if seen 4 frames running. Flag off = shadow: cloudlog event curve_learned
whenever either controller limits. plannerd now subscribes to liveTorqueParameters.

## 17. tici branch check (2026-12-03)
system/version.py: channel names starting with sickopilot count as tici (otherwise Offroad_TiciSupport blocks onroad on the comma 3).

## 18. Gas/brake strip uses the car's real readings (2026-12-05)
`sunnypilot/selfdrive/car/pedal_readings.py` (called from `selfdrive/car/card.py`, display only, dropped on any error) reads
0x2C1 (gas pedal %, actual engine torque; Toyota checksum checked) and 0x226 (driver brake pressure, brakes-applied flag) straight
from CAN (opendbc untouched) into new `carStateSP` fields (`cereal/custom.capnp`: pedalDataValid, pedalGas, pedalBrakePressure,
engineTorque, brakesApplied). The strip (`selfdrive/ui/sunnypilot/onroad/rocket_fuel.py`) now fills from the bottom:
foot = bright (brake pressure / gas %), cruise = dim (brakes-applied flag + measured decel / actual engine torque), coast = blue.
The brake pressure sensor is pedal-side: it reads 0 when cruise brakes, hence the flag. Falls back to the old request-based
logic if the readings are missing. Verified on drive b5: decode matches opendbc on 5999 frames; ~4 us per card cycle.
