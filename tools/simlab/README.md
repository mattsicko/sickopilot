# simlab scripts (LXC 106 on dellprox, /opt/scripts)

Copies of the scripts that run on simlab, kept here so they're versioned. simlab paths: /opt/sp (fork copy),
/data/logs (drive logs from commasync), /data/tracks (per-segment track cache), /data/out (results).

- `bendmem_build.py` — bend memory: gyro yaw rate / speed per 5 m cell x heading (steering fallback, GPS cross-check),
  median across passes -> bendmem.sqlite (pushed to the comma by commasync). `--exclude <route> --out <dir>` for
  leave-one-out tests, `--rebuild` to re-read every segment.
- `loo_batch.sh` / `run_sim.sh` / `sim_map.py` — leave-one-out back-road curve-speed safety test.
- `lead_events.py`, `sim_lead.py`, `sim_lead_syn.py` — approaches to slower cars: find them in logs, closed-loop replay
  with the real MPC (stock vs smooth approach), synthetic emergencies. Needs the MPC built: `build_mpc.sh`
  (acados libs fetched with `lfs_fetch.py`, exec-stack cleared with `clear_execstack.py`); run with
  LD_LIBRARY_PATH=/opt/sp/third_party/acados/x86_64/lib.
- `k_sources.py` — steering vs gyro vs GPS curvature comparison.
