# modelsim - compare driving models on your own drives (simlab, CPU)

Replays recorded comma video through any gen-12 driving model (ONNX vision + policy) exactly as the comma's modeld_v2
feeds it (parity vs the comma's own logged CD210 output: curvature corr 1.000, all outputs >= 0.997), then scores every
model per scenario against what really happened (gyro path, radar lead, your inputs) and against a lane-centre
reference (median of the models' confident lane lines).

Layout on simlab: /data/modelsim (= dellprox HDD /mnt/hdd/sickopilot/modelsim)
  models/<SHORT>/driving_{vision,policy}.onnx + bundle.json   fetch_onnx.py (GitHub LFS, refs from sunnypilot's catalogue)
  video/<route>--<seg>/{fcamera,ecamera}.hevc                fetch_video.sh on sdr (comma -> HDD, parked only)
  scan/, scenarios.json                                       scenarios.py <routes...>
  clips.json, clip_segments.txt                               select_clips.py [N per type]
  out/clips/<clip>_<MODEL|LOGGED|TRUTH>.npz                   batch.py [all] --workers 3   (~2 GB RAM per worker)
  out/metrics.json, out/report.md                             metrics.py, report.py
Tools: parity.py (harness vs logged), which_model.py (model that drove a route), frame_at.py (camera frame of a clip),
lanecheck.py (lane-centre sanity).
