import pickle, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
allr = pickle.load(open("/data/out/sim_lead.pkl", "rb"))
pick = {"000000af--13d4e6ed1a--13": "78 mph, car 14 mph slower", "00000096--41ccbabfc3--80": "63 mph, car 24 mph slower"}
fig, axes = plt.subplots(2, 1, figsize=(9, 9), dpi=110)
for ax, (seg, title) in zip(axes, pick.items()):
  rr = [r for r in allr if r[0]["seg"] == seg][0]
  ev, lg, mb, mn, b, n = rr
  for o, lab, c in ((b, "stock (now)", "#d62728"), (n, "smooth (new)", "#1f77b4")):
    tt = o[:, 0] - ev["t0"]
    ax.plot(tt, o[:, 1], color=c, lw=3, label=f"{lab}: hardest {o[:,1].min():+.2f} m/s²")
  ax.axhline(0, color="#888", lw=1)
  ok = np.isfinite(b[:, 3])
  for tq in (0, 4, 8, 12):
    k = np.argmin(abs(b[:, 0] - ev["t0"] - tq))
    if ok[k]: ax.annotate(f"car {b[k,3]:.0f} m ahead", (tq, 0.05), fontsize=9, color="#555", ha="center")
  ax.set_xlim(-4, 16)
  ax.set_xlabel("seconds (0 = car ahead detected closing)"); ax.set_ylabel("acceleration (m/s²)  — below 0 = braking")
  ax.set_title(f"Your drive: {title}"); ax.legend(loc="lower left"); ax.grid(alpha=0.3)
plt.tight_layout(); plt.savefig("/data/out/lead_compare.png")
print("ok")
