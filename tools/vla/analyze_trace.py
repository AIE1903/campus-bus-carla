import json, statistics as st
recs = [json.loads(l) for l in open("/opt/vla/eval_out/agent_trace.jsonl")]
print("条数:", len(recs))
def show(r):
    pl = r.get("plan_last")
    print("step=%4d speed=%.2f thr=%.2f brk=%.2f steer=%+.2f plan_last=%s"
          % (r["step"], r["speed"], r["throttle"], r["brake"], r["steer"], pl))
for r in recs[:5]:
    show(r)
print("...")
for r in recs[-5:]:
    show(r)
speeds = [r["speed"] for r in recs]
thr = [r["throttle"] for r in recs]
brk = [r["brake"] for r in recs]
print("speed min/med/max: %.2f / %.2f / %.2f" % (min(speeds), st.median(speeds), max(speeds)))
print("throttle med=%.2f  brake med=%.2f  brake>0 steps=%d" % (st.median(thr), st.median(brk), sum(1 for b in brk if b > 0)))
ys = [r["plan_last"][1] for r in recs if r.get("plan_last")]
xs = [r["plan_last"][0] for r in recs if r.get("plan_last")]
print("plan_last y min/med/max: %.2f / %.2f / %.2f" % (min(ys), st.median(ys), max(ys)))
print("plan_last x min/med/max: %.2f / %.2f / %.2f" % (min(xs), st.median(xs), max(xs)))
