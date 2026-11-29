import json, sys, math
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
S=sys.argv[1]
out={}
for name,title in (("straight","Straight: 500 mm at 200 mm/s"),("square","Square tour: 4 x (400 mm at 200 mm/s, then 90 degree pivot at 150 mm/s)")):
    fig,axes=plt.subplots(2,1,figsize=(12,7.4),sharex=True,sharey=True)
    for ax,(d,lab) in zip(axes,((S+"/tour",  "Before tuning (100 Hz loop)"),(S+"/tour019","After tuning (200 Hz loop, ticket 019)"))):
        r=json.load(open(f"{d}/{name}.json")); f=r["fast"]
        t=[x[0] for x in f]
        ax.plot(t,[x[3] for x in f],"--",color="#1f6fb2",lw=1.2,label="left commanded")
        ax.plot(t,[x[4] for x in f],"--",color="#c8501e",lw=1.2,label="right commanded")
        ax.plot(t,[x[1] for x in f],color="#1f6fb2",lw=1.8,label="left measured")
        ax.plot(t,[x[2] for x in f],color="#c8501e",lw=1.8,label="right measured")
        ax.axhline(0,color="#444",lw=.6); ax.grid(alpha=.3); ax.set_ylabel("wheel speed, mm/s"); ax.set_title(lab,loc="left",fontsize=11)
        pk=max(max(x[1],x[2]) for x in f); mn=min(min(x[1],x[2]) for x in f)
        # worst overshoot relative to commanded magnitude at that sample's cruise
        ov=max(max(abs(x[1])-max(abs(y[3]) for y in f if abs(y[0]-x[0])<0.3), abs(x[2])-max(abs(y[4]) for y in f if abs(y[0]-x[0])<0.3)) for x in f)
        fin=r["final"]
        out[(name,lab[:6])]=dict(peak=pk,low=mn,over=ov,x=fin["x"]*1000,y=fin["y"]*1000,yaw=math.degrees(fin["yaw"]),reasons=r["reasons"])
    axes[1].set_xlabel("seconds from start"); axes[0].legend(ncol=4,loc="lower center",bbox_to_anchor=(0.5,1.12),frameon=False)
    fig.suptitle(title,y=0.995); fig.tight_layout(); fig.savefig(f"{S}/tour019/{name}_compare.png",dpi=100); plt.close(fig)
for k,v in out.items(): print(k,{a:(round(b,1) if isinstance(b,float) else b) for a,b in v.items() if a!="reasons"})
json.dump({f"{k[0]}|{k[1]}":v for k,v in out.items()},open(S+"/tour019/compare.json","w"))
