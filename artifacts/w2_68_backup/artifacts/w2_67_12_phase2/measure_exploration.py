"""Extract actual map evolution, guarded navigation, and independent GT return error."""
import gzip
import json
import math
from bisect import bisect_right
from pathlib import Path
import sys


def read_lines(path):
    with path.open(encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def ground_state(row):
    x, y = (row["xyz"].get(k, 0.0) for k in "xy")
    qx,qy,qz,qw=(row["q"].get(k,0.0) for k in "xyzw")
    yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
    return [x,y,yaw]


def map_images(directory, initial, final, events):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap, BoundaryNorm
    import numpy as np

    figure, axes = plt.subplots(1,2,figsize=(10,4.5),constrained_layout=True)
    for ax, label, row in zip(axes,("Initial SLAM","After exploration / return"),(initial,final)):
        with gzip.open(directory/row["file"],"rt",encoding="utf-8") as file:
            data=json.load(file)
        x,y,*rotation=data["origin"]
        width,height,res=data["width"],data["height"],data["resolution"]
        grid=np.array(data["data"]).reshape(height,width)
        colors=ListedColormap(["#939ca3","#f6f8fa","#1f262b"])
        ax.imshow(grid,origin="lower",extent=(x,x+width*res,y,y+height*res),
                  cmap=colors,norm=BoundaryNorm([-1.5,-.5,.5,101],colors.N))
        for route in events:
            if route["event"]=="executed_path" and (label.startswith("After") or route["map"]["sequence"]<=row["sequence"]):
                px,py=zip(*route["points"])
                ax.plot(px,py,color="#087e8b",alpha=.65,lw=.9)
        ax.set_title(f"{label}\n#{row['sequence']} · {row['known']:,} known cells")
        ax.set(xlabel="map x (m)",ylabel="map y (m)",aspect="equal")
    figure.savefig(directory/"MAP_COMPARISON.png",dpi=180)
    plt.close(figure)


def ground_map_overlap(directory, deltas, samples, physical, before, reference):
    """Offline cross-check using one start-pose registration, independent of route admission."""
    rotation=reference["yaw"]-before[2]
    c,s=math.cos(rotation),math.sin(rotation)

    def to_map(position):
        dx,dy=position[0]-before[0],position[1]-before[1]
        return (reference["x"]+c*dx-s*dy,reference["y"]+s*dx+c*dy)

    def geometric_free(grid, center, radius):
        x0,y0,angle=grid["origin"]
        dx,dy=center[0]-x0,center[1]-y0
        x=dx*math.cos(angle)+dy*math.sin(angle)
        y=-dx*math.sin(angle)+dy*math.cos(angle)
        r,w,h=grid["resolution"],grid["width"],grid["height"]
        for j in range(math.floor((y-radius)/r),math.floor((y+radius)/r)+1):
            for i in range(math.floor((x-radius)/r),math.floor((x+radius)/r)+1):
                edge_x=max(i*r-x,x-(i+1)*r,0)
                edge_y=max(j*r-y,y-(j+1)*r,0)
                if math.hypot(edge_x,edge_y)<=radius:
                    if not(0<=i<w and 0<=j<h) or grid["data"][j*w+i]!=0:
                        return False
        return True

    times=[row["monotonic"] for row in deltas]
    cached={}
    aligned=[(row["monotonic"],to_map(ground_state(row))) for row in physical]
    discrepancies=[]
    for row in samples:
        at,actual=min(aligned,key=lambda p:abs(p[0]-row["monotonic"]))
        if abs(at-row["monotonic"])<=.1:
            discrepancies.append(math.dist(actual,(row["pose"]["x"],row["pose"]["y"])))
    error=max(discrepancies,default=0.0)
    radius=.22+.05+error
    unsafe=[]
    for at, point in aligned:
        index=bisect_right(times,at)-1
        if index<0:
            continue
        version=deltas[index]
        if index not in cached:
            with gzip.open(directory/version["file"],"rt",encoding="utf-8") as file:
                cached[index]=json.load(file)
        if not geometric_free(cached[index],point,radius):
            unsafe.append({"monotonic":at,"map_sequence":version["sequence"],"x":point[0],"y":point[1]})
    return {"registration":"start-anchored Gazebo GT, offline only","extra_radius_for_observed_tf_deviation_m":error,
            "tf_matches":len(discrepancies),"checked_gt_samples":len(aligned),"sampled_nonfree_count":len(unsafe),
            "nonfree_excerpt":unsafe[:10]}


def main(directory):
    events=read_lines(directory/"exploration-events.jsonl")
    gt=read_lines(directory/"gt.jsonl")
    end=next((row for row in reversed(events) if row["event"]=="exploration_complete"),None)
    start=next(row for row in events if row["event"]=="exploration_start")
    maps=[row for row in events if row["event"]=="map_publication"]
    deltas=[row for row in maps if row["changed"]]
    when=end["monotonic"] if end else events[-1]["monotonic"]
    before=min(gt,key=lambda row:abs(row["monotonic"]-start["monotonic"]))
    after=min(gt,key=lambda row:abs(row["monotonic"]-when))
    a,b=ground_state(before),ground_state(after)
    physical_raw=[row for row in gt if before["monotonic"]<=row["monotonic"]<=after["monotonic"]]
    physical=[ground_state(row) for row in physical_raw]
    initial=next(row for row in reversed(deltas) if row["sequence"]<=start["map"]["sequence"])
    final=next(row for row in reversed(deltas) if row["monotonic"]<=when)
    map_images(directory,initial,final,events)
    samples=[row for row in events if row["event"]=="execution_sample"]
    result={"run_id":directory.name,"initial_map":start["map"],"end":end,"changed_maps":len(deltas),
            "map_messages":len(maps),"final_known":final["known"],"final_unknown":final["unknown"],
            "gt_samples":len(physical),"gt_length_m":sum(math.dist(p[:2],q[:2]) for p,q in zip(physical,physical[1:])),
            "home_gt_error_m":math.dist(a[:2],b[:2]) if end and end["returned_home"] else None,
            "home_gt_error_rad":abs(math.remainder(b[2]-a[2],math.tau)) if end and end["returned_home"] else None,
            "execution_checked_samples":len(samples),
            "execution_samples_outside_stopping_envelope":sum(not row["stopping_envelope"] for row in samples),
            "paths":[{k:v for k,v in row.items() if k!="points"} for row in events if row["event"]=="executed_path"],
            "goals":[{k:v for k,v in row.items() if k!="preview"} for row in events if row["event"]=="dispatch"],
            "map_trigger":[row for row in events if row["event"]=="replan_trigger"],
            "r3_stop_request":[row for row in events if row["event"]=="request_r3_in_transit"],
            "gt_map_audit":ground_map_overlap(directory,deltas,samples,physical_raw,a,start["home"])}
    (directory/"EXPLORATION_METRICS.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({k:v for k,v in result.items() if k not in ("paths","goals","end")},indent=2))


if __name__=="__main__":
    main(Path(sys.argv[1]))
