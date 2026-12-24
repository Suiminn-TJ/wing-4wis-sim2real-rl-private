"""Local reproducibility checks. Verify linked assets, comparison keys, frozen inputs and decodable frames."""
import argparse,base64,gzip,json,subprocess
from html.parser import HTMLParser
from pathlib import Path
from PIL import Image
from common import load,sha,write
from compare import read
from movie_wall import CASES
from replay_wall import VIRTUAL,unpack,registered,W
import corner_study as corner
import phase_study as phase
import distance_trial as r
import joined_study,arrival_study,drawing_check,arrival_direct,station_check,tour_study
import mode_study,support_range,wheel_spec,wheel_diagnosis

def layers():
    items={}
    for module,expected in ((station_check,None),(joined_study,1870),(arrival_study,900),
                          (drawing_check,None),(arrival_direct,980),(tour_study,450),(mode_study,900)):
        key=module.verify()
        summary=load(module.E/"summary.json")
        assert summary["lock"]==key
        for name,digest in summary["files"].items():
            assert sha(module.E/name)==digest,(module.__name__,name)
        if expected:
            assert summary.get("registered",summary.get("total"))==expected
        if module is drawing_check:
            assert sum(summary["denominators"].values())==830
        items[module.__name__]=dict(key=key,summary=sha(module.E/"summary.json"))
    for folder,expected in ((tour_study.DE,150),(W/"evidence"/"support",450)):
        p=folder/("summary.json" if folder==tour_study.DE else "verification.json")
        record=load(p)
        assert record.get("total",record.get("episodes"))==expected
        for k,h in record["files"].items():assert sha(folder/k)==h
        items[folder.name]=sha(p)
    def integrity(name,p):
        meta=load(p)
        for k,h in meta.get("files",{}).items():assert sha(p.parent/k)==h,(name,k)
        items[name]=sha(p)
        return meta
    chain=integrity("chain",W/"evidence/direct/verification.json")
    assert chain["first"]==sha(drawing_check.E/"summary.json")
    assert chain["second"]==sha(arrival_direct.E/"summary.json") and chain["equivalent"]==830
    margin=integrity("margin",W/"evidence/margin/summary.json")
    assert margin["source"]==sha(arrival_direct.E/"trials.csv") and margin["n"]==980
    assert margin["code"]==sha(W/"entry_margin.py") and margin["records"]==sha(W/"evidence/margin/near_limit.csv")
    spread=integrity("support_range",support_range.E/"verification.json")
    assert spread["lock"]==support_range.verify() and spread["n"]==60 and spread["physical"]==35
    selectors=load(mode_study.E/"summary.json")
    assert selectors["parent"]==sha(tour_study.DE/"summary.json") and selectors["code"]==sha(W/"mode_review.py")
    forks=integrity("mode_fork",mode_study.E/"forks.json")
    assert forks["lock"]==selectors["lock"] and forks["source"]==sha(mode_study.E/"summary.json")
    assert forks["code"]==sha(W/"mode_fork.py") and forks["n"]==sum(x["voluntary"] or 0 for x in selectors["groups"])
    wheel=integrity("wheel_pairs",wheel_spec.E/"summary.json")
    assert wheel["lock"]==wheel_spec.verify() and wheel["code"]==sha(W/"wheel_review.py")
    assert wheel["paired"]==2030 and wheel["references"]==1730
    assert wheel["new_runs"]+wheel["identical"]+wheel["references"]==4060
    steering=integrity("steering",wheel_diagnosis.E/"verification.json")
    assert steering["parents"]==[sha(f/"summary.json") for f in (tour_study.E,tour_study.DE)]
    assert steering["lock"]==tour_study.verify() and steering["n"]==300 and steering["code"]==sha(W/"wheel_diagnosis.py")
    return items

class References(HTMLParser):
    def __init__(self):
        super().__init__()
        self.refs=set()
        self.quick=set()
    def handle_starttag(self,tag,attrs):
        a=dict(attrs)
        if a.get("data-example"):self.quick.add(a["data-example"])
        for k in ("src","href"):
            if a.get(k) and not a[k].startswith("#"):self.refs.add(a[k])

def media():
    base=W/"movies"
    assert set(p.stem for p in base.glob("*.mp4"))==set(CASES)
    out=[]
    for name,(root,a,b,title,metric,speed) in CASES.items():
        p=base/(name+".mp4")
        info=load(p.with_suffix(".json"))
        assert info["movie"]==p.name and info["sha256"]==sha(p)
        assert info["traces"]==[root+"__"+method for method in (a,b) if method]
        assert info["trace_hashes"]==" | ".join(unpack(VIRTUAL/tag)[1]["trace_sha"] for tag in info["traces"])
        args=["ffprobe","-v","error","-select_streams","v:0","-show_entries",
              "stream=width,height,codec_name,nb_frames,duration,pix_fmt","-of","json",str(p)]
        video=json.loads(subprocess.check_output(args))["streams"][0]
        assert (video["width"],video["height"],video["codec_name"],video["pix_fmt"])==(1920,1080,"h264","yuv420p")
        assert int(video["nb_frames"])>20 and float(video["duration"])>0.
        subprocess.run(["ffmpeg","-v","error","-xerror","-threads","2","-i",str(p),"-map","0:v:0","-f","null","-"],check=True)
        out.append(dict(name=name,sha256=info["sha256"],**video))
    print(len(out),"decoded",sum(int(q["nb_frames"]) for q in out),"frames")
    return out

def bundles(verify):
    reference=References()
    reference.feed((W/"index.html").read_text())
    for src in reference.refs:
        file=(W/src).resolve()
        assert file.is_relative_to(W.parent) and file.is_file() and file.stat().st_size,src
    images={}
    for p in sorted((W/"plots").glob("*.png")):
        assert "plots/"+p.name in reference.refs
        with Image.open(p) as img:
            assert min(img.size)>1000
            images[p.name]=list(img.size)
            img.verify()
    script=(W/"catalog.js").read_text().strip()
    assert script.startswith("window.WALL=") and script.endswith(";")
    content=json.loads(script[len("window.WALL="):-1])
    assert not content["preview"]
    assert len(content["direct"])==8
    from desk_wall import wheel_cases,direct_cases
    from overview import wheel_results
    wheels=content["wheels"]
    assert wheels==json.loads(json.dumps(wheel_results()))
    assert len(wheels["arms"])==10 and sum(t["pair"]["pairs"] for t in wheels["arms"])==2030
    all_tags=set(direct_cases())|set(wheel_cases())|set(registered())
    ids=[v[0] for t in wheels["arms"] for entries in t["starts"].values() for pair in entries.values() for v in pair[1:]]
    assert len(ids)==len(set(ids))==4060 and set(ids)<=all_tags
    selected=content["selectors"]
    assert [r["n"] for r in selected["groups"]]==[150,150,150,450]
    assert len(selected["starts"])==30
    assert sum(len(states) for states in selected["starts"].values())==150
    assert all(len(x)==6 for start in selected["starts"].values() for x in start.values())
    assert sum(z["requests"] for z in selected["forks"])==load(mode_study.E/"forks.json")["n"]
    assert selected["gate"]==load(mode_study.E/"summary.json")["gate"]
    for group in content["direct"]:
        assert group["source"]["n"]==group["variant"]["n"]==group["pair"]["pairs"]
        assert sum(map(len,group["starts"].values()))==group["pair"]["pairs"]
        assert len(group["quality"])>=5
        for name,states in group["starts"].items():
            assert len({s[0] for s in states})==len(states)
    assert sum(g["pair"]["pairs"] for g in content["direct"])==1960
    assert reference.quick<={c["id"] for c in content["cases"]}
    assert {q.stem for q in (W/"bundle").glob("*.js")}==set(content["offline"])
    data={x["tag"]:x for x in read(W/"evidence/library/library.csv")}
    assert set(registered())==set(data)=={q[0] for q in content["runs"]}
    for tag in content["offline"]:
        row=data[tag]
        text=(W/"bundle"/(tag+".js")).read_text().strip()
        prefix=f'window.cacheWall["{tag}"]="'
        assert text.startswith(prefix) and text.endswith('";')
        item=json.loads(gzip.decompress(base64.b64decode(text[len(prefix):-2],validate=True)))
        assert item["hash"]==row["raw_sha"] and item["initial"]==row["initial_sha"]
        assert item["tag"]==tag and len(item["series"])>0
        for field in ("ok","failure","released"):assert item["metrics"][field]==row[field]
        if verify:
            from replay_wall import packed
            assert packed(tag)==text[len(prefix):-2],tag
    for c in content["cases"]:
        s,t=map(data.get,c["tags"])
        assert s["seed"]==t["seed"] and s["scene"]==t["scene"] and s["initial_sha"]==t["initial_sha"]
        assert c["at"]<=max(s["elapsed_s"],t["elapsed_s"])
        if c["movie"]:
            meta=load(W/"movies"/(c["movie"]+".json"))
            assert set(meta["traces"])<=set(c["tags"])
    library=W/"evidence/library"
    audit=load(library/"verification.json")
    assert len(data)==audit["entries"]
    for name,digest in audit["sha"].items():assert sha(library/name)==digest
    stop=load(library/"stop_check.json")
    assert stop["all_rows"]==stop["confirmed"]==load(library/"brake_summary.json")["n"]
    print(len(data),"registered,",len(content["offline"]),"packed,",len(content["cases"]),"examples,",len(images),"plots")
    return dict(library=audit,examples=len(content["cases"]),offline=len(content["offline"]),checked_links=len(reference.refs),
        pictures=images,catalog_sha=sha(W/"catalog.js"),recomputed=verify)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--media-only",action="store_true")
    p.add_argument("--recompute",action="store_true")
    a=p.parse_args()
    key=r.verify()
    sub=phase.verify()
    bend=corner.verify()
    clips=media()
    if not a.media_only:
        result=bundles(a.recompute)
        write(W/"evidence/delivery.json",dict(result,videos=clips,layers=layers(),registered_range_key=key,registered_phase_key=sub,registered_corner_key=bend))
