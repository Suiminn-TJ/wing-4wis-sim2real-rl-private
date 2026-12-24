"""Verify complete AVC decoding and recorded video hashes with the active ffmpeg environment."""
from pathlib import Path
import json,csv,subprocess
from common import table,sha
from v5_task import Y


def check():
    rows=[]
    with (Y/"videos"/"index.csv").open(encoding="utf-8-sig") as f:
        for record in csv.DictReader(f):
            movie=Y/"videos"/record["movie"]
            assert sha(movie)==record["sha256"],movie
            output=subprocess.check_output(["ffprobe","-v","error","-select_streams","v:0","-show_entries",
                    "stream=codec_name,width,height,avg_frame_rate,pix_fmt,duration,nb_frames","-of","json",str(movie)])
            v=json.loads(output)["streams"][0]
            assert (v["width"],v["height"],v["codec_name"],v["pix_fmt"])==(1920,1080,"h264","yuv420p")
            assert v["avg_frame_rate"]=="25/1" and int(v["nb_frames"])>0
            subprocess.run(["ffmpeg","-nostdin","-v","error","-xerror","-threads","2","-i",str(movie),
                            "-map","0:v","-f","null","-"],check=True)
            rows.append(dict(movie=movie.name,**v,bytes=movie.stat().st_size,sha256=record["sha256"],full_decode=True))
            print(movie.name,v["nb_frames"],"OK")
    assert len({r["movie"] for r in rows})==10
    table(Y/"audit"/"decode.csv",rows)


if __name__=="__main__":check()
