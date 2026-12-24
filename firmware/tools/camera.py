"""Run on the Pi with Picamera2. Save the first frame and real frame times."""
import csv
import json
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path


def health():
    if shutil.which("vcgencmd"):
        return [subprocess.getoutput("vcgencmd "+cmd)
                for cmd in ("measure_temp","get_throttled")]
    return ["vcgencmd unavailable"]


def main():
    from picamera2 import Picamera2
    folder=Path(sys.argv[1]).resolve()
    if Path(__file__).resolve().parents[2] in folder.parents:
        raise ValueError("Use a new directory outside the repository")
    folder.mkdir()
    info=dict(model=Path("/proc/device-tree/model").read_text().rstrip("\0"),
              os=platform.platform(), cameras=Picamera2.global_camera_info(), before=health())
    print(info)
    (folder/"run.json").write_text(json.dumps(info,default=str,indent=2))
    index = next((i for i, c in enumerate(info["cameras"])
                  if "imx219" in c["Model"].lower()), None)
    if index is None:
        raise RuntimeError(f"Camera Module 2 (IMX219) missing. Detected {info['cameras']}")
    stamps=[]
    with Picamera2(index) as cam, (folder/"frames.csv").open("w",newline="") as stream:
        cam.configure(cam.create_video_configuration(main={"size":(640,480)},
                                                     controls={"FrameRate":30.0}))
        writer=csv.writer(stream)
        writer.writerow(["sensor_ns","host_ns","exposure_us","frame_duration_us"])
        cam.start()
        try:
            time.sleep(2)
            for i in range(300):
                req=cam.capture_request()
                try:
                    host=time.monotonic_ns()
                    meta=req.get_metadata()
                    stamps.append(meta["SensorTimestamp"])
                    writer.writerow([stamps[-1],host,meta.get("ExposureTime"),meta.get("FrameDuration")])
                    if i==0:
                        frame=req.make_image("main").copy()
                finally:
                    req.release()
            frame.save(folder/"first.png")
        finally:
            cam.stop()
    gaps=[b-a for a,b in zip(stamps,stamps[1:])]
    if min(gaps)<=0:
        raise ValueError("Non-monotonic sensor clock")
    info.update(after=health(),fps=1e9*len(gaps)/sum(gaps),max_gap_ms=max(gaps)/1e6,
                gaps_over_50ms=sum(g>50000000 for g in gaps))
    (folder/"run.json").write_text(json.dumps(info,default=str,indent=2))
    print(info)


if __name__=="__main__":
    main()
