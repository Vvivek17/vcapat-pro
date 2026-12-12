"""V-CAPAT PRO entry point. See README for GUI, web and headless usage."""
import argparse,sys,time
from pathlib import Path
from vcapat.config import Scenario
from vcapat.engine import Engine
from vcapat.reporting import export_session

ROOT=Path(__file__).resolve().parent
PRESETS=ROOT/'scenarios'

def main():
    p=argparse.ArgumentParser(description='V-CAPAT PRO optical beacon acquisition laboratory')
    p.add_argument('--scenario',default=str(PRESETS/'easy_clear_circular.json'))
    p.add_argument('--headless',action='store_true');p.add_argument('--web',action='store_true')
    p.add_argument('--port',type=int,default=8000);p.add_argument('--host',default='0.0.0.0')
    p.add_argument('--frames',type=int,default=300);p.add_argument('--output',default=str((Path.home()/'Documents'/'VCAPAT_PRO'/'reports') if getattr(sys,'frozen',False) else ROOT/'reports'))
    p.add_argument('--video');p.add_argument('--ground-truth');p.add_argument('--webcam',type=int)
    a=p.parse_args();scenario=Scenario.load(a.scenario);engine=Engine(scenario)
    if a.video or a.webcam is not None:
        from vcapat.reporting import load_ground_truth
        if a.video:engine.open_video(a.video,load_ground_truth(a.ground_truth) if a.ground_truth else None)
        else:engine.open_webcam(a.webcam)
    if a.headless:
        for _ in range(a.frames):
            if engine.step() is None:break
        folder=export_session(engine,a.output)
        print('Saved:',folder);print('Frames:',engine.frame_id,'State:',engine.tracker.state)
    elif a.web:
        from vcapat.web import serve
        serve(engine,a.host,a.port,PRESETS,a.output)
    else:
        try:from vcapat.desktop import run
        except ImportError as exc:raise SystemExit('Desktop UI requires PySide6. Install requirements.txt or use --web. '+str(exc))
        run(engine,PRESETS,a.output)
    engine.close()

if __name__=='__main__':main()
