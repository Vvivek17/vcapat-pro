"""No-extra-dependency local control room + JSON REST API. Bind intentionally configurable."""
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from pathlib import Path
import json,threading,time,cv2,io,zipfile
from urllib.parse import urlparse,parse_qs
from .config import Scenario
from .engine import Engine
from .reporting import export_session,load_ground_truth,summarize,compliance
from .experiments import compare_detectors,stress_suite,signal_injection,save_experiment
from .evidence import query_anomalies

class Runtime:
    def __init__(self,engine,presets,output):
        self.engine=engine;self.presets=Path(presets);self.output=Path(output)
        self.lock=threading.RLock();self.running=True;self.alive=True;self.last_export=None
        threading.Thread(target=self.loop,daemon=True).start()
    def loop(self):
        while self.alive:
            before=time.monotonic()
            with self.lock:
                if self.running:
                    result=self.engine.step()
                    if result is None:self.running=False
                    elif self.engine.source=='simulator' and result['timestamp_s']>=self.engine.config.duration_s:self.running=False
            interval=1/(self.engine.video_fps if self.engine.source!='simulator' else self.engine.config.camera.update_hz)
            time.sleep(max(.001,interval-(time.monotonic()-before)))
    def reset(self,scenario=None):
        with self.lock:
            self.engine.close();self.engine=Engine(scenario or self.engine.config);self.running=True

def serve(engine,host='0.0.0.0',port=8000,presets='scenarios',output='reports'):
    runtime=Runtime(engine,presets,output)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,fmt,*args):pass
        def send(self,status,body,content='application/json',filename=None):
            if isinstance(body,(dict,list)):body=json.dumps(body,default=str).encode()
            elif isinstance(body,str):body=body.encode()
            self.send_response(status);self.send_header('Content-Type',content);self.send_header('Cache-Control','no-store')
            if filename:self.send_header('Content-Disposition',f'attachment; filename="{filename}"')
            self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
        def do_GET(self):
            path=urlparse(self.path).path
            if path=='/':return self.send(200,(Path(__file__).parent/'web_ui.html').read_bytes(),'text/html; charset=utf-8')
            if path in ('/api/state','/metrics'):
                with runtime.lock:
                    obj=runtime.engine.snapshot();obj['running']=runtime.running
                    obj['summary']=summarize(runtime.engine.rows,runtime.engine.tracker)
                    obj['compliance']=compliance(obj['summary']) if obj['summary'] else {}
                    obj['settings']=runtime.engine.config.to_dict()
                    obj['last_export']=runtime.last_export
                return self.send(200,obj)
            if path in ('/api/report.zip','/api/query'):
                with runtime.lock:
                    if not runtime.last_export:runtime.last_export=export_session(runtime.engine,runtime.output)
                    folder=Path(runtime.last_export)
                if path=='/api/query':
                    try:
                        args=parse_qs(urlparse(self.path).query)
                        records=query_anomalies(folder/'frames.sqlite',float(args.get('min_error',[15])[0]),int(args.get('limit',[100])[0]),args.get('metric',['pointing'])[0])
                        return self.send(200,{'rows':records,'session':folder.name})
                    except (ValueError,TypeError) as exc:return self.send(400,{'error':str(exc)})
                memory=io.BytesIO()
                with zipfile.ZipFile(memory,'w',zipfile.ZIP_DEFLATED) as archive:
                    for file in folder.rglob('*'):
                        if file.is_file():archive.write(file,file.relative_to(folder))
                return self.send(200,memory.getvalue(),'application/zip',folder.name+'.zip')
            if path=='/api/presets':
                result=[]
                for file in sorted(runtime.presets.glob('*.json')):
                    try:result.append({'id':file.stem,'name':Scenario.load(file).name})
                    except Exception:pass
                return self.send(200,result)
            if path in ('/api/frame','/frame'):
                with runtime.lock:
                    frame=runtime.engine.last_annotated
                    data=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,83])[1].tobytes() if frame is not None else b''
                return self.send(200,data,'image/jpeg')
            if path=='/favicon.ico':return self.send(200,(Path(__file__).parent.parent/'assets'/'icon.ico').read_bytes(),'image/x-icon')
            if path=='/api/health':return self.send(200,{'ok':True})
            self.send(404,{'error':'Not found'})
        def do_POST(self):
            path=urlparse(self.path).path
            length=int(self.headers.get('Content-Length',0))
            if length>150_000_000:return self.send(413,{'error':'Upload too large (150 MB maximum).'})
            raw=self.rfile.read(length)
            try:
                if path=='/api/video':
                    upload=runtime.output/'uploads';upload.mkdir(parents=True,exist_ok=True)
                    suffix=self.headers.get('X-Extension','.mp4').lower()
                    if suffix not in ('.mp4','.mov','.avi'):raise ValueError('Supported video formats: MP4, MOV, AVI')
                    file=upload/('benchmark_'+str(int(time.time()))+suffix);file.write_bytes(raw)
                    with runtime.lock:runtime.engine.open_video(str(file));runtime.running=True
                    return self.send(200,{'ok':True,'file':file.name})
                data=json.loads(raw or b'{}')
                if path in ('/api/control','/simulation/start','/simulation/stop'):
                    cmd=data.get('action','start' if path.endswith('start') else 'stop' if path.endswith('stop') else '')
                    with runtime.lock:
                        if cmd=='pause':runtime.running=False
                        elif cmd=='start':runtime.running=True
                        elif cmd=='reset':runtime.reset()
                        elif cmd=='stop':runtime.running=False
                        elif cmd=='step':
                            runtime.running=False
                            if runtime.engine.source=='video':runtime.engine.step()
                        elif cmd=='seek':
                            runtime.engine.seek_video(int(data.get('frame',0)));runtime.running=False
                            runtime.engine.step()
                        elif cmd=='export':runtime.last_export=export_session(runtime.engine,runtime.output)
                        elif cmd=='xray':runtime.engine.xray=not runtime.engine.xray
                        elif cmd=='manual':runtime.engine.manual=bool(data.get('enabled',False))
                        elif cmd=='move':runtime.engine.command=(float(data.get('pan',0)),float(data.get('tilt',0)))
                        else:raise ValueError('Unknown action')
                        return self.send(200,{'ok':True,'running':runtime.running,'export':runtime.last_export})
                if path=='/api/scenario':
                    slug=str(data.get('id',''))
                    if not slug.replace('_','').isalnum():raise ValueError('Invalid preset id')
                    runtime.reset(Scenario.load(runtime.presets/(slug+'.json')))
                    return self.send(200,{'ok':True})
                if path=='/api/config':
                    with runtime.lock:
                        obj=runtime.engine.config.to_dict()
                        for section,patch in data.items():
                            if section in ('world','target','camera','disturbance','link') and isinstance(patch,dict):obj[section].update(patch)
                            elif section in ('detector','duration_s','name'):obj[section]=patch
                        scenario=Scenario.from_dict(obj)
                    runtime.reset(scenario);return self.send(200,{'ok':True})
                if path in ('/api/compare','/api/stress','/api/validate'):
                    with runtime.lock:cfg=Scenario.from_dict(runtime.engine.config.to_dict())
                    if path=='/api/compare':result=compare_detectors(cfg)
                    elif path=='/api/stress':result=stress_suite(cfg)
                    else:result=signal_injection(float(data.get('offset_px',5)))
                    result['saved_to']=save_experiment(result,runtime.output,('comparison' if path.endswith('compare') else 'stress' if path.endswith('stress') else 'validation')+'.json')
                    return self.send(200,result)
                if path=='/api/ground-truth':
                    upload=runtime.output/'uploads';upload.mkdir(parents=True,exist_ok=True)
                    file=upload/'ground_truth.csv';file.write_text(data.get('csv',''),encoding='utf-8')
                    truth=load_ground_truth(file)
                    with runtime.lock:
                        runtime.engine.video_gt=truth
                        if runtime.engine.source=='video':runtime.engine.seek_video(0);runtime.running=True
                    return self.send(200,{'ok':True,'rows':len(truth)})
                if path=='/target/change':
                    with runtime.lock:event=runtime.engine.designate_candidate(float(data['x']),float(data['y']))
                    return self.send(200,{'ok':True,'event':event})
                return self.send(404,{'error':'Not found'})
            except Exception as exc:return self.send(400,{'error':str(exc)})
    server=ThreadingHTTPServer((host,port),Handler)
    print(f'V-CAPAT control room: http://{host}:{port}',flush=True)
    try:server.serve_forever()
    finally:runtime.alive=False;runtime.engine.close();server.server_close()
