"""Session export. Unknown ground truth is reported as N/A, never as a pass."""
import csv,json,math,datetime
from pathlib import Path
import numpy as np
from .evidence import write_database,write_certificate

COLUMNS='frame_id timestamp_s source_mode gt_x gt_y detected_x detected_y filtered_x filtered_y detection_confidence target_visible detected lock_state centroid_error_px pointing_error_px pan_deg tilt_deg pan_velocity_deg_s tilt_velocity_deg_s processing_time_ms instantaneous_fps noise_mode atmosphere_mode designated_id correct_target'.split()

def compliance(summary):
    error_key='pointing_rmse_px' if summary.get('source_mode')=='simulator' else 'centroid_rmse_px'
    checks={'acquisition_s':('Acquisition ≤ 2 s',2,'max'),
            error_key:(('Pointing RMSE' if error_key=='pointing_rmse_px' else 'Centroid RMSE')+' ≤ 10 px',10,'max'),
            'target_loss_pct':('Target loss < 5 %',5,'strict'),
            'max_reacquisition_s':('Re-acquisition ≤ 1 s',1,'max'),
            'average_processing_fps':('Processing ≥ 20 FPS',20,'min')}
    result={}
    for key,(label,limit,op) in checks.items():
        value=summary.get(key)
        status='N/A' if value is None else ('PASS' if (value<limit if op=='strict' else value>=limit if op=='min' else value<=limit) else 'FAIL')
        result[key]={'label':label,'value':value,'limit':limit,'status':status}
    return result

def summarize(rows,tracker):
    if not rows:return {}
    values=lambda key:[float(r[key]) for r in rows if r.get(key) is not None]
    errors=values('centroid_error_px');points=values('pointing_error_px');times=values('processing_time_ms')
    visible=sum(r['target_visible'] is True for r in rows); locked=sum(r['target_visible'] is True and r.get('correct_target') is True and r['lock_state']=='LOCKED' for r in rows)
    truth_available=any(r['target_visible'] is not None for r in rows)
    return {'source_mode':rows[-1]['source_mode'],'duration_s':rows[-1]['timestamp_s'],'total_frames':len(rows),'processed_frames':len(rows),
            'average_processing_fps':round(1000/np.mean(times),2) if times else None,
            'minimum_processing_fps':round(1000/max(times),2) if times else None,
            'average_processing_ms':round(float(np.mean(times)),2) if times else None,
            'maximum_processing_ms':round(max(times),2) if times else None,
            'acquisition_s':next((round(r['timestamp_s'],3) for r in rows if r['lock_state']=='LOCKED' and r.get('correct_target') is True),None),
            'average_reacquisition_s':round(float(np.mean(tracker.reacquisitions)),3) if tracker.reacquisitions else None,
            'max_reacquisition_s':round(max(tracker.reacquisitions),3) if tracker.reacquisitions else None,
            'number_of_losses':tracker.losses,
            'lock_retention_pct':round(100*locked/visible,2) if visible else None,
            'target_loss_pct':round(100*(1-locked/visible),2) if visible else None,
            'centroid_rmse_px':round(math.sqrt(float(np.mean(np.square(errors)))),3) if errors else None,
            'centroid_mean_px':round(float(np.mean(errors)),3) if errors else None,
            'centroid_max_px':round(max(errors),3) if errors else None,
            'pointing_rmse_px':round(math.sqrt(float(np.mean(np.square(points)))),3) if points else None,
            'pointing_mean_px':round(float(np.mean(points)),3) if points else None,
            'pointing_max_px':round(max(points),3) if points else None,
            'ground_truth_available':truth_available,
            'metrics_note':'Processing FPS is 1000 / mean pipeline milliseconds, not capture/render cadence. Lock retention uses visible frames including initial acquisition.'}

def export_session(engine,root='reports'):
    folder=Path(root)/('session_'+datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S-%f'))
    folder.mkdir(parents=True,exist_ok=True)
    with (folder/'frames.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=COLUMNS+['link_quality','lead_x_px','lead_y_px','lead_distance_km'],extrasaction='ignore');writer.writeheader();writer.writerows(engine.rows)
    summary=summarize(engine.rows,engine.tracker)
    summary['scenario']=engine.config.name;summary['source_mode']=engine.source;summary['seed']=engine.config.seed
    summary['handovers']=len(engine.handover_events)
    result=compliance(summary);summary['compliance']=result
    for filename,data in [('summary.json',summary),('compliance.json',result),('config_snapshot.json',engine.config.to_dict()),('events.json',engine.events)]:
        (folder/filename).write_text(json.dumps(data,indent=2,default=str),encoding='utf-8')
    (folder/'summary.txt').write_text('\n'.join(f'{k}: {v}' for k,v in summary.items() if k!='compliance')+'\n',encoding='utf-8')
    write_database(folder/'frames.sqlite',engine.rows,COLUMNS,summary)
    write_certificate(folder/'certificate.pdf',summary,result)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        charts=folder/'charts';charts.mkdir()
        series=[('error_over_time','pointing_error_px','Pointing error (px)'),('fps_over_time','instantaneous_fps','Pipeline FPS'),('pan_tilt_over_time','pan_deg','Pan (deg)'),('link_quality','link_quality','Link quality (%)')]
        for name,key,label in series:
            x=[r['timestamp_s'] for r in engine.rows if r.get(key) is not None];y=[r[key] for r in engine.rows if r.get(key) is not None]
            fig,ax=plt.subplots(figsize=(9,3));fig.patch.set_facecolor('#0a1422');ax.set_facecolor('#111e30')
            ax.plot(x,y,color='#6ce5bf',lw=1.4,label=label)
            if name=='pan_tilt_over_time':
                tilt=[r['tilt_deg'] for r in engine.rows if r.get(key) is not None]
                ax.plot(x,tilt,color='#64aefc',lw=1.4,label='Tilt (deg)');ax.legend()
            ax.set(title=label,xlabel='Time (s)',ylabel=label)
            ax.tick_params(colors='#b8c8db');ax.xaxis.label.set_color('#b8c8db');ax.yaxis.label.set_color('#b8c8db');ax.title.set_color('white')
            fig.tight_layout();fig.savefig(charts/(name+'.png'),dpi=125,facecolor=fig.get_facecolor());plt.close(fig)
        err=[r['centroid_error_px'] for r in engine.rows if r['centroid_error_px'] is not None]
        fig,ax=plt.subplots(figsize=(9,3));ax.hist(err or [0],bins=25,color='#6ce5bf');ax.set(xlabel='Centroid error (px)',ylabel='Frames',title='Centroid error distribution')
        fig.tight_layout();fig.savefig(charts/'error_histogram.png',dpi=125);plt.close(fig)
    except ImportError:pass
    if engine.last_annotated is not None:
        import cv2
        cv2.imwrite(str(folder/'last_frame.png'),engine.last_annotated)
    return str(folder)

def load_ground_truth(path):
    with open(path,newline='',encoding='utf-8-sig') as f:
        reader=csv.DictReader(f)
        required={'frame','timestamp_s','gt_x','gt_y','visible'}
        if not required.issubset(reader.fieldnames or []):raise ValueError('Ground truth must have: '+','.join(sorted(required)))
        return {int(r['frame']):(float(r['gt_x']),float(r['gt_y']),str(r['visible']).lower() in ('1','true','yes')) for r in reader}
