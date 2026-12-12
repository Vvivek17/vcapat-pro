"""Portable SQLite time series and dependency-free one-page PDF evidence sheet.

The PDF is a *software benchmark report*, never an ISRO-issued certificate.
"""
from pathlib import Path
import sqlite3
import json

TEXT={'source_mode','lock_state','noise_mode','atmosphere_mode'}
INT={'frame_id','target_visible','detected','designated_id','correct_target'}
EXTRA=('link_quality','lead_x_px','lead_y_px','lead_distance_km')

def write_database(path,rows,columns,summary):
    path=Path(path)
    keys=tuple(columns)+EXTRA
    with sqlite3.connect(path) as db:
        schema=', '.join('"'+name+'" '+('TEXT' if name in TEXT else 'INTEGER' if name in INT else 'REAL') for name in keys)
        db.execute('CREATE TABLE frames ('+schema+')')
        db.execute('CREATE TABLE metadata (key TEXT PRIMARY KEY, value_json TEXT NOT NULL)')
        db.executemany('INSERT INTO metadata VALUES (?,?)',[(k,json.dumps(v,default=str)) for k,v in summary.items()])
        placeholders=','.join('?' for _ in keys)
        sql='INSERT INTO frames VALUES ('+placeholders+')'
        # Keep bounded batches when the caller supplies a streaming row iterable.
        batch=[]
        for row in rows:
            batch.append(tuple(int(row.get(k)) if k in INT and row.get(k) is not None and isinstance(row.get(k),bool) else row.get(k) for k in keys))
            if len(batch)==1000:db.executemany(sql,batch);batch=[]
        if batch:db.executemany(sql,batch)
        db.execute('CREATE INDEX idx_frames_pointing_error ON frames(pointing_error_px)')
        db.execute('CREATE INDEX idx_frames_centroid_error ON frames(centroid_error_px)')
        db.execute('CREATE INDEX idx_frames_state_time ON frames(lock_state,timestamp_s)')
    return path

def query_anomalies(path,threshold_px=15,limit=100,metric='pointing'):
    if metric not in ('pointing','centroid'): raise ValueError('metric must be pointing or centroid')
    column='pointing_error_px' if metric=='pointing' else 'centroid_error_px'
    threshold_px=float(threshold_px);limit=int(limit)
    if not (0<=threshold_px<=100_000 and 1<=limit<=500):raise ValueError('Invalid threshold/limit')
    with sqlite3.connect(path) as db:
        db.row_factory=sqlite3.Row
        rows=db.execute('SELECT frame_id,timestamp_s,source_mode,lock_state,'+column+',detection_confidence FROM frames WHERE '+column+' > ? ORDER BY '+column+' DESC LIMIT ?', (threshold_px,limit)).fetchall()
    return [dict(r) for r in rows]

def write_certificate(path,summary,checks):
    """Minimal valid vector PDF; no external PDF package or Unicode font required."""
    def safe(s):
        return str(s).encode('ascii','replace').decode('ascii').replace('\\','\\\\').replace('(','\\(').replace(')','\\)')
    def text(x,y,value,size=11,color=(.82,.9,.94),bold=False):
        r,g,b=color
        ops.append(f'BT /{"F2" if bold else "F1"} {size} Tf {r:.3f} {g:.3f} {b:.3f} rg {x} {y} Td ({safe(value)}) Tj ET')
    def box(x,y,w,h,color):
        r,g,b=color;ops.append(f'{r:.3f} {g:.3f} {b:.3f} rg {x} {y} {w} {h} re f')
    ops=[];box(0,0,612,792,(.035,.077,.115));box(0,755,612,37,(.067,.18,.20))
    text(40,767,'V-CAPAT PRO     /     OPTICAL ACQUISITION LAB',12,(.44,.91,.77),True)
    text(40,705,'SESSION EVIDENCE REPORT',24,(.95,.98,1),True)
    text(40,678,'COARSE ALIGNMENT  /  AUTOMATED METRIC ASSESSMENT',10,(.55,.7,.78))
    statuses=[r['status'] for r in checks.values()]
    ready=bool(statuses) and all(s=='PASS' for s in statuses)
    badge='ALL CHECKS PASS' if ready else 'EVIDENCE INCOMPLETE' if 'N/A' in statuses else 'CHECKS FAILED'
    box(40,610,532,48,(.07,.19,.18) if ready else (.20,.15,.13))
    text(55,628,badge,17,(.44,.91,.77) if ready else (1,.73,.51),True)
    text(40,578,'SCENARIO   '+str(summary.get('scenario','Unnamed'))[:65],11,(.91,.95,.97),True)
    text(40,558,'SOURCE     '+str(summary.get('source_mode','unknown')).upper()+'    /    SEED '+str(summary.get('seed','-')),10)
    text(40,539,'DURATION   '+str(summary.get('duration_s','-'))+' s   /    '+str(summary.get('total_frames','-'))+' frames',10)
    y=490
    for key,result in checks.items():
        box(40,y-17,532,46,(.07,.14,.19));state=result['status']
        text(52,y+8,result['label'],10,(.82,.9,.94),True)
        value=result['value'];text(52,y-7,'Measured: '+('not established' if value is None else str(value)),10,(.55,.7,.78))
        text(482,y,state,12,(.41,.88,.69) if state=='PASS' else (1,.65,.53) if state=='FAIL' else (.63,.7,.78),True)
        y-=55
    text(40,132,'EVALUATION NOTES',10,(.44,.91,.77),True)
    text(40,113,'N/A never counts as a pass. Results apply to this run and configuration only.',9)
    text(40,95,'This is software-generated evidence, NOT an ISRO or flight-qualification certificate.',9,(1,.73,.51))
    box(40,61,532,1,(.20,.36,.39))
    text(40,44,'V-CAPAT PRO  /  DETERMINISTIC FSOC COARSE ALIGNMENT PROTOTYPE',8,(.49,.64,.69))
    stream=('\n'.join(ops)+'\n').encode('latin1')
    objects=[b'<< /Type /Catalog /Pages 2 0 R >>',b'<< /Type /Pages /Kids [3 0 R] /Count 1 >>',
             b'<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] /Resources << /Font << /F1 4 0 R /F2 5 0 R >> >> /Contents 6 0 R >>',
             b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>',
             b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>',
             b'<< /Length '+str(len(stream)).encode()+b' >>\nstream\n'+stream+b'endstream']
    result=bytearray(b'%PDF-1.4\n%VCAPAT\n');offsets=[0]
    for i,obj in enumerate(objects,1):
        offsets.append(len(result));result.extend(str(i).encode()+b' 0 obj\n'+obj+b'\nendobj\n')
    pos=len(result);result.extend(('xref\n0 '+str(len(offsets))+'\n0000000000 65535 f \n').encode())
    for n in offsets[1:]:result.extend(f'{n:010d} 00000 n \n'.encode())
    result.extend(f'trailer\n<< /Root 1 0 R /Size {len(offsets)} >>\nstartxref\n{pos}\n%%EOF\n'.encode())
    Path(path).write_bytes(result)
    return str(path)
