"""PySide6 desktop mission control. Import only when desktop mode is selected."""
from pathlib import Path
import numpy as np
import cv2
from PySide6.QtCore import Qt,QTimer,QPointF,Signal
from PySide6.QtGui import QImage,QPixmap,QPainter,QPen,QColor,QFont,QIcon
from PySide6.QtWidgets import (QApplication,QMainWindow,QWidget,QVBoxLayout,QHBoxLayout,QGridLayout,QLabel,QPushButton,QComboBox,QGroupBox,QFileDialog,QMessageBox,QDialog,QTabWidget,QFormLayout,QSpinBox,QDoubleSpinBox,QCheckBox,QScrollArea,QFrame)
from .config import Scenario
from .engine import Engine
from .reporting import export_session,load_ground_truth,summarize,compliance

STYLE='''
QWidget{background:#091521;color:#e6f0f5;font-family:Segoe UI,Arial;font-size:12px}QMainWindow{background:#08131e}
QGroupBox{background:#101f2d;border:1px solid #263b4c;border-radius:12px;margin-top:12px;padding:14px 12px 10px;font-weight:bold;color:#bfcfdc;letter-spacing:1px}
QGroupBox::title{subcontrol-origin:margin;left:14px;top:0;padding:0 5px;background:#091521;color:#8eafba}
QPushButton{background:#172a39;border:1px solid #315064;border-radius:8px;padding:9px 13px;font-weight:bold;color:#d9e9ee}
QPushButton:hover{border:1px solid #70e2bf;background:#204039}QPushButton:pressed{background:#2a5a4b}
QPushButton#primary{background:#6ee4be;color:#06231e;border-color:#6ee4be}
QComboBox,QSpinBox,QDoubleSpinBox{background:#0b1a28;border:1px solid #365061;border-radius:7px;padding:7px;color:#e4f1f7;min-width:80px}
QComboBox QAbstractItemView{background:#142536;color:white;selection-background-color:#296052}
QLabel#heading{font-size:25px;font-weight:800;color:white}QLabel#eyebrow{font-size:10px;font-weight:bold;color:#6ee4be;letter-spacing:2px}
QLabel#muted{color:#8ca2b3}QLabel#large{font-size:22px;font-weight:bold;color:#6ee4be}QTabWidget::pane{border:1px solid #30485a;border-radius:8px}QTabBar::tab{padding:8px 16px;background:#142635;color:#91a8b9}QTabBar::tab:selected{color:#70e2bf;background:#1c3938}
'''

class CameraLabel(QLabel):
    selected=Signal(float,float)
    def mousePressEvent(self,event):
        image=self.pixmap()
        if image and not image.isNull():
            dx=(self.width()-image.width())/2;dy=(self.height()-image.height())/2
            x=(event.position().x()-dx)/image.width();y=(event.position().y()-dy)/image.height()
            if 0<=x<1 and 0<=y<1:self.selected.emit(x,y)
        super().mousePressEvent(event)

class Plot(QWidget):
    def __init__(self,engine):super().__init__();self.engine=engine;self.setMinimumHeight(155)
    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing);w=self.width();h=self.height()
        p.fillRect(self.rect(),QColor('#0c1926'));p.setPen(QPen(QColor('#243b4b')))
        for i in range(1,5):p.drawLine(35,int(h*i/5),w-12,int(h*i/5))
        history=self.engine.history[-180:];values=[x['error'] for x in history];valid=[v for v in values if v is not None]
        p.setPen(QColor('#8099a9'));p.drawText(12,17,'POINTING ERROR  /  PX')
        if len(valid)<2:return
        ceiling=max(10,max(valid)*1.1);p.setPen(QPen(QColor('#6ee4be'),2))
        old=None
        for i,value in enumerate(values):
            if value is None:old=None;continue
            point=QPointF(35+i*(w-50)/max(1,len(values)-1),h-17-value/ceiling*(h-45))
            if old:p.drawLine(old,point)
            old=point
        p.setPen(QColor('#8099a9'));p.drawText(w-70,17,f'{valid[-1]:.1f} PX')

class Map(QWidget):
    def __init__(self,engine):super().__init__();self.engine=engine;self.setMinimumHeight(148)
    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing);p.fillRect(self.rect(),QColor('#0b1926'))
        w=self.width();h=self.height();c=self.engine.config;sim=self.engine.sim
        p.setPen(QPen(QColor('#233c4c')))
        for i in range(1,6):p.drawLine(w*i//6,0,w*i//6,h)
        for i in range(1,4):p.drawLine(0,h*i//4,w,h*i//4)
        px=sim.cx/c.world.width*w;py=sim.cy/c.world.height*h
        fw=c.camera.resolution[0]/c.world.width*w;fh=c.camera.resolution[1]/c.world.height*h
        p.setPen(QPen(QColor('#64aefc'),2));p.drawRect(int(px-fw/2),int(py-fh/2),int(fw),int(fh))
        for i,(x,y) in enumerate(sim.positions):
            p.setPen(Qt.NoPen);p.setBrush(QColor('#6ee4be' if i==self.engine.designated_target else '#f3bd72'))
            p.drawEllipse(QPointF(x/c.world.width*w,y/c.world.height*h),4 if i==self.engine.designated_target else 3,4 if i==self.engine.designated_target else 3)

class Settings(QDialog):
    """Tabbed editor for validated simulator parameters; no hidden truth controls."""
    def __init__(self,engine,parent=None):
        super().__init__(parent);self.engine=engine;self.setWindowTitle('Mission configuration');self.resize(600,590)
        outer=QVBoxLayout(self);tabs=QTabWidget();outer.addWidget(tabs);self.widgets={}
        fields={
            'Target':[('trajectory','choice',['circular','straight','figure8','random','spiral','sinusoidal','leo','uav','haps','aircraft','star']),('shape','choice',['gaussian','square','circle','airy']),('speed_pps','float',5,200),('size_px','int',5,20),('count','int',1,5),('auto_handover','choice',['off','on']),('brightness','int',30,255),('blink_hz','float',0,12),('initial_x','int',0,4000),('initial_y','int',0,4000)],
            'Camera':[('max_pan_speed','float',1,10),('max_tilt_speed','float',1,10),('update_hz','int',20,60),('fov_x','float',.5,30),('fov_y','float',.5,30),('resolution_w','int',320,1920),('resolution_h','int',240,1080)],
            'Environment':[('atmosphere','choice',['clear','haze','fog','rain','low_light','turbulence']),('noise_types','choice',['none','gaussian','poisson','salt_pepper','gaussian,poisson','gaussian,salt_pepper','gaussian,poisson,salt_pepper']),('noise_std','float',0,20),('salt_pepper_pct','float',0,.1),('camera_jitter_px','float',0,20),('platform_motion','choice',['none','linear','circular','sinusoidal','random','figure8']),('platform_amplitude_px','float',0,20),('turbulence_r0','float',.03,1),('occlusion_start_s','float',-1,120),('occlusion_duration_s','float',0,30)],
            'Link':[('point_ahead','choice',['off','on']),('distance_km','float',10,40000),('round_trip','choice',['one_way','round_trip'])],
            'World':[('width','int',640,4000),('height','int',480,4000),('background','choice',['deep_space','sky','solid']),('star_density','float',0,.001),('seed','int',0,999999)]}
        section={'Target':'target','Camera':'camera','Environment':'disturbance','Link':'link','World':'world'}
        for tabname,entries in fields.items():
            page=QWidget();form=QFormLayout(page);form.setSpacing(11);tabs.addTab(page,tabname)
            obj=getattr(engine.config,section[tabname])
            for name,kind,*args in entries:
                if name=='initial_x':value=obj.initial_position[0]
                elif name=='initial_y':value=obj.initial_position[1]
                elif name in ('fov_x','fov_y'):value=obj.fov_deg[0 if name=='fov_x' else 1]
                elif name in ('resolution_w','resolution_h'):value=obj.resolution[0 if name=='resolution_w' else 1]
                elif name=='noise_types':value=','.join(obj.noise_types) or 'none'
                elif name=='auto_handover':value='on' if obj.auto_handover else 'off'
                elif name=='point_ahead':value='on' if obj.point_ahead else 'off'
                elif name=='round_trip':value='round_trip' if obj.round_trip else 'one_way'
                else:value=getattr(obj,name)
                if kind=='choice':
                    widget=QComboBox();widget.addItems(args[0]);widget.setCurrentText(str(value))
                else:
                    widget=QSpinBox() if kind=='int' else QDoubleSpinBox();widget.setRange(args[0],args[1])
                    if kind!='int':widget.setDecimals(4)
                    widget.setValue(value)
                widget.setToolTip(name.replace('_',' ').title()+' · applying changes restarts the deterministic session.')
                form.addRow(name.replace('_',' ').title(),widget);self.widgets[(section[tabname],name)]=widget
        info=QLabel('Camera frame size and FOV determine the pixel-to-angle conversion. Apply restarts the seeded run.');info.setWordWrap(True);outer.addWidget(info)
        row=QHBoxLayout();row.addStretch();cancel=QPushButton('Cancel');cancel.clicked.connect(self.reject);apply=QPushButton('Apply & restart');apply.setObjectName('primary');apply.clicked.connect(self.accept);row.addWidget(cancel);row.addWidget(apply);outer.addLayout(row)
    def result_config(self):
        data=self.engine.config.to_dict()
        for (section,name),widget in self.widgets.items():
            value=widget.currentText() if isinstance(widget,QComboBox) else widget.value()
            if name in ('initial_x','initial_y'):data['target']['initial_position'][0 if name=='initial_x' else 1]=value
            elif name in ('fov_x','fov_y'):data['camera']['fov_deg'][0 if name=='fov_x' else 1]=value
            elif name in ('resolution_w','resolution_h'):data['camera']['resolution'][0 if name=='resolution_w' else 1]=value
            elif name=='noise_types':data['disturbance']['noise_types']=[] if value=='none' else value.split(',')
            elif name=='auto_handover':data['target'][name]=value=='on'
            elif name=='point_ahead':data['link'][name]=value=='on'
            elif name=='round_trip':data['link'][name]=value=='round_trip'
            else:data[section][name]=value
        return Scenario.from_dict(data)

class Window(QMainWindow):
    def __init__(self,engine,presets,output):
        super().__init__();self.engine=engine;self.presets=Path(presets);self.output=output;self.running=True
        self.setWindowTitle('V-CAPAT PRO · Optical Acquisition Laboratory');self.setWindowIcon(QIcon(str(Path(__file__).resolve().parent.parent/'assets'/'icon.ico')));self.resize(1370,900);self.setMinimumSize(970,700)
        scroll=QScrollArea();scroll.setWidgetResizable(True);scroll.setFrameShape(QFrame.NoFrame);self.setCentralWidget(scroll)
        page=QWidget();scroll.setWidget(page);layout=QVBoxLayout(page);layout.setContentsMargins(22,20,22,20);layout.setSpacing(13)
        top=QHBoxLayout();heading=QVBoxLayout();eyebrow=QLabel('OPTICAL TRACKING  /  MISSION CONTROL');eyebrow.setObjectName('eyebrow');heading.addWidget(eyebrow);title=QLabel('V-CAPAT  PRO');title.setObjectName('heading');heading.addWidget(title);heading.addWidget(QLabel('Virtual Camera Acquisition, Pointing & Tracking System'));top.addLayout(heading);top.addStretch();badge=QLabel('●  LIVE COARSE ALIGNMENT LAB');badge.setStyleSheet('background:#16322f;color:#7deac9;padding:12px;border:1px solid #366257;border-radius:9px;font-weight:bold');top.addWidget(badge);layout.addLayout(top)
        toolbar=QHBoxLayout();toolbar.addWidget(QLabel('SCENARIO'));self.scenarios=QComboBox()
        for file in sorted(self.presets.glob('*.json')):
            try:self.scenarios.addItem(Scenario.load(file).name,str(file))
            except Exception:pass
        self.scenarios.setCurrentText(engine.config.name);self.scenarios.currentIndexChanged.connect(self.change_scenario);toolbar.addWidget(self.scenarios,3)
        toolbar.addWidget(QLabel('DETECTOR'));self.detectors=QComboBox();self.detectors.addItems(['adaptive','top_hat','template','optical_flow','auto']);self.detectors.setCurrentText(engine.config.detector);self.detectors.currentTextChanged.connect(self.change_detector);toolbar.addWidget(self.detectors,1)
        settings=QPushButton('⚙  Settings');settings.clicked.connect(self.settings);toolbar.addWidget(settings);layout.addLayout(toolbar)
        main=QGridLayout();main.setHorizontalSpacing(14);main.setVerticalSpacing(12);layout.addLayout(main)
        viewport=QGroupBox('01 / LIVE CAMERA VIEWPORT');v=QVBoxLayout(viewport);self.image=CameraLabel('Camera initialising…');self.image.selected.connect(self.designate_at);self.image.setAlignment(Qt.AlignCenter);self.image.setMinimumSize(560,360);self.image.setStyleSheet('background:#030a11;border-radius:8px');v.addWidget(self.image,1);self.source=QLabel('FPA  640 × 480     /     SIMULATOR     /     FOV  4.0° × 3.0°');self.source.setObjectName('muted');v.addWidget(self.source);main.addWidget(viewport,0,0,3,1)
        state=QGroupBox('02 / TRACKING STATE');sl=QVBoxLayout(state);self.status=QLabel('SEARCHING');self.status.setObjectName('large');sl.addWidget(self.status);self.substatus=QLabel('Waiting for beacon acquisition');self.substatus.setObjectName('muted');sl.addWidget(self.substatus);main.addWidget(state,0,1)
        telemetry=QGroupBox('03 / FLIGHT TELEMETRY');grid=QGridLayout(telemetry);self.metrics={}
        for i,(key,label) in enumerate([('fps','PIPELINE FPS'),('processing','PROCESSING MS'),('error','POINTING ERROR'),('centroid','CENTROID ERROR'),('pan','PAN / TILT'),('retention','LOCK RETENTION')]):
            cell=QVBoxLayout();small=QLabel(label);small.setObjectName('muted');value=QLabel('—');value.setObjectName('large');cell.addWidget(small);cell.addWidget(value);grid.addLayout(cell,i//2,i%2);self.metrics[key]=value
        main.addWidget(telemetry,1,1)
        link=QGroupBox('04 / OPTICAL LINK · MODELLED');ll=QVBoxLayout(link);self.link=QLabel('— %    /    — Gbps');self.link.setObjectName('large');ll.addWidget(self.link);main.addWidget(link,2,1)
        plotbox=QGroupBox('05 / POINTING ERROR OVER TIME');pl=QVBoxLayout(plotbox);self.plot=Plot(self.engine);pl.addWidget(self.plot);main.addWidget(plotbox,3,0)
        mapbox=QGroupBox('06 / WORLD OVERVIEW');ml=QVBoxLayout(mapbox);self.map=Map(self.engine);ml.addWidget(self.map);main.addWidget(mapbox,3,1)
        main.setColumnStretch(0,7);main.setColumnStretch(1,4)
        buttons=QHBoxLayout();self.play=QPushButton('Ⅱ  Pause');self.play.setObjectName('primary');self.play.clicked.connect(self.toggle);buttons.addWidget(self.play)
        for label,callback in [('◈  X-Ray',self.toggle_xray),('↺  Reset',self.reset),('▤  Open video',self.open_video),('◎  Load truth CSV',self.open_truth),('⇩  Export report',self.export),('◫  Screenshot',self.screenshot)]:
            b=QPushButton(label);b.clicked.connect(callback);buttons.addWidget(b)
        buttons.addStretch();layout.addLayout(buttons)
        self.checks=QLabel('SPEC CHECKS  /  collecting evidence…');self.checks.setStyleSheet('color:#a6bac8;padding:13px;background:#112332;border:1px solid #263d4c;border-radius:9px');layout.addWidget(self.checks)
        note=QLabel('METROLOGY NOTE  •  Ground-truth accuracy is unavailable for external footage until a matching CSV is loaded. Processing FPS is independent of source playback rate.');note.setWordWrap(True);note.setObjectName('muted');layout.addWidget(note)
        self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(max(1,round(1000/self.engine.config.camera.update_hz)));self.setFocusPolicy(Qt.StrongFocus)
    def replace(self,config):
        self.engine.close();self.engine=Engine(config);self.plot.engine=self.engine;self.map.engine=self.engine;self.running=True;self.play.setText('Ⅱ  Pause');self.timer.setInterval(max(1,round(1000/config.camera.update_hz)));self.setFocus()
    def change_scenario(self):
        path=self.scenarios.currentData()
        if path:self.replace(Scenario.load(path))
    def change_detector(self,text):
        if text:self.engine.detector.mode=text;self.engine.config.detector=text
    def settings(self):
        dialog=Settings(self.engine,self)
        if dialog.exec()==QDialog.Accepted:
            try:self.replace(dialog.result_config())
            except Exception as exc:QMessageBox.warning(self,'Invalid configuration',str(exc))
    def tick(self):
        if self.running:
            row=self.engine.step()
            if row is None:self.running=False;self.play.setText('▶  Resume');return
            if self.engine.source=='simulator' and row['timestamp_s']>=self.engine.config.duration_s:self.running=False;self.play.setText('▶  Resume')
        if self.engine.last_annotated is None:return
        im=self.engine.last_annotated;h,w=im.shape[:2];rgb=cv2.cvtColor(im,cv2.COLOR_BGR2RGB)
        q=QImage(rgb.data,w,h,3*w,QImage.Format_RGB888).copy();self.image.setPixmap(QPixmap.fromImage(q).scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
        s=self.engine.snapshot();self.status.setText(s['status']);self.status.setStyleSheet('color:'+('#6ee4be' if s['status']=='LOCKED' else '#f3bd72'))
        self.substatus.setText(f"TARGET #{s['designated_id']+1}    •    {s['handover_count']} HANDOVERS    •    CONFIDENCE {s['confidence']:.0f}%    •    FRAME {s['frame']:06d}    •    {s['elapsed']:.1f} S")
        def fmt(v,d=1):return '—' if v is None else f'{v:.{d}f}'
        for key,val in [('fps',fmt(s['fps'],0)),('processing',fmt(s['processing_ms'])),('error',fmt(s['pointing_error'])+' px'),('centroid',fmt(s['centroid_error'])+' px'),('pan',fmt(s['pan'],2)+' / '+fmt(s['tilt'],2)+'°'),('retention',fmt(s['lock_retention'])+'%')]:self.metrics[key].setText(val)
        self.link.setText(f"{s['link']:.0f}% / {s['throughput_gbps']:.2f} Gbps" + (f"    LEAD {s['lead_px'][0]:.1f} / {s['lead_px'][1]:.1f} px" if s['lead_enabled'] else ''))
        self.source.setText(f"FPA  {w} × {h}     /     {s['mode'].upper()}     /     DETECTOR {s['detector'].upper()}")
        checks=compliance(summarize(self.engine.rows,self.engine.tracker));self.checks.setText('SPEC CHECKS     '+ '     '.join(('✓ ' if v['status']=='PASS' else '✕ ' if v['status']=='FAIL' else '— ')+v['label'].split(' ≤ ')[0].split(' < ')[0].split(' ≥ ')[0] for v in checks.values()))
        self.plot.update();self.map.update()
    def designate_at(self,x,y):
        if self.engine.last_raw is not None:
            h,w=self.engine.last_raw.shape[:2]
            try:self.engine.designate_candidate(x*w,y*h)
            except ValueError as exc:self.statusBar().showMessage(str(exc),4000)
    def toggle_xray(self):self.engine.xray=not self.engine.xray
    def toggle(self):self.running=not self.running;self.play.setText('Ⅱ  Pause' if self.running else '▶  Resume')
    def reset(self):self.replace(self.engine.config)
    def open_video(self):
        path,_=QFileDialog.getOpenFileName(self,'Open benchmark footage','','Video (*.mp4 *.avi *.mov)')
        if path:
            try:
                self.engine.open_video(path);self.running=True
                self.timer.setInterval(max(1,round(1000/self.engine.video_fps)))
            except Exception as exc:QMessageBox.warning(self,'Video error',str(exc))
    def open_truth(self):
        path,_=QFileDialog.getOpenFileName(self,'Open ground-truth CSV','','CSV (*.csv)')
        if path:
            try:
                self.engine.video_gt=load_ground_truth(path)
                if self.engine.source=='video':self.engine.seek_video(0);self.running=True
                QMessageBox.information(self,'Ground truth',f'{len(self.engine.video_gt)} labelled frames loaded.')
            except Exception as exc:QMessageBox.warning(self,'CSV error',str(exc))
    def export(self):
        try:folder=export_session(self.engine,self.output);QMessageBox.information(self,'Report exported',f'Session files saved to:\n{folder}')
        except Exception as exc:QMessageBox.warning(self,'Export error',str(exc))
    def screenshot(self):
        path,_=QFileDialog.getSaveFileName(self,'Save annotated frame','tracking_frame.png','PNG (*.png)')
        if path and self.engine.last_annotated is not None:cv2.imwrite(path,self.engine.last_annotated)
    def keyPressEvent(self,event):
        k=event.key();speed=self.engine.config.camera.max_pan_speed
        if k==Qt.Key_Space:self.engine.manual=not self.engine.manual;self.engine.command=(0,0)
        if k in (Qt.Key_W,Qt.Key_Up,Qt.Key_S,Qt.Key_Down,Qt.Key_A,Qt.Key_Left,Qt.Key_D,Qt.Key_Right):
            self.engine.manual=True;self.engine.command=(speed*(k in (Qt.Key_D,Qt.Key_Right))-speed*(k in (Qt.Key_A,Qt.Key_Left)),speed*(k in (Qt.Key_S,Qt.Key_Down))-speed*(k in (Qt.Key_W,Qt.Key_Up)))
    def keyReleaseEvent(self,event):
        if not event.isAutoRepeat() and self.engine.manual:self.engine.command=(0,0)
    def closeEvent(self,event):self.engine.close();super().closeEvent(event)

def run(engine,presets,output):
    app=QApplication.instance() or QApplication([]);app.setStyleSheet(STYLE)
    window=Window(engine,presets,output);window.show();app.exec()
