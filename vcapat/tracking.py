"""Classical CV detectors, subpixel centroiding, CV Kalman filter and PID."""
from dataclasses import dataclass,field
import cv2
import numpy as np

@dataclass
class Detection:
    x: float=0.
    y: float=0.
    confidence: float=0.
    bbox: tuple=(0,0,0,0)
    candidates: list=field(default_factory=list)
    debug: object=None
    @property
    def found(self): return self.confidence>0

class Detector:
    def __init__(self,mode='adaptive'):
        self.mode=mode; self.previous=None; self.point=None

    def detect(self,frame,prediction=None,gate_px=None):
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY) if frame.ndim==3 else frame
        mode=self.mode
        if mode=='auto': mode='top_hat' if np.std(gray)>25 else 'adaptive'
        if mode=='optical_flow' and self.previous is not None and self.point is not None:
            p,status,_=cv2.calcOpticalFlowPyrLK(self.previous,gray,np.array([[self.point]],dtype=np.float32),None,winSize=(23,23))
            if status is not None and status[0,0] and 0<=p[0,0,0]<gray.shape[1] and 0<=p[0,0,1]<gray.shape[0]:
                x,y=map(float,p[0,0]); local=gray[max(0,int(y)-4):int(y)+5,max(0,int(x)-4):int(x)+5]
                if local.size and local.max()>max(34,float(np.median(gray))+23):
                    self.previous=gray.copy();self.point=(x,y)
                    return Detection(x,y,.70,(int(x)-5,int(y)-5,10,10),[],None)
        smooth=cv2.GaussianBlur(gray,(5,5),.9)
        if mode=='top_hat':
            feature=cv2.morphologyEx(smooth,cv2.MORPH_TOPHAT,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(21,21)))
            threshold=max(14,float(feature.mean()+3.0*feature.std()))
        elif mode=='template':
            yy,xx=np.mgrid[-5:6,-5:6]; kernel=np.exp(-(xx*xx+yy*yy)/(2*2.1**2)).astype('float32'); kernel-=kernel.mean()
            response=cv2.filter2D(smooth.astype('float32'),-1,kernel)
            response=cv2.normalize(response,None,0,255,cv2.NORM_MINMAX).astype('uint8')
            feature=response; threshold=max(90,float(response.mean()+3*response.std()))
        else:
            feature=smooth; threshold=max(29,float(np.median(smooth)+3.2*smooth.std()))
        mask=(feature>threshold).astype('uint8')
        # Remove single-pixel star and salt noise while keeping a 5px beacon.
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((2,2),np.uint8))
        n,labels,stats,centers=cv2.connectedComponentsWithStats(mask,8)
        candidates=[]; best=None; bestscore=-1
        for i in range(1,n):
            x,y,w,h,area=map(int,stats[i])
            if area<3 or area>700 or w>48 or h>48 or min(w,h)<2:continue
            box=gray[y:y+h,x:x+w].astype('float32')
            base=float(np.median(gray[max(0,y-8):min(gray.shape[0],y+h+8),max(0,x-8):min(gray.shape[1],x+w+8)]))
            bright=float(box.max()-base)
            if bright<15:continue
            weights=np.maximum(box-base,0)**1.4
            total=float(weights.sum())
            if total<1:continue
            yy,xx=np.mgrid[y:y+h,x:x+w]; cx=float((xx*weights).sum()/total); cy=float((yy*weights).sum()/total)
            shape=min(w,h)/max(w,h)
            area_score=min(1.,area/20); brightness=min(1.,bright/170)
            compactness=float(area/(w*h))
            score=.23*area_score+.39*brightness+.21*shape+.17*compactness
            dist=0.
            if prediction is not None:
                dist=float(np.hypot(cx-prediction[0],cy-prediction[1]));score-=min(.58,dist/300)
            candidate={'x':round(cx,2),'y':round(cy,2),'score':round(max(0,score),3),'area':area,'brightness':round(bright,1),'distance':round(dist,1),'bbox':(x,y,w,h)}
            candidates.append(candidate)
            if (gate_px is None or prediction is None or dist<=gate_px) and score>bestscore:
                bestscore=score;best=(cx,cy,(x,y,w,h))
        candidates.sort(key=lambda k:k['score'],reverse=True)
        self.previous=gray.copy()
        if best is None or bestscore<.28:
            self.point=None
            return Detection(candidates=candidates[:15],debug=mask)
        self.point=(best[0],best[1])
        return Detection(best[0],best[1],float(np.clip(bestscore,0,1)),best[2],candidates[:15],mask)

class Kalman:
    def __init__(self):self.state=None;self.P=np.eye(4)*40
    def predict(self,dt):
        if self.state is None:return None
        F=np.array([[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]],float)
        q=12.; G=np.array([[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]])
        self.state=F@self.state;self.P=F@self.P@F.T+q*(G@G.T)+np.eye(4)*.03
        return self.state[:2].copy()
    def update(self,x,y):
        z=np.array([x,y],float)
        if self.state is None:self.state=np.array([x,y,0,0],float);return self.state.copy()
        H=np.array([[1,0,0,0],[0,1,0,0]],float);S=H@self.P@H.T+np.eye(2)*5
        K=self.P@H.T@np.linalg.inv(S);self.state=self.state+K@(z-H@self.state)
        self.P=(np.eye(4)-K@H)@self.P
        return self.state.copy()

class Tracker:
    def __init__(self):
        self.kalman=Kalman();self.state='SEARCHING';self.hits=0;self.misses=0;self.first_lock=None
        self.lost_at=None;self.reacquisitions=[];self.losses=0;self.confidence=0.
    def step(self,detection,t,dt):
        prediction=self.kalman.predict(dt)
        if detection.found:
            self.kalman.update(detection.x,detection.y);self.hits+=1;self.misses=0
            if self.state=='SEARCHING':self.state='ACQUIRING'
            if self.state in ('COASTING','REACQUIRING'):
                if self.lost_at is not None:self.reacquisitions.append(t-self.lost_at)
                self.lost_at=None;self.state='LOCKED';self.hits=3
            if self.state=='ACQUIRING' and self.hits>=3:
                self.state='LOCKED'
                if self.first_lock is None:self.first_lock=t
        else:
            self.hits=0;self.misses+=1
            if self.state=='LOCKED' and self.misses>=5:
                self.state='COASTING';self.lost_at=t;self.losses+=1
            elif self.state=='COASTING' and self.misses>=20:self.state='REACQUIRING'
            elif self.state=='ACQUIRING':self.state='SEARCHING'
        self.confidence=float(np.clip((.55+detection.confidence*.45 if detection.found else self.confidence*.89),0,1))
        return prediction

class PID:
    def __init__(self,kp=10.0,ki=.3,kd=.12,limit=5.):
        self.kp=kp;self.ki=ki;self.kd=kd;self.limit=limit;self.integral=0.;self.prev=None
    def step(self,error,dt):
        if abs(error)<.0015:error=0.
        derivative=0. if self.prev is None else (error-self.prev)/max(dt,.001)
        self.prev=error
        tentative=np.clip(self.integral+error*dt,-self.limit/max(self.ki,.01),self.limit/max(self.ki,.01))
        raw=self.kp*error+self.ki*tentative+self.kd*derivative
        if abs(raw)<self.limit or np.sign(raw)!=np.sign(error):self.integral=tentative
        return float(np.clip(self.kp*error+self.ki*self.integral+self.kd*derivative,-self.limit,self.limit))
