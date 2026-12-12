"""ROI-based virtual camera: the 2000² world is generated once, not each frame."""
import math
import cv2
import numpy as np
from .trajectories import Trajectory
from .physics import PhaseScreen

class World:
    def __init__(self,c):
        self.c=c; rng=np.random.default_rng(c.seed)
        if c.background=='sky':
            line=np.linspace(36,70,c.height,dtype=np.uint8)[:,None]
            self.image=np.repeat(line,c.width,axis=1)
        else: self.image=np.full((c.height,c.width),8 if c.background=='deep_space' else 25,np.uint8)
        n=int(c.width*c.height*c.star_density)
        xs=rng.integers(0,c.width,n); ys=rng.integers(0,c.height,n)
        self.image[ys,xs]=rng.integers(25,115,n,dtype=np.uint8)

    def view(self,cx,cy,w,h):
        # Affine remap with a dark constant border. Camera centre is independent of world origin.
        matrix=np.float32([[1,0,cx-w/2],[0,1,cy-h/2]])
        return cv2.warpAffine(self.image,matrix,(w,h),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP,borderValue=5)

class Simulator:
    def __init__(self,config):
        self.c=config; self.world=World(config.world); self.rng=np.random.default_rng(config.seed)
        self.targets=[Trajectory(config.target,config.world,config.seed,i) for i in range(config.target.count)]
        self.cx=config.world.width/2; self.cy=config.world.height/2
        self.pan=self.tilt=0.; self.pan_velocity=self.tilt_velocity=0.
        self.t=0.; self.positions=[]; self.last_truths=[]; self.jitter=(0,0)
        self.phase_screen = PhaseScreen(config.seed + 7)

    def point(self,pan_speed,tilt_speed,dt):
        c=self.c.camera
        self.pan_velocity=float(np.clip(pan_speed,-c.max_pan_speed,c.max_pan_speed))
        self.tilt_velocity=float(np.clip(tilt_speed,-c.max_tilt_speed,c.max_tilt_speed))
        self.pan+=self.pan_velocity*dt; self.tilt+=self.tilt_velocity*dt
        w,h=c.resolution
        self.cx=np.clip(self.c.world.width/2+self.pan*w/c.fov_deg[0],0,self.c.world.width)
        self.cy=np.clip(self.c.world.height/2+self.tilt*h/c.fov_deg[1],0,self.c.world.height)

    def frame(self,dt):
        self.t+=dt; c=self.c; w,h=c.camera.resolution
        d=c.disturbance; self.positions=[tr.step(self.t,dt) for tr in self.targets]
        px=py=0.
        a=d.platform_amplitude_px; t=self.t
        if d.platform_motion=='linear': px=a*math.sin(t*.4)
        elif d.platform_motion=='circular': px,py=a*math.cos(t),a*math.sin(t)
        elif d.platform_motion=='sinusoidal': px,py=a*math.sin(t*2),a*math.sin(t*1.2)
        elif d.platform_motion=='random': px,py=self.rng.uniform(-a,a,2)
        elif d.platform_motion=='figure8': px,py=a*math.sin(t),a*math.sin(2*t)*.5
        j=d.camera_jitter_px
        self.jitter=(float(self.rng.uniform(-j,j)),float(self.rng.uniform(-j,j)))
        ox=self.cx+px+self.jitter[0]; oy=self.cy+py+self.jitter[1]
        image=self.world.view(ox,oy,w,h)
        truths=[]
        occult=d.occlusion_start_s>=0 and d.occlusion_start_s<=t<d.occlusion_start_s+d.occlusion_duration_s
        for i,(tx,ty) in enumerate(self.positions):
            x=tx-ox+w/2; y=ty-oy+h/2
            visible=(0<=x<w and 0<=y<h and not (occult and i==0))
            if c.target.blink_hz>0 and math.sin(2*math.pi*c.target.blink_hz*t)<-.65: visible=False
            truths.append((x,y,visible))
            if visible: self._draw_beacon(image,x,y,c.target.size_px,c.target.brightness,c.target.shape)
        self.last_truths=truths
        image=self._disturb(image)
        return image,truths

    @staticmethod
    def _draw_beacon(im,x,y,size,brightness,shape):
        r=max(3,size//2); ix=int(round(x)); iy=int(round(y))
        xa=max(0,ix-r*3); xb=min(im.shape[1],ix+r*3+1)
        ya=max(0,iy-r*3); yb=min(im.shape[0],iy+r*3+1)
        if xa>=xb or ya>=yb:return
        yy,xx=np.mgrid[ya:yb,xa:xb]; rr=(xx-x)**2+(yy-y)**2
        if shape=='square': intensity=np.where((abs(xx-x)<=r)&(abs(yy-y)<=r),brightness,0)
        elif shape=='circle': intensity=np.where(rr<=r*r,brightness,0)
        elif shape=='airy':
            z=np.sqrt(rr)/(r*.7); intensity=brightness*(np.sinc(z)**2)
        else: intensity=brightness*np.exp(-rr/(2*(max(1,r*.55)**2)))
        roi=im[ya:yb,xa:xb]; np.maximum(roi,np.uint8(np.clip(intensity,0,255)),out=roi)

    def _disturb(self,im):
        d=self.c.disturbance; atmosphere=d.atmosphere
        if atmosphere=='haze': im=cv2.GaussianBlur(im,(5,5),1.1); im=cv2.convertScaleAbs(im,alpha=.70,beta=12)
        elif atmosphere=='fog': im=cv2.GaussianBlur(im,(9,9),2.3); im=cv2.convertScaleAbs(im,alpha=.43,beta=15)
        elif atmosphere=='low_light': im=cv2.convertScaleAbs(im,alpha=.38,beta=0)
        elif atmosphere=='rain':
            im=im.copy(); h,w=im.shape
            for _ in range(95):
                x=int(self.rng.integers(0,w)); y=int(self.rng.integers(0,h)); cv2.line(im,(x,y),(min(w-1,x+4),min(h-1,y+13)),int(self.rng.integers(28,75)),1)
        elif atmosphere=='turbulence':
            h,w=im.shape
            dx,dy=self.phase_screen.step(d.turbulence_r0)
            fx=cv2.resize(dx,(w,h));fy=cv2.resize(dy,(w,h))
            yy,xx=np.mgrid[:h,:w].astype('float32')
            im=cv2.remap(im,xx+fx,yy+fy,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REFLECT)
        if 'poisson' in d.noise_types: im=self.rng.poisson(im.astype('float32')).clip(0,255).astype('uint8')
        if 'gaussian' in d.noise_types and d.noise_std>0: im=np.clip(im.astype('float32')+self.rng.normal(0,d.noise_std,im.shape),0,255).astype('uint8')
        if 'salt_pepper' in d.noise_types:
            mask=self.rng.random(im.shape); im=im.copy(); im[mask<d.salt_pepper_pct/2]=0; im[(mask>=d.salt_pepper_pct/2)&(mask<d.salt_pepper_pct)]=255
        return im
