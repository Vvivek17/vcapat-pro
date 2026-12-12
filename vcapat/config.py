"""Validated, serializable scenario configuration. Units: px, seconds and degrees."""
from dataclasses import dataclass, field, asdict
import json

@dataclass
class WorldConfig:
    width: int = 2000
    height: int = 2000
    background: str = 'deep_space'
    star_density: float = 0.00006
    seed: int = 42

@dataclass
class TargetConfig:
    shape: str = 'gaussian'
    size_px: int = 10
    brightness: int = 245
    trajectory: str = 'circular'
    speed_pps: float = 60.0
    initial_position: list = field(default_factory=lambda: [1020, 1000])
    count: int = 1
    auto_handover: bool = False
    blink_hz: float = 0.0

@dataclass
class CameraConfig:
    resolution: list = field(default_factory=lambda: [640, 480])
    fov_deg: list = field(default_factory=lambda: [4.0, 3.0])
    update_hz: int = 30
    max_pan_speed: float = 5.0
    max_tilt_speed: float = 5.0

@dataclass
class DisturbanceConfig:
    atmosphere: str = 'clear'
    noise_types: list = field(default_factory=list)
    noise_std: float = 5.0
    salt_pepper_pct: float = 0.02
    camera_jitter_px: float = 0.0
    platform_motion: str = 'none'
    platform_amplitude_px: float = 0.0
    occlusion_start_s: float = -1.0
    occlusion_duration_s: float = 0.0
    turbulence_r0: float = 0.15

@dataclass
class LinkConfig:
    point_ahead: bool = False
    distance_km: float = 1_000.0
    round_trip: bool = True

@dataclass
class Scenario:
    name: str = 'Easy · Clear Orbit'
    world: WorldConfig = field(default_factory=WorldConfig)
    target: TargetConfig = field(default_factory=TargetConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    disturbance: DisturbanceConfig = field(default_factory=DisturbanceConfig)
    link: LinkConfig = field(default_factory=LinkConfig)
    detector: str = 'adaptive'
    duration_s: float = 60.0
    seed: int = 42

    def validate(self):
        assert 640 <= self.world.width <= 4000 and 480 <= self.world.height <= 4000
        assert 5 <= self.target.size_px <= 20 and 1 <= self.target.count <= 5
        assert self.target.trajectory in ('straight','circular','figure8','random','spiral','sinusoidal','leo','uav','haps','aircraft','star')
        assert all(0.5 <= f <= 30 for f in self.camera.fov_deg)
        assert self.camera.update_hz >= 20 and self.camera.max_pan_speed > 0
        assert self.disturbance.atmosphere in ('clear','haze','fog','rain','low_light','turbulence')
        assert 0 <= self.disturbance.camera_jitter_px <= 20
        assert 0 <= self.disturbance.salt_pepper_pct <= .1
        assert 0 <= self.disturbance.noise_std <= 20
        assert self.detector in ('adaptive','top_hat','template','optical_flow','auto')
        assert 10 <= self.link.distance_km <= 40_000 and isinstance(self.link.point_ahead,bool)
        assert 0.03 <= self.disturbance.turbulence_r0 <= 1.0
        return self

    def to_dict(self): return asdict(self)

    @classmethod
    def from_dict(cls, data):
        kwargs = {k:v for k,v in data.items() if k in ('name','detector','duration_s','seed')}
        for key, model in [('world',WorldConfig),('target',TargetConfig),('camera',CameraConfig),('disturbance',DisturbanceConfig),('link',LinkConfig)]:
            kwargs[key] = model(**{k:v for k,v in data.get(key,{}).items() if k in model.__dataclass_fields__})
        return cls(**kwargs).validate()

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f: return cls.from_dict(json.load(f))

    def save(self, path):
        with open(path,'w',encoding='utf-8') as f: json.dump(self.to_dict(),f,indent=2)
