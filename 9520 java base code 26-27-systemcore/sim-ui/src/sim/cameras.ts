// Camera settings the UI owns and sends to /Sim/Control/cam/<key>/*
// (CoprocessorSim / DepthCameraSim read them).
export type CamKey = 'minipc' | 'jetson' | 'depth';

export interface CamSettings {
  enabled: boolean;
  noise: number;           // × the noise model
  latencyMs: number;
  dropPct: number;         // % of frames lost
  mountErrX: number;       // m — where the camera really is vs where the code thinks
  mountErrY: number;
  mountErrYawDeg: number;
}

export const CAM_LABEL: Record<CamKey, string> = {
  minipc: 'Mini PC — AprilTag cameras',
  jetson: 'Jetson — AprilTag camera',
  depth: 'Jetson — depth camera (pieces + obstacles)',
};

export const CAM_HINT: Record<CamKey, string> = {
  minipc: 'The MiniPc_Component service: four 100° tag cameras, one on each corner facing out, publishing /MiniPCVision/<camera>/botpose. MiniPcVision fuses them into the pose estimate, exactly as on the robot.',
  jetson: 'The optional extra tag camera on the Jetson (/JetsonVision/<camera>/botpose). Off by default, like on the robot.',
  depth: 'ZED X Mini / Orbbec + YOLO, front only (90° view): game pieces and obstacles (other robots, walls) it can see, robot-relative, at /JetsonVision/depth/... JetsonDepthVision turns them into the field map the autonomy uses.',
};

export const CAM_DEFAULTS: Record<CamKey, CamSettings> = {
  minipc: { enabled: true, noise: 1, latencyMs: 30, dropPct: 0, mountErrX: 0, mountErrY: 0, mountErrYawDeg: 0 },
  jetson: { enabled: false, noise: 1, latencyMs: 30, dropPct: 0, mountErrX: 0, mountErrY: 0, mountErrYawDeg: 0 },
  depth: { enabled: true, noise: 1, latencyMs: 60, dropPct: 0, mountErrX: 0, mountErrY: 0, mountErrYawDeg: 0 },
};

/** Camera group index in /Sim/Vision/cams → key. */
export const CAM_GROUPS: CamKey[] = ['minipc', 'jetson', 'depth'];

export interface FuelSettings {
  preload: number; minDistM: number; maxDistM: number;
  capacity: number;    // FUEL the robot can hold (TO MEASURE)
  intakeRate: number;  // balls per second the intake can swallow (TO MEASURE)
}
export const FUEL_DEFAULTS: FuelSettings = { preload: 8, minDistM: 1.5, maxDistM: 5.5, capacity: 40, intakeRate: 10 };

export const SHOT_REASON = ['scored', 'missed — aim off', 'missed — too close', 'missed — too far', 'missed — flywheel too slow'];
