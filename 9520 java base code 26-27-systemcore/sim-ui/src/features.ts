// Which simulator parts work with THIS robot code.
//
// The UI keeps every part of the full 9520 simulator. Parts that need robot
// code this project doesn't have yet are shown greyed out and marked
// "unavailable", with what they need. The robot sim publishes what it supports
// as /Sim/Features (SimManager.FEATURES); without a robot sim connected, the
// defaults below (this project) are used.
import { useNT } from './nt/store';

export type FeatureKey =
  | 'drive' | 'drift' | 'clock' | 'fields' | 'handCoded'
  | 'pathplanner' | 'cameras' | 'depth' | 'fieldFuel' | 'mechanisms' | 'fuel';

export interface FeatureInfo {
  label: string;
  /** What it does (available) / what the robot code needs for it (unavailable). */
  what: string;
  needs: string;
}

export const FEATURES: Record<FeatureKey, FeatureInfo> = {
  drive:       { label: 'Drivetrain sim (truth vs estimate)', what: 'CTRE swerve sim, place / kidnap / sync truth, test drives', needs: 'CommandSwerveDrivetrain sim hooks' },
  drift:       { label: 'Drift model', what: 'Wheel slip, wheel scale and gyro error between estimate and truth', needs: 'CommandSwerveDrivetrain telemetry listener' },
  clock:       { label: 'Pause / step', what: 'Freeze robot time and step one 20 ms loop', needs: 'CommandSwerveDrivetrain sim thread on WPILib time' },
  fields:      { label: 'Fields (2026 / B8)', what: '2026 REBUILT field or the B8 practice space', needs: '—' },
  handCoded:   { label: 'Hand-coded autos', what: 'Play the autos written in RobotContainer', needs: 'RobotContainer.getHandCodedAutos() / setAutonomousOverride()' },
  pathplanner: { label: 'PathPlanner autos & paths', what: 'Plan tab ▶ Run this / exact ◷ Preview, Auto + Path in the Run tab, plan + setpoint layers, named commands',
                 needs: 'PathPlannerLib vendordep, AutoBuilder configured in CommandSwerveDrivetrain, deploy/pathplanner/settings.json, and the PathLogging / PlanPreview sim classes' },
  cameras:     { label: 'AprilTag cameras (Systemcore USB ports)', what: 'Simulated Systemcore tag cameras publishing the real NT topics; SystemcoreVision corrects the estimate; camera cones, sightlines, reported poses',
                 needs: 'SystemcoreVision in the robot code and the SystemcoreCameraSim sim class' },
  depth:       { label: 'Depth camera + autonomy (game pieces, obstacles)', what: 'Game pieces and other robots on the field, the Jetson depth camera, collision risk, avoidance and the piece-collecting auto',
                 needs: 'JetsonDepthVision + frc.robot.autonomy in the robot code and the SimWorldObjects / DepthCameraSim sim classes' },
  fieldFuel:   { label: 'FUEL on the field (physics)', what: 'The 504 match FUEL staged (NEUTRAL ZONE, DEPOTs, OUTPOST CHUTEs), rolling and pushed by every robot; the depth camera sees it. On/off in the game-pieces panel',
                 needs: 'The FieldFuel sim class' },
  mechanisms:  { label: 'Mechanisms (shooter, feeder, intake, arm, climbers)', what: 'Motor physics and gauges for the non-drive TalonFX motors',
                 needs: 'Mechanism subsystems with CAN IDs, and the MechanismSims sim class' },
  fuel:        { label: 'FUEL scoring (shooter, intake)', what: 'Shots into the HUB, scoring, the real intake on/off',
                 needs: 'A shooter + intake in the robot code, and the FuelSim sim class' },
};

/** This project's robot code (used until the robot sim says otherwise). */
const DEFAULT_AVAILABLE: FeatureKey[] = ['drive', 'drift', 'clock', 'fields', 'handCoded', 'pathplanner', 'cameras', 'depth', 'fieldFuel'];

const EMPTY: string[] = [];

/** The features the connected robot sim supports (or this project's defaults). */
export function useFeatures(): Set<FeatureKey> {
  const fromRobot = useNT<string[]>('/Sim/Features', EMPTY);
  return new Set((fromRobot.length ? fromRobot : DEFAULT_AVAILABLE) as FeatureKey[]);
}

export function useFeature(key: FeatureKey): boolean {
  return useFeatures().has(key);
}

/** Tooltip / note text for something that is unavailable. */
export function unavailableNote(key: FeatureKey): string {
  return `Unavailable in this robot code. Needs: ${FEATURES[key].needs}.`;
}
