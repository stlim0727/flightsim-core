export const MD500_GROUND_IDLE_COLLECTIVE = 0.10;
export const MD500_SKID_CLEARANCE_M = 0.02;
export const MD500_GROUND_SPAWN_AGL_M = 6.0;

/**
 * Pure spawn-state calculation for the MD 500 helicopter.
 *
 * Fixed-wing runway presets place aircraft at airliner gear height (~3.5 m AGL)
 * with throttle=0. When mapped directly onto HelicopterPhysics, that causes an
 * immediate freefall / negative-collective slam into the runway and triggers a
 * false terrain/tail-rotor strike within <1 s of start.
 */
export function computeMD500SpawnState({
  positionY = 0,
  groundY = 0,
  skidBottomY = -1.378,
  throttle = 0,
  velocity = [0, 0, 0],
  isGroundHint = false,
} = {}) {
  const safeGroundY = Number.isFinite(groundY) ? groundY : 0;
  const safePosY = Number.isFinite(positionY) ? positionY : safeGroundY - skidBottomY;
  const minGroundY = safeGroundY - skidBottomY + MD500_SKID_CLEARANCE_M;
  const rawAgl = safePosY - minGroundY;
  const isGroundSpawn = Boolean(isGroundHint) || rawAgl < MD500_GROUND_SPAWN_AGL_M;
  const y = isGroundSpawn ? minGroundY : safePosY;
  const agl = Math.max(0, y + skidBottomY - safeGroundY);
  const onGround = isGroundSpawn || agl < 0.25;
  const nextVelocity = isGroundSpawn
    ? [0, 0, 0]
    : [velocity[0] ?? 0, velocity[1] ?? 0, velocity[2] ?? 0];
  const nextThrottle = isGroundSpawn && throttle < 0.05
    ? MD500_GROUND_IDLE_COLLECTIVE
    : throttle;

  return {
    isGroundSpawn,
    y,
    agl,
    onGround,
    velocity: nextVelocity,
    throttle: nextThrottle,
  };
}
