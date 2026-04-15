-- A-TRAC (Active Traction Control) - Off-Road Brake-Clamping Controller
-- Simulates a digital locking differential by applying brake torque to spinning
-- wheels, forcing the open differential to transfer torque to the wheel with grip.
--
-- Philosophy: Mechanical Aggressor, not Street Manager.
--   - No throttle reduction
--   - No steering coefficient penalties
--   - No velocity dead zones
--   - No temporal smoothing on sensor input
--   - Direct brakeWheel override on detected slip
--
-- Compatible with: BeamNG.drive powertrain architecture (2000Hz physics loop)

local M = {}
M.type = "auxiliary"
M.relevantDevice = "mainEngine"

-- Wheel references, populated during init
local wheels = {}
local driveAxleLeft  = nil  -- wheel object for monitored axle, left side
local driveAxleRight = nil  -- wheel object for monitored axle, right side

-- ATRAC parameters (set from JBeam data)
local atrac = {
  slipThreshold   = 2.0,    -- rad/s delta between drive wheels before intervention
  maxBrakeTorque  = 800,    -- Nm of brake clamping applied to the spinning wheel
  gainRamp        = 0.15,   -- how quickly brake torque ramps up (0-1, lower = smoother)
  axle            = "rear", -- which axle to monitor: "rear", "front", or "both"
  enabled         = true,
}

-- State: current applied brake torque per wheel (for ramped gain)
local leftBrakeCurrent  = 0
local rightBrakeCurrent = 0

-- ---------------------------------------------------------------------------
-- Utility: clamp
-- ---------------------------------------------------------------------------
local function clamp(v, lo, hi)
  return math.max(lo, math.min(hi, v))
end

-- ---------------------------------------------------------------------------
-- Core ATRAC logic — runs every GFX frame (~60Hz, fed by 2000Hz physics)
-- ---------------------------------------------------------------------------
local function updateGFX(dtSim)
  if not atrac.enabled then return end
  if not driveAxleLeft or not driveAxleRight then return end

  -- Read raw angular velocity — no smoothing, we want immediate response
  -- wheelDir corrects for left/right mounting orientation
  local avLeft  = driveAxleLeft.angularVelocity  * driveAxleLeft.wheelDir
  local avRight = driveAxleRight.angularVelocity * driveAxleRight.wheelDir

  -- Signed delta: positive means left is spinning faster
  local delta = avLeft - avRight

  -- Only intervene when a wheel is actually turning (not in a dead stop)
  -- and when the delta exceeds our threshold
  local absDelta = math.abs(delta)

  local targetLeftBrake  = 0
  local targetRightBrake = 0

  if absDelta > atrac.slipThreshold then
    -- Gain scales proportionally beyond threshold, capped at maxBrakeTorque
    -- This gives proportional response rather than bang-bang
    local gain = clamp((absDelta - atrac.slipThreshold) / atrac.slipThreshold, 0, 1)
    local brakeTorque = atrac.maxBrakeTorque * gain

    if delta > 0 then
      -- Left wheel spinning faster — clamp it
      targetLeftBrake = brakeTorque
    else
      -- Right wheel spinning faster — clamp it
      targetRightBrake = brakeTorque
    end
  end

  -- Ramp toward target — fast attack, fast release (off-road needs quick response)
  -- gainRamp controls how many frames to reach full torque
  local rampRate = atrac.gainRamp
  leftBrakeCurrent  = leftBrakeCurrent  + (targetLeftBrake  - leftBrakeCurrent)  * rampRate
  rightBrakeCurrent = rightBrakeCurrent + (targetRightBrake - rightBrakeCurrent) * rampRate

  -- Apply brake torque directly to the spinning wheel
  -- This is additive with driver braking — ATRAC fires on top of whatever the driver is doing
  driveAxleLeft.brakeTorque  = driveAxleLeft.brakeTorque  + leftBrakeCurrent
  driveAxleRight.brakeTorque = driveAxleRight.brakeTorque + rightBrakeCurrent
end

-- ---------------------------------------------------------------------------
-- Geometry helper: identify wheel positions using dot products against
-- vehicle reference vectors. Retained from original TCS approach — it works.
-- ---------------------------------------------------------------------------
local function classifyWheels()
  local avgPos = vec3(0, 0, 0)
  local count  = 0

  for _, w in pairs(powertrain.wheels) do
    local pos = vec3(v.data.nodes[w.node1].pos)
    avgPos = avgPos + pos
    count  = count + 1
  end
  if count == 0 then return end
  avgPos = avgPos * (1 / count)

  local refNodes   = v.data.refNodes[0]
  local fwdVec     = vec3(v.data.nodes[refNodes.ref].pos)  - vec3(v.data.nodes[refNodes.back].pos)
  local upVec      = vec3(v.data.nodes[refNodes.up].pos)   - vec3(v.data.nodes[refNodes.ref].pos)
  local rightVec   = fwdVec:cross(upVec)

  local classified = { FL = nil, FR = nil, RL = nil, RR = nil }

  for _, w in pairs(powertrain.wheels) do
    local wPos   = vec3(v.data.nodes[w.node1].pos)
    local wVec   = wPos - avgPos
    local dotFwd = fwdVec:dot(wVec)
    local dotRt  = rightVec:dot(wVec)

    if dotFwd >= 0 then
      classified[dotRt >= 0 and "FR" or "FL"] = w
    else
      classified[dotRt >= 0 and "RR" or "RL"] = w
    end
  end

  return classified
end

-- ---------------------------------------------------------------------------
-- Init — reads JBeam parameters and wires up wheel references
-- ---------------------------------------------------------------------------
local function init(jbeamData)
  leftBrakeCurrent  = 0
  rightBrakeCurrent = 0

  atrac.slipThreshold  = jbeamData.atracSlipThreshold  or 2.0
  atrac.maxBrakeTorque = jbeamData.atracMaxBrakeTorque or 800
  atrac.gainRamp       = jbeamData.atracGainRamp       or 0.15
  atrac.axle           = jbeamData.atracAxle           or "rear"
  atrac.enabled        = true

  -- Build wheel lookup
  wheels = {}
  for _, w in pairs(powertrain.wheels) do
    wheels[w.name] = w
  end

  local classified = classifyWheels()
  if not classified then
    log('E', 'atrac', 'Could not classify wheels — ATRAC disabled')
    atrac.enabled = false
    return
  end

  -- Wire up the axle(s) to monitor
  if atrac.axle == "rear" then
    driveAxleLeft  = classified.RL
    driveAxleRight = classified.RR
  elseif atrac.axle == "front" then
    driveAxleLeft  = classified.FL
    driveAxleRight = classified.FR
  elseif atrac.axle == "both" then
    -- For full 4WD: monitor rear axle as primary (most common slip point)
    -- Front axle intervention can be layered in a future version
    driveAxleLeft  = classified.RL
    driveAxleRight = classified.RR
  end

  if not driveAxleLeft or not driveAxleRight then
    log('E', 'atrac', 'Drive axle wheels not found for axle="' .. atrac.axle .. '" — ATRAC disabled')
    atrac.enabled = false
    return
  end

  log('I', 'atrac', string.format(
    'A-TRAC initialized | axle=%s | slipThreshold=%.1f rad/s | maxBrakeTorque=%.0f Nm | gainRamp=%.2f',
    atrac.axle, atrac.slipThreshold, atrac.maxBrakeTorque, atrac.gainRamp
  ))

  M.updateGFX = updateGFX
end

-- ---------------------------------------------------------------------------
-- Reset — called when vehicle is reset in-game
-- ---------------------------------------------------------------------------
local function reset()
  leftBrakeCurrent  = 0
  rightBrakeCurrent = 0
end

M.init      = init
M.reset     = reset
M.updateGFX = updateGFX

return M
