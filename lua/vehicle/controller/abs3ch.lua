-- Multi-Mode ABS Controller
-- Part of the Full-time 4WD Pickup Mod
--
-- Supports four channel configurations, set via "absChannelMode" in the JBeam:
--
--   "1ch"  -- 1-Channel: rear axle only (both rear wheels share one circuit)
--              Classic truck/Jeep setup. Prevents rear lockup only.
--
--   "2ch"  -- 2-Channel: front wheels only, FL and FR independent
--              Unusual but found on some platforms. Front steering stability
--              is preserved; rear can still lock.
--
--   "3ch"  -- 3-Channel: FL independent, FR independent, rear axle shared
--              Standard pickup/truck ABS through the 1990s-2000s.
--              (DEFAULT if absChannelMode is not specified)
--
--   "4ch"  -- 4-Channel: all four wheels fully independent
--              Modern full-size truck setup. Maximum braking performance
--              on mixed-traction surfaces.
--
-- In all modes: ABS automatically disengages when the center differential
-- is locked, matching real-truck behaviour.
--
-- Tuning parameters (all optional, set in the JBeam controller entry):
--   absChannelMode      (default "3ch")
--   absSlipThreshold    (default 0.12)   slip ratio that triggers intervention
--   absMinSpeedMps      (default 2.8)    inactive below this speed (~10 km/h)
--   absMinPressure      (default 0.15)   pressure floor during pulse
--   absTransfercaseName (default "transfercase")
--   flWheelIndex / frWheelIndex / rlWheelIndex / rrWheelIndex (default 0/1/2/3)

local M = {}
M.type = "auxiliary"

-- Wheel indices
local flIdx = 0
local frIdx = 1
local rlIdx = 2
local rrIdx = 3

-- Tuning
local slipThreshold  = 0.12
local releaseRate    = 22.0
local reapplyRate    = 5.0
local minPressure    = 0.15
local minSpeedMps    = 2.8

-- Mode flags (set during init, avoid per-frame string comparisons)
local frontActive      = false
local frontIndependent = false
local rearActive       = false
local rearIndependent  = false

-- Per-wheel pressure state
local pressureFL = 1.0
local pressureFR = 1.0
local pressureRL = 1.0
local pressureRR = 1.0

-- Saved base brake torques
-- Captured each frame while pressure is still 1.0 so we always multiply
-- from the original unmodified value and never compound our own reductions.
local baseTorqueFL = 0
local baseTorqueFR = 0
local baseTorqueRL = 0
local baseTorqueRR = 0

local absActive        = false
local transfercaseName = "transfercase"

-- Helpers

local function getRefSpeed()
  return math.abs(electrics.values.wheelspeed or 0)
end

local function getWheelSurfaceSpeed(idx)
  local w = wheels.wheelRotators[idx]
  if not w then return 0 end
  return math.abs(w.angularVelocity) * (w.radius or 0.38)
end

local function brakeSlip(refSpeed, wheelSpeed)
  if refSpeed < 0.1 then return 0 end
  return math.max((refSpeed - wheelSpeed) / refSpeed, 0)
end

local function isCenterDiffLocked()
  local dev = powertrain.getDevice(transfercaseName)
  if dev then
    return dev.mode == "locked"
  end
  local state = electrics.values.transfercase_state
  if state ~= nil then
    return state ~= 1
  end
  return false
end

-- Physics update

local function update(dt)
  local brakeInput = electrics.values.brake or 0
  local refSpeed   = getRefSpeed()
  local w          = wheels.wheelRotators

  -- Snapshot base torques while pressure is still 1.0
  if pressureFL >= 1.0 and w[flIdx] then baseTorqueFL = w[flIdx].brakeTorque end
  if pressureFR >= 1.0 and w[frIdx] then baseTorqueFR = w[frIdx].brakeTorque end
  if pressureRL >= 1.0 and w[rlIdx] then baseTorqueRL = w[rlIdx].brakeTorque end
  if pressureRR >= 1.0 and w[rrIdx] then baseTorqueRR = w[rrIdx].brakeTorque end

  -- Suppress ABS
  if brakeInput < 0.05 or refSpeed < minSpeedMps or isCenterDiffLocked() then
    pressureFL = math.min(pressureFL + reapplyRate * dt, 1.0)
    pressureFR = math.min(pressureFR + reapplyRate * dt, 1.0)
    pressureRL = math.min(pressureRL + reapplyRate * dt, 1.0)
    pressureRR = math.min(pressureRR + reapplyRate * dt, 1.0)
    if absActive then
      absActive = false
      electrics.values.abs = 0
    end
    return
  end

  absActive = false

  -- Front channels
  if frontActive and frontIndependent then
    local flSlip = brakeSlip(refSpeed, getWheelSurfaceSpeed(flIdx))
    if flSlip > slipThreshold then
      pressureFL = math.max(pressureFL - releaseRate * dt, minPressure)
      absActive  = true
    else
      pressureFL = math.min(pressureFL + reapplyRate * dt, 1.0)
    end

    local frSlip = brakeSlip(refSpeed, getWheelSurfaceSpeed(frIdx))
    if frSlip > slipThreshold then
      pressureFR = math.max(pressureFR - releaseRate * dt, minPressure)
      absActive  = true
    else
      pressureFR = math.min(pressureFR + reapplyRate * dt, 1.0)
    end
  end

  -- Rear channels
  if rearActive then
    if rearIndependent then
      -- 4ch: RL and RR fully independent
      local rlSlip = brakeSlip(refSpeed, getWheelSurfaceSpeed(rlIdx))
      if rlSlip > slipThreshold then
        pressureRL = math.max(pressureRL - releaseRate * dt, minPressure)
        absActive  = true
      else
        pressureRL = math.min(pressureRL + reapplyRate * dt, 1.0)
      end

      local rrSlip = brakeSlip(refSpeed, getWheelSurfaceSpeed(rrIdx))
      if rrSlip > slipThreshold then
        pressureRR = math.max(pressureRR - releaseRate * dt, minPressure)
        absActive  = true
      else
        pressureRR = math.min(pressureRR + reapplyRate * dt, 1.0)
      end
    else
      -- 1ch / 3ch: both rear wheels share one hydraulic circuit
      local rearSlip = math.max(
        brakeSlip(refSpeed, getWheelSurfaceSpeed(rlIdx)),
        brakeSlip(refSpeed, getWheelSurfaceSpeed(rrIdx))
      )
      if rearSlip > slipThreshold then
        pressureRL = math.max(pressureRL - releaseRate * dt, minPressure)
        pressureRR = pressureRL
        absActive  = true
      else
        pressureRL = math.min(pressureRL + reapplyRate * dt, 1.0)
        pressureRR = pressureRL
      end
    end
  end

  -- Apply modulated torques from saved base values
  if frontActive then
    if pressureFL < 1.0 and w[flIdx] then
      w[flIdx].brakeTorque = baseTorqueFL * pressureFL
    end
    if pressureFR < 1.0 and w[frIdx] then
      w[frIdx].brakeTorque = baseTorqueFR * pressureFR
    end
  end
  if rearActive then
    if pressureRL < 1.0 and w[rlIdx] then
      w[rlIdx].brakeTorque = baseTorqueRL * pressureRL
    end
    if pressureRR < 1.0 and w[rrIdx] then
      w[rrIdx].brakeTorque = baseTorqueRR * pressureRR
    end
  end

  electrics.values.abs = absActive and 1 or 0
end

-- Initialisation

local function init(jbeamData)
  flIdx = jbeamData.flWheelIndex  or flIdx
  frIdx = jbeamData.frWheelIndex  or frIdx
  rlIdx = jbeamData.rlWheelIndex  or rlIdx
  rrIdx = jbeamData.rrWheelIndex  or rrIdx

  transfercaseName = jbeamData.absTransfercaseName or transfercaseName
  slipThreshold    = jbeamData.absSlipThreshold    or slipThreshold
  minSpeedMps      = jbeamData.absMinSpeedMps      or minSpeedMps
  minPressure      = jbeamData.absMinPressure      or minPressure

  local mode = jbeamData.absChannelMode or "3ch"

  if mode == "1ch" then
    frontActive      = false
    frontIndependent = false
    rearActive       = true
    rearIndependent  = false
  elseif mode == "2ch" then
    frontActive      = true
    frontIndependent = true
    rearActive       = false
    rearIndependent  = false
  elseif mode == "4ch" then
    frontActive      = true
    frontIndependent = true
    rearActive       = true
    rearIndependent  = true
  else -- "3ch" default
    frontActive      = true
    frontIndependent = true
    rearActive       = true
    rearIndependent  = false
  end

  pressureFL   = 1.0
  pressureFR   = 1.0
  pressureRL   = 1.0
  pressureRR   = 1.0
  baseTorqueFL = 0
  baseTorqueFR = 0
  baseTorqueRL = 0
  baseTorqueRR = 0
  absActive    = false
  electrics.values.abs = 0

  log("I", "abs3ch.init", string.format(
    "ABS ready — mode:%s | wheels FL:%d FR:%d RL:%d RR:%d | device:'%s' | slip:%.2f",
    mode, flIdx, frIdx, rlIdx, rrIdx, transfercaseName, slipThreshold
  ))
end

local function reset()
  pressureFL   = 1.0
  pressureFR   = 1.0
  pressureRL   = 1.0
  pressureRR   = 1.0
  baseTorqueFL = 0
  baseTorqueFR = 0
  baseTorqueRL = 0
  baseTorqueRR = 0
  absActive    = false
  electrics.values.abs = 0
end

M.init   = init
M.reset  = reset
M.update = update

return M
