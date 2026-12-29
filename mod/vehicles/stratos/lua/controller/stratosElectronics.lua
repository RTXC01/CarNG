-- Project Stratos Phase 12 Electronics Controller (BeamNG.drive 0.41)
-- Coordinates DRLs, roof LED lightbar + Baja amber chase bar, 7-LED progressive
-- RPM shift-light strip, cockpit switch status LEDs, drive-mode dial sync,
-- and live telemetry values for both HTML5/Canvas cockpit digital displays.

local M = {}
M.type = "auxiliary"
M.defaultOrder = 95

local min = math.min
local max = math.max
local floor = math.floor
local abs = math.abs
local deg = math.deg
local asin = math.asin
local atan2 = math.atan2

local flashTimer = 0
local currentModeName = "BAJA"
local currentModeColor = "#FF6B1A"
local currentModeDial = 0.0

local function clamp(x, lo, hi)
  if x < lo then return lo end
  if x > hi then return hi end
  return x
end

local function updateGFX(dt)
  flashTimer = flashTimer + dt
  local ev = electrics.values

  local ign = ev.ignitionLevel or 0
  local running = (ev.engineRunning or ev.running or 0)
  local lightsState = ev.lights_state or ev.lights or 0
  local lowbeam = ev.lowbeam or 0
  local highbeam = ev.highbeam or 0
  local fog = ev.fog or 0
  local lightbar = ev.lightbar or 0
  local hazard = ev.hazard or 0
  local hazardEnabled = ev.hazard_enabled or 0
  local rpm = ev.rpm or 0
  local tcase = ev.transfercase_state or 0

  -- 1. Signature White LED DRL (active whenever ignition >= 2, dims slightly when lowbeam on)
  ev.stratos_drl = (ign >= 2) and 1 or 0

  -- 2. Roof Forward 24-LED Lightbar & Rear Baja Amber Chase Pods (either Fog/Aux or Lightbar toggle)
  local lbActive = ((fog > 0.5) or (lightbar > 0.5)) and (ign >= 1)
  ev.stratos_lightbar_active = lbActive and 1 or 0

  -- 3. Always-off helper so Phase 07 static LED backing materials stay dark behind split Phase 12 optics
  ev.stratos_backing_off = 0

  -- 4. 7-LED Progressive RPM Shift-Light Strip (4800 -> 6450 rpm; redline strobe >= 6550 rpm)
  local redlineFlash = (rpm >= 6550) and ((floor(flashTimer * 12) % 2) == 0)
  local thresholds = {4800, 5100, 5400, 5700, 6000, 6250, 6450}
  for i = 1, 7 do
    local lit = 0
    if ign >= 2 then
      if rpm >= 6550 then
        lit = redlineFlash and 1 or 0
      elseif rpm >= thresholds[i] then
        lit = 1
      end
    end
    ev["stratos_shift_led_" .. i] = lit
  end

  -- 5. 6 Center-Dash Switch Status LEDs & Illuminated Start Ring
  ev.stratos_sw_ign = (ign >= 2 or running > 0.5) and 1 or 0
  ev.stratos_sw_lights = (lightsState > 0.5 or lowbeam > 0.5 or highbeam > 0.5) and 1 or 0
  ev.stratos_sw_lightbar = ev.stratos_lightbar_active
  ev.stratos_sw_hazard = (hazard > 0.5 or hazardEnabled > 0.5) and 1 or 0
  -- transfercase_state == 0 means 4WD Locked Center; == 1 means 2WD Prerunner
  ev.stratos_sw_4wd = (tcase < 0.5 and ign >= 1) and 1 or 0
  local escWarn = (ev.esc or 0) > 0.5 or (ev.tcs or 0) > 0.5
  ev.stratos_sw_esc = (ign >= 2 and not escWarn) and 1 or ((ign >= 2 and escWarn and (floor(flashTimer * 6) % 2 == 0)) and 1 or 0)
  ev.stratos_start_ring = (ign >= 1) and 1 or 0

  -- 6. Drive Mode Dial & Live Telemetry for HTML5 Cockpit Displays
  ev.stratos_drivemode_norm = currentModeDial
  ev.stratos_drivemode_name = currentModeName
  ev.stratos_drivemode_color = currentModeColor

  -- Supercharger boost in PSI (BeamNG electrics.values.boost is already in PSI when supercharger active; fallback superchargerBoost)
  local boostPsi = ev.boost or ev.superchargerBoost or 0
  ev.stratos_boost_psi = boostPsi

  -- Live orientation (pitch, roll, heading), G-loads, and world XY for Co-Driver Baja GPS/Inclinometer
  local fwd = obj:getDirectionVector()
  local up = obj:getDirectionVectorUp()
  local left = up:cross(fwd)
  local pitchDeg = deg(asin(clamp(fwd.z, -1, 1)))
  local rollDeg = deg(asin(clamp(left.z, -1, 1)))
  local headingDeg = (deg(atan2(fwd.x, fwd.y)) + 360) % 360
  local pos = obj:getPosition()

  ev.stratos_pitch_deg = pitchDeg
  ev.stratos_roll_deg = rollDeg
  ev.stratos_heading_deg = headingDeg
  ev.stratos_pos_x = pos.x
  ev.stratos_pos_y = pos.y
  ev.stratos_g_lat = (sensors.gx2 or 0) / 9.81
  ev.stratos_g_lon = (sensors.gy2 or 0) / 9.81

  -- Clean numeric flags for HTML gauges (genericGauges sends 0 when nil; BeamNG absActive/tcsActive/escActive may be boolean!)
  ev.stratos_abs_active = ((ev.absActive == true) or (ev.absActive == 1) or (ev.abs or 0) > 0.5 or (ev.isABSBrakeActive or 0) > 0.5) and 1 or 0
  ev.stratos_tcs_active = ((ev.tcsActive == true) or (ev.tcsActive == 1) or (ev.isTCBrakeActive or 0) > 0.5) and 1 or 0
  ev.stratos_esc_active = ((ev.escActive == true) or (ev.escActive == 1) or (ev.isYCBrakeActive or 0) > 0.5) and 1 or 0
  ev.stratos_horn_active = (ev.horn == true or (ev.horn or 0) > 0.5) and 1 or 0
end

local function setParameters(params)
  if not params then return end
  if params.modeName then
    currentModeName = tostring(params.modeName)
    electrics.values.stratos_drivemode_name = currentModeName
  end
  if params.modeColor then
    currentModeColor = tostring(params.modeColor)
    electrics.values.stratos_drivemode_color = currentModeColor
  end
  if params.dialNorm ~= nil then
    currentModeDial = tonumber(params.dialNorm) or 0.0
    electrics.values.stratos_drivemode_norm = currentModeDial
  end
end

local function reset()
  flashTimer = 0
end

local function init(jbeamData)
  flashTimer = 0
  if jbeamData then
    if jbeamData.defaultModeName then currentModeName = tostring(jbeamData.defaultModeName) end
    if jbeamData.defaultModeColor then currentModeColor = tostring(jbeamData.defaultModeColor) end
    if jbeamData.defaultDialNorm ~= nil then currentModeDial = tonumber(jbeamData.defaultDialNorm) or 0.0 end
  end
end

M.init = init
M.reset = reset
M.updateGFX = updateGFX
M.setParameters = setParameters

return M
