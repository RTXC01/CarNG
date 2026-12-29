-- Project Stratos Phase 12 Electronics Controller (BeamNG.drive 0.41)
-- Coordinates daytime/night-dimmed DRLs, roof LED lightbar + Baja amber chase bar,
-- 7-LED progressive RPM shift-light strip, cockpit switch status LEDs, explicit
-- TCS/ESC armed vs disabled state, drive-mode dial sync, and live telemetry values
-- for both HTML5/Canvas cockpit digital displays.

local M = {}
M.type = "auxiliary"
M.defaultOrder = 95

local floor = math.floor
local deg = math.deg
local asin = math.asin
local atan2 = math.atan2

local flashTimer = 0
local currentModeName = "BAJA"
local currentModeColor = "#FF6B1A"
local currentModeDial = 0.0
local currentTcsEnabled = true
local currentEscEnabled = true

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
  local lowhigh = ev.lowhighbeam or ((lowbeam > 0.5 or highbeam > 0.5) and 1 or 0)
  local fog = ev.fog or 0
  local lightbar = ev.lightbar or 0
  local hazard = ev.hazard or 0
  local hazardEnabled = ev.hazard_enabled or 0
  local rpm = ev.rpm or 0
  local tcase = ev.transfercase_state or 0

  -- 1. Signature White LED DRL (full 2400 nits daytime; dims to 1200 nits when headlights are on)
  ev.stratos_drl = (ign >= 2 and lowhigh < 0.5) and 1 or 0
  ev.stratos_drl_night = (ign >= 2 and lowhigh >= 0.5) and 1 or 0

  -- 2. Roof Forward 24-LED Lightbar & Rear Baja Amber Chase Pods (either Fog/Aux or Lightbar toggle)
  local lbActive = ((fog > 0.5) or (lightbar > 0.5)) and (ign >= 1)
  ev.stratos_lightbar_active = lbActive and 1 or 0

  -- 3. Always-off helper so Phase 07/09 static LED backing materials stay dark behind Phase 12 optics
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

  -- 5. Clean numeric DSE intervention & explicit disabled flags (no conflation of warning vs active)
  local absAct = ((ev.absActive == true) or (ev.absActive == 1) or (ev.abs or 0) > 0.5 or (ev.isABSBrakeActive or 0) > 0.5)
  local tcsAct = ((ev.tcsActive == true) or (ev.tcsActive == 1) or (ev.isTCBrakeActive or 0) > 0.5)
  local escAct = ((ev.escActive == true) or (ev.escActive == 1) or (ev.isYCBrakeActive or 0) > 0.5)
  ev.stratos_abs_active = absAct and 1 or 0
  ev.stratos_tcs_active = tcsAct and 1 or 0
  ev.stratos_esc_active = escAct and 1 or 0
  ev.stratos_tcs_disabled = currentTcsEnabled and 0 or 1
  ev.stratos_esc_disabled = currentEscEnabled and 0 or 1
  ev.stratos_horn_active = (ev.horn == true or (ev.horn or 0) > 0.5) and 1 or 0

  -- 6. 6 Center-Dash Switch Status LEDs & Illuminated Start Ring
  ev.stratos_sw_ign = (ign >= 2 or running > 0.5) and 1 or 0
  ev.stratos_sw_lights = (lightsState > 0.5 or lowbeam > 0.5 or highbeam > 0.5) and 1 or 0
  ev.stratos_sw_lightbar = ev.stratos_lightbar_active
  ev.stratos_sw_hazard = (hazard > 0.5 or hazardEnabled > 0.5) and 1 or 0
  ev.stratos_sw_4wd = (tcase < 0.5 and ign >= 1) and 1 or 0
  -- ESC/DSE status LED: OFF when both ESC & TCS disabled; blinks on active intervention; solid ON when armed
  if ign < 2 or (not currentEscEnabled and not currentTcsEnabled) then
    ev.stratos_sw_esc = 0
  elseif escAct or tcsAct then
    ev.stratos_sw_esc = (floor(flashTimer * 6) % 2 == 0) and 1 or 0
  else
    ev.stratos_sw_esc = 1
  end
  ev.stratos_start_ring = (ign >= 1) and 1 or 0

  -- 7. Drive Mode Dial & Live Telemetry for HTML5 Cockpit Displays
  ev.stratos_drivemode_norm = currentModeDial
  ev.stratos_drivemode_name = currentModeName
  ev.stratos_drivemode_color = currentModeColor
  ev.stratos_boost_psi = ev.boost or ev.superchargerBoost or 0

  local fwd = obj:getDirectionVector()
  local up = obj:getDirectionVectorUp()
  local left = up:cross(fwd)
  local pos = obj:getPosition()
  ev.stratos_pitch_deg = deg(asin(clamp(fwd.z, -1, 1)))
  ev.stratos_roll_deg = deg(asin(clamp(left.z, -1, 1)))
  ev.stratos_heading_deg = (deg(atan2(fwd.x, fwd.y)) + 360) % 360
  ev.stratos_pos_x = pos.x
  ev.stratos_pos_y = pos.y
  ev.stratos_g_lat = (sensors.gx2 or 0) / 9.81
  ev.stratos_g_lon = (sensors.gy2 or 0) / 9.81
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
  if params.tcsEnabled ~= nil then
    currentTcsEnabled = params.tcsEnabled and true or false
    electrics.values.stratos_tcs_disabled = currentTcsEnabled and 0 or 1
  end
  if params.escEnabled ~= nil then
    currentEscEnabled = params.escEnabled and true or false
    electrics.values.stratos_esc_disabled = currentEscEnabled and 0 or 1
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
    if jbeamData.defaultTcsEnabled ~= nil then currentTcsEnabled = jbeamData.defaultTcsEnabled and true or false end
    if jbeamData.defaultEscEnabled ~= nil then currentEscEnabled = jbeamData.defaultEscEnabled and true or false end
  end
end

M.init = init
M.reset = reset
M.updateGFX = updateGFX
M.setParameters = setParameters

return M
