-- Project Stratos Phase 12 Live Dynamic Electronics Verification Runner (BeamNG.drive 0.41)
-- Executes deterministic ABS (ON vs OFF) and TCS/ESC (STREET vs ALL OFF) runs on Gridmap V2
-- and writes millisecond-accurate telemetry JSON files under temp/p12_<name>.json.

local RUNS = {
  abs_on = {
    name = "abs_on",
    kind = "abs_brake",
    mode = "baja",
    tcase = "4wd",
    absMode = "realistic",
    targetKmh = 95.0,
    brakeSteer = 0.18,
  },
  abs_off = {
    name = "abs_off",
    kind = "abs_brake",
    mode = "baja",
    tcase = "4wd",
    absMode = "off",
    targetKmh = 95.0,
    brakeSteer = 0.18,
  },
  tcs_esc_street = {
    name = "tcs_esc_street",
    kind = "tcs_esc",
    mode = "street",
    tcase = "2wd",
    absMode = "realistic",
  },
  tcs_esc_off = {
    name = "tcs_esc_off",
    kind = "tcs_esc",
    mode = "off",
    tcase = "2wd",
    absMode = "realistic",
  },
}

local function wheelAVs()
  local av = {}
  for _, w in pairs(wheels.wheels) do
    av[w.name] = math.abs(w.angularVelocity or 0)
  end
  return av
end

local function hookController()
  local orig = rawget(_G, "_p12OrigCtrlUpdateGFX")
  if not orig then
    orig = controller.updateGFX
    rawset(_G, "_p12OrigCtrlUpdateGFX", orig)
  end
  controller.updateGFX = function(dt)
    orig(dt)
    local st = rawget(_G, "_p12ActiveDyn")
    if st and not st.done then
      st.step(dt)
    end
  end
  return true
end

rawset(_G, "startStratosDyn", function(runKey)
  local cfg = RUNS[runKey]
  if not cfg then
    log("E", "p12_dyn", "Unknown runKey: " .. tostring(runKey))
    return "unknown"
  end
  if not hookController() then return "no_controller" end

  local dm = controller.getController("driveModes")
  local tc = controller.getController("transfercaseControl")
  if cfg.mode and dm then dm.setDriveMode(cfg.mode) end
  if cfg.tcase and tc then tc.setDriveMode(cfg.tcase) end
  if cfg.absMode == "off" then
    wheels.setABSBehavior("off")
  else
    wheels.setABSBehavior("realistic")
  end

  input.event("parkingbrake", 0.0, 2)
  input.event("brake", 0.0, 2)
  input.event("throttle", 0.0, 2)
  input.event("steering", 0.0, 2)
  controller.mainController.setGearboxMode("realistic")
  controller.mainController.shiftToGearIndex(2)

  local state = {
    name = cfg.name,
    kind = cfg.kind,
    mode = cfg.mode,
    tcase = cfg.tcase,
    absMode = cfg.absMode,
    phase = "accel",
    t = 0,
    tBrake = 0,
    done = false,
    brakeStartPos = nil,
    brakeStartHeading = nil,
    brakeStartSpeedKmh = 0,
    absActiveFrames = 0,
    brakeFrames = 0,
    tcsActiveFrames = 0,
    escActiveFrames = 0,
    tcBrakeFrames = 0,
    ycBrakeFrames = 0,
    minWheelAVAbove15 = 9999,
    lockedWheelFramesAbove15 = 0,
    maxWheelSlip = 0,
    maxYawRate = 0,
    maxSpeedKmh = 0,
    samples = {},
    sampleAcc = 0,
  }
  rawset(_G, "_p12ActiveDyn", state)

  state.step = function(dt)
    local st = state
    if not st or st.done then return end
    st.t = st.t + dt
    local ev = electrics.values
    local spd = math.abs(ev.airspeed or 0)
    local spdKmh = spd * 3.6
    if spdKmh > st.maxSpeedKmh then st.maxSpeedKmh = spdKmh end

    local av = wheelAVs()
    local minAV = math.min(av.FL or 999, av.FR or 999, av.RL or 999, av.RR or 999)
    local maxRearAV = math.max(av.RL or 0, av.RR or 0)
    local rearLin = maxRearAV * 0.4953
    local slip = (rearLin - spd) / math.max(spd, 2.0)
    if slip > st.maxWheelSlip then st.maxWheelSlip = slip end
    local yawRate = math.abs(obj:getYawAngularVelocity() or 0)
    if yawRate > st.maxYawRate then st.maxYawRate = yawRate end

    local tcsNow = (ev.tcsActive == true or ev.tcsActive == 1 or (ev.isTCBrakeActive or 0) > 0.5)
    local escNow = (ev.escActive == true or ev.escActive == 1 or (ev.isYCBrakeActive or 0) > 0.5)
    local absNow = (ev.absActive == true or ev.absActive == 1 or (ev.abs or 0) > 0.5 or (ev.isABSBrakeActive or 0) > 0.5)
    local flCoef = wheels.wheels[0] and wheels.wheels[0].lastABSCoef or -1
    local flWheelAbs = wheels.wheels[0] and wheels.wheels[0].absActive or false
    if flWheelAbs then absNow = true end

    if tcsNow then st.tcsActiveFrames = st.tcsActiveFrames + 1 end
    if escNow then st.escActiveFrames = st.escActiveFrames + 1 end
    if (ev.isTCBrakeActive or 0) > 0.5 then st.tcBrakeFrames = st.tcBrakeFrames + 1 end
    if (ev.isYCBrakeActive or 0) > 0.5 then st.ycBrakeFrames = st.ycBrakeFrames + 1 end

    if cfg.kind == "abs_brake" then
      if st.phase == "accel" then
        input.event("throttle", 1.0, 2)
        input.event("brake", 0.0, 2)
        input.event("steering", 0.0, 2)
        if spdKmh >= cfg.targetKmh or st.t >= 6.5 then
          st.phase = "brake"
          st.tBrake = st.t
          st.brakeStartPos = obj:getPosition()
          local fwd = obj:getDirectionVector()
          st.brakeStartHeading = math.deg(math.atan2(fwd.x, fwd.y))
          st.brakeStartSpeedKmh = spdKmh
        end
      elseif st.phase == "brake" then
        input.event("throttle", 0.0, 2)
        input.event("brake", 1.0, 2)
        input.event("steering", cfg.brakeSteer, 2)
        st.brakeFrames = st.brakeFrames + 1
        if absNow then st.absActiveFrames = st.absActiveFrames + 1 end
        if spdKmh > 15.0 then
          if minAV < st.minWheelAVAbove15 then st.minWheelAVAbove15 = minAV end
          if minAV < 1.0 then st.lockedWheelFramesAbove15 = st.lockedWheelFramesAbove15 + 1 end
        end
        if spdKmh <= 1.2 or (st.t - st.tBrake) >= 6.0 then
          local pEnd = obj:getPosition()
          local fwd = obj:getDirectionVector()
          local hEnd = math.deg(math.atan2(fwd.x, fwd.y))
          local dh = ((hEnd - st.brakeStartHeading + 540) % 360) - 180
          local stats = obj:calcBeamStats()
          st.stopDistM = (pEnd - st.brakeStartPos):length()
          st.stopTimeS = st.t - st.tBrake
          st.headingDeltaDeg = dh
          st.brokenBeams = stats.beams_broken
          st.deformedBeams = stats.beams_deformed
          st.done = true
          input.event("brake", 0.0, 2)
          input.event("steering", 0.0, 2)
          input.event("parkingbrake", 1.0, 2)
        end
      end
    elseif cfg.kind == "tcs_esc" then
      input.event("brake", 0.0, 2)
      if st.t < 2.2 then
        input.event("throttle", 1.0, 2)
        input.event("steering", 0.0, 2)
      elseif st.t < 3.4 then
        input.event("throttle", 0.90, 2)
        input.event("steering", 0.48, 2)
      elseif st.t < 4.7 then
        input.event("throttle", 0.90, 2)
        input.event("steering", -0.55, 2)
      elseif st.t < 5.8 then
        input.event("throttle", 0.55, 2)
        input.event("steering", 0.30, 2)
      else
        local stats = obj:calcBeamStats()
        st.brokenBeams = stats.beams_broken
        st.deformedBeams = stats.beams_deformed
        st.done = true
        input.event("throttle", 0.0, 2)
        input.event("steering", 0.0, 2)
        input.event("brake", 1.0, 2)
      end
    end

    st.sampleAcc = st.sampleAcc + dt
    if st.sampleAcc >= 0.06 or st.done then
      st.sampleAcc = 0
      table.insert(st.samples, {
        t = math.floor(st.t * 1000 + 0.5) / 1000,
        v = math.floor(spdKmh * 10 + 0.5) / 10,
        vAir = math.floor(((ev.virtualAirspeed or 0) * 3.6) * 10 + 0.5) / 10,
        absC = math.floor(flCoef * 1000 + 0.5) / 1000,
        fl = math.floor((av.FL or 0) * 100 + 0.5) / 100,
        fr = math.floor((av.FR or 0) * 100 + 0.5) / 100,
        rl = math.floor((av.RL or 0) * 100 + 0.5) / 100,
        rr = math.floor((av.RR or 0) * 100 + 0.5) / 100,
        minAV = math.floor(minAV * 100 + 0.5) / 100,
        abs = absNow and 1 or 0,
        tcs = tcsNow and 1 or 0,
        esc = escNow and 1 or 0,
        yaw = math.floor(yawRate * 1000 + 0.5) / 1000,
        slip = math.floor(slip * 1000 + 0.5) / 1000,
      })
    end

    if st.done then
      local out = {
        name = st.name,
        kind = st.kind,
        mode = st.mode,
        tcase = st.tcase,
        absMode = st.absMode,
        t = st.t,
        maxSpeedKmh = st.maxSpeedKmh,
        brakeStartSpeedKmh = st.brakeStartSpeedKmh,
        stopDistM = st.stopDistM,
        stopTimeS = st.stopTimeS,
        headingDeltaDeg = st.headingDeltaDeg,
        absActiveFrames = st.absActiveFrames,
        brakeFrames = st.brakeFrames,
        tcsActiveFrames = st.tcsActiveFrames,
        escActiveFrames = st.escActiveFrames,
        tcBrakeFrames = st.tcBrakeFrames,
        ycBrakeFrames = st.ycBrakeFrames,
        minWheelAVAbove15 = st.minWheelAVAbove15,
        lockedWheelFramesAbove15 = st.lockedWheelFramesAbove15,
        maxWheelSlip = st.maxWheelSlip,
        maxYawRate = st.maxYawRate,
        brokenBeams = st.brokenBeams,
        deformedBeams = st.deformedBeams,
        samples = st.samples,
      }
      jsonWriteFile("temp/p12_" .. st.name .. ".json", out, true)
    end
  end

  return "started_" .. cfg.name
end)
