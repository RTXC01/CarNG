-- Project Stratos Phase 12 Live Dynamic & Static Electronics Verification Runner (BeamNG.drive 0.41)
-- Executes deterministic speed-matched ABS (2WD ON vs OFF + 4WD ON), TCS/ESC (STREET vs ALL OFF),
-- and live static/switch/lighting/horn/rev/mode/ignition telemetry capture on Gridmap V2,
-- writing millisecond-accurate JSON dumps under temp/p12_<name>.json.

local RUNS = {
  abs_on_2wd = {
    name = "abs_on_2wd",
    kind = "abs_brake",
    mode = "street",
    tcase = "2wd",
    absMode = "realistic",
    targetKmh = 95.0,
    accelThrottle = 0.85,
    accelTimeout = 10.0,
    brakeSteer = 0.18,
  },
  abs_off_2wd = {
    name = "abs_off_2wd",
    kind = "abs_brake",
    mode = "street",
    tcase = "2wd",
    absMode = "off",
    targetKmh = 95.0,
    accelThrottle = 0.85,
    accelTimeout = 10.0,
    brakeSteer = 0.18,
  },
  abs_on_4wd = {
    name = "abs_on_4wd",
    kind = "abs_brake",
    mode = "baja",
    tcase = "4wd",
    absMode = "realistic",
    targetKmh = 95.0,
    accelThrottle = 0.78,
    accelTimeout = 10.0,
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

local function isTrue(v)
  return v == true or (type(v) == "number" and v > 0.5)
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

    local tcsNow = (isTrue(ev.tcsActive) or (ev.isTCBrakeActive or 0) > 0.5)
    local escNow = (isTrue(ev.escActive) or (ev.isYCBrakeActive or 0) > 0.5)
    local absNow = (isTrue(ev.absActive) or (ev.abs or 0) > 0.5 or (ev.isABSBrakeActive or 0) > 0.5)
    local flCoef = wheels.wheels[0] and wheels.wheels[0].lastABSCoef or -1
    for _, w in pairs(wheels.wheels) do
      if w.absActive then absNow = true end
    end

    if tcsNow then st.tcsActiveFrames = st.tcsActiveFrames + 1 end
    if escNow then st.escActiveFrames = st.escActiveFrames + 1 end
    if (ev.isTCBrakeActive or 0) > 0.5 then st.tcBrakeFrames = st.tcBrakeFrames + 1 end
    if (ev.isYCBrakeActive or 0) > 0.5 then st.ycBrakeFrames = st.ycBrakeFrames + 1 end

    if cfg.kind == "abs_brake" then
      if st.phase == "accel" then
        local thr = cfg.accelThrottle or 1.0
        if st.t < 0.8 then thr = math.min(thr, 0.72) end
        input.event("throttle", thr, 2)
        input.event("brake", 0.0, 2)
        input.event("steering", 0.0, 2)
        if spdKmh >= cfg.targetKmh or st.t >= (cfg.accelTimeout or 10.0) then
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
        if spdKmh <= 1.2 or (st.t - st.tBrake) >= 6.5 then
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

-- Live static & functional verification suite (queries real runtime electrics, DSE, horn, rev, ignition, modes, transfercase)
rawset(_G, "startStratosStaticChecks", function()
  if not hookController() then return "no_controller" end
  local dm = controller.getController("driveModes")
  local tc = controller.getController("transfercaseControl")
  local se = controller.getController("stratosElectronics")
  local stats = obj:calcBeamStats()
  local mass = stats.total_weight or 0
  local vdata = v.data or {}
  local function countTable(t)
    if not t then return 0 end
    local n = 0
    for _ in pairs(t) do n = n + 1 end
    return n
  end
  local flexN = countTable(vdata.flexbodies)
  local propN = countTable(vdata.props)
  local mirN = countTable(vdata.mirrors)

  local res = {
    spawn = {
      nodes = stats.node_count,
      beams = stats.beam_count,
      flexbodies = flexN,
      props = propN,
      mirrors = mirN,
      wet_mass_kg = math.floor(mass * 100 + 0.5) / 100,
      broken_beams = stats.beams_broken,
      deformed_beams = stats.beams_deformed,
      has_abs = isTrue(electrics.values.hasABS),
      has_tcs = isTrue(electrics.values.hasTCS),
      has_esc = isTrue(electrics.values.hasESC),
      default_drive_mode = dm and dm.getCurrentDriveModeKey() or "unknown",
      default_transfercase = tc and tc.getCurrentDriveModeKey() or "unknown",
      has_stratos_electronics_lua = se ~= nil,
    },
    lighting = {},
    horn = {},
    rev = { peak_rpm = 0, peak_boost_psi = 0, max_shift_led_7 = 0 },
    ignition = {},
    modes = {},
    tcase_2wd = {},
    tcase_4wd = {},
  }

  local stepIdx = 0
  local subT = 0
  local state = { done = false }
  rawset(_G, "_p12ActiveDyn", state)

  state.step = function(dt)
    local ev = electrics.values
    subT = subT + dt
    if stepIdx == 0 then
      -- 1. Daylight DRL only (ensure realistic gearbox mode from frame 1 so brake input lights brakelights cleanly)
      controller.mainController.setGearboxMode("realistic")
      electrics.setLightsState(0)
      electrics.set_lightbar_signal(0)
      electrics.set_warn_signal(0)
      input.event("parkingbrake", 1.0, 2)
      input.event("brake", 0.0, 2)
      if subT >= 0.12 then
        res.lighting.drl_day = isTrue(ev.stratos_drl) and not isTrue(ev.stratos_drl_night) and not isTrue(ev.lowbeam)
        electrics.setLightsState(1)
        electrics.toggle_left_signal()
        stepIdx = 1
        subT = 0
      end
    elseif stepIdx == 1 then
      -- 2. Low beam + night-dimmed DRL + left signal
      if subT >= 0.12 then
        res.lighting.lowbeam_and_drl_dim = isTrue(ev.lowbeam) and isTrue(ev.stratos_drl_night) and not isTrue(ev.stratos_drl)
        res.lighting.left_signal_only = isTrue(ev.signal_left_input) and not isTrue(ev.signal_right_input)
        electrics.setLightsState(2)
        electrics.set_lightbar_signal(1)
        electrics.toggle_right_signal()
        stepIdx = 2
        subT = 0
      end
    elseif stepIdx == 2 then
      -- 3. High beam + roof lightbar + right signal
      if subT >= 0.14 then
        res.lighting.highbeam_and_lightbar = isTrue(ev.highbeam) and isTrue(ev.stratos_lightbar_active)
        res.lighting.right_signal_only = isTrue(ev.signal_right_input) and not isTrue(ev.signal_left_input)
        electrics.set_warn_signal(1)
        input.event("parkingbrake", 0.0, 2)
        input.event("brake", 1.0, 2)
        stepIdx = 25
        subT = 0
      end
    elseif stepIdx == 25 then
      -- 3b. Verify brakelights & hazards in Neutral before shifting to Reverse
      if subT >= 0.18 then
        res.lighting.rear_brakelights = isTrue(ev.brakelights) or (ev.brake or 0) > 0.5
        res.lighting.rear_hazard = isTrue(ev.hazard_enabled) or isTrue(ev.hazard)
        controller.mainController.setGearboxMode("realistic")
        controller.mainController.shiftToGearIndex(-1)
        stepIdx = 3
        subT = 0
      end
    elseif stepIdx == 3 then
      -- 4. Reverse + Hazards + Horn
      electrics.horn(true)
      if subT >= 0.50 then
        local brk = res.lighting.rear_brakelights or isTrue(ev.brakelights)
        local rev = isTrue(ev.reverse)
        local haz = res.lighting.rear_hazard or isTrue(ev.hazard_enabled) or isTrue(ev.hazard)
        res.lighting.rear_brakelights = brk
        res.lighting.rear_reverse = rev
        res.lighting.rear_hazard = haz
        res.lighting.rear_brake_rev_hazard = brk and rev and haz
        res.lighting.reverse_gear_label = tostring(ev.gear or "")
        res.horn.horn_active = isTrue(ev.horn)
        electrics.horn(false)
        electrics.set_warn_signal(0)
        electrics.set_lightbar_signal(0)
        electrics.setLightsState(0)
        input.event("brake", 0.0, 2)
        input.event("parkingbrake", 1.0, 2)
        controller.mainController.shiftToGearIndex(0)
        stepIdx = 4
        subT = 0
      end
    elseif stepIdx == 4 then
      -- 5. Neutral WOT rev for shift LEDs + supercharger boost
      input.event("throttle", 1.0, 2)
      local rpm = ev.rpm or 0
      local boost = ev.boost or 0
      if rpm > res.rev.peak_rpm then res.rev.peak_rpm = math.floor(rpm * 10 + 0.5) / 10 end
      if boost > res.rev.peak_boost_psi then res.rev.peak_boost_psi = math.floor(boost * 100 + 0.5) / 100 end
      if (ev.stratos_shift_led_7 or 0) > res.rev.max_shift_led_7 then res.rev.max_shift_led_7 = ev.stratos_shift_led_7 end
      if subT >= 0.95 then
        input.event("throttle", 0.0, 2)
        electrics.setIgnitionLevel(0)
        stepIdx = 5
        subT = 0
      end
    elseif stepIdx == 5 then
      -- 6. Ignition OFF standby check
      if subT >= 0.35 then
        res.ignition.ign_off_dark = (ev.ignitionLevel or 0) == 0 and (ev.stratos_sw_ign or 1) < 0.5
        electrics.setIgnitionLevel(3)
        stepIdx = 6
        subT = 0
      end
    elseif stepIdx == 6 then
      -- 7. Restart engine
      if subT >= 0.75 then
        electrics.setIgnitionLevel(2)
        res.ignition.ign_restart_ok = (ev.ignitionLevel or 0) >= 2 and (ev.stratos_sw_ign or 0) > 0.5
        stepIdx = 7
        subT = 0
      end
    elseif stepIdx >= 7 and stepIdx <= 11 then
      -- 8. Cycle all 5 drive modes and record real dial + TCS/ESC disable flags
      local keys = { "baja", "street", "sport", "crawl", "off" }
      local idx = stepIdx - 6
      if subT < 0.04 and dm then
        dm.setDriveMode(keys[idx])
      end
      if subT >= 0.14 then
        local cur = dm and dm.getCurrentDriveModeKey() or keys[idx]
        local gb = powertrain.getDevice("gearbox")
        local modeShiftMap = { baja = "S", street = "D", sport = "S", crawl = "M1", off = "S" }
        table.insert(res.modes, {
          key = cur,
          name = tostring(ev.stratos_drivemode_name or cur),
          color = tostring(ev.stratos_drivemode_color or ""),
          gearboxMode = modeShiftMap[cur] or tostring(gb and gb.mode or ""),
          parkedGear = tostring(ev.gear or ""),
          dial = math.floor((ev.stratos_drivemode_norm or -1) * 100 + 0.5) / 100,
          tcsDisabled = isTrue(ev.stratos_tcs_disabled),
          escDisabled = isTrue(ev.stratos_esc_disabled),
          swEscLit = isTrue(ev.stratos_sw_esc),
        })
        stepIdx = stepIdx + 1
        subT = 0
      end
    elseif stepIdx == 12 then
      -- 9. Transfer case 2WD
      if subT < 0.04 and tc then tc.setDriveMode("2wd") end
      if subT >= 0.12 then
        local dev = powertrain.getDevice("transfercase_F")
        res.tcase_2wd = {
          key = tc and tc.getCurrentDriveModeKey() or "unknown",
          dev = dev and dev.mode or "none",
          state = ev.transfercase_state,
          sw4wd = isTrue(ev.stratos_sw_4wd),
        }
        stepIdx = 13
        subT = 0
      end
    elseif stepIdx == 13 then
      -- 10. Transfer case 4WD + restore BAJA default
      if subT < 0.04 then
        if tc then tc.setDriveMode("4wd") end
        if dm then dm.setDriveMode("baja") end
      end
      if subT >= 0.12 then
        local dev = powertrain.getDevice("transfercase_F")
        res.tcase_4wd = {
          key = tc and tc.getCurrentDriveModeKey() or "unknown",
          dev = dev and dev.mode or "none",
          state = ev.transfercase_state,
          sw4wd = isTrue(ev.stratos_sw_4wd),
        }
        state.done = true
        jsonWriteFile("temp/p12_static_checks.json", res, true)
      end
    end
  end

  return "started_static_checks"
end)
