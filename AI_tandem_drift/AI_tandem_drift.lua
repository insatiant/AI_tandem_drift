-- AI_tandem_drift.lua: Single AI tandem drift opponent (CSP 0.2.11+ compatible)

local VERSION = '1.0'
local BURST_TIME, HOLD_SLIP, HOLD_GRACE, HOLD_BETA = 3.20, 2.5, 1.65, 3.8
local T = {
  car = 1, debug = false,
  normalSteerGain = 1.20,
  straightThrottleCap = 0.90,
  -- Low-slip CSP Particles FX rear tyre smoke thresholds for the AI lead car (Option 1):
  smokeMinSlipDeg = 3.0, smokeMinSlipRatio = 0.14,
  -- Compact tyres.ini LUT per-wheel thermal floor (84/128C semis, 75/112C street; false = disabled):
  tyreTempFloor = true,
  frontFloorFallbackC = 78, frontFloorMinC = 74, frontFloorMaxC = 92,
  rearFloorFallbackC = 122, rearFloorMinC = 112, rearFloorMaxC = 130, rearFloorScale = 1.65, rearFloorBiasC = -11,
  -- Native CSP C++ shift & mid-corner brake-relief hints (active only while holding a safe-speed drift):
  -- Note: CSP physics.setAIShiftingThresholds signature is (carIndex, gearUpRpm, gearDownRpm)!
  useNativeShiftHints = true, driftDownshiftRatio = 0.58, driftUpshiftRatio = 0.98,
  useNativeBrakeHints = true, driftBrakeHintMult = 1.55, driftTyresHintMult = 1.28,
  -- Geometry and pace: distances in metres; acceleration in m/s^2.
  grid = 2.5, curvatureSpan = 6, bendK = 0.0075,
  hairpinSweep = 125, hairpinRadius = 30,
  latAccel = 12.0, approachDecel = 5.8, brakePreview = 0.34,
  tightSpeedFactor = 1.00, paceMargin = 14, minDriftKmh = 22,
  wideEntry = true, lead = 55, tightExtraLead = 10, entryM = 0.95, tightExtraEntryM = 0.20,
  insideRatio = 0.28, minInsideM = 0.38, maxInsideM = 1.85,
  insideWallMinM = 1.00, insideWallFullM = 2.50,
  pinchPreviewS = 1.00, pinchMinM = 12.0, pinchMaxM = 34.0, pinchNarrowM = 0.90, pinchEaseRate = 12.0,
  edgeReserve = 0.35, edgePreview = 0.32,
  -- v0.9.91 initiation, steering gains, and opposite-lock damping:
  initLatG = 3.6, initMinK = 0.0046, initSteerDeg = 9.0,
  flickMinKmh = 84, feintTime = 0.08, biteTime = 0.14, flickBrake = 0.26,
  feintSteerGain = 0.68, biteSteerGain = 1.95, flickMaxBeta = 5.0,
  targetBeta = 34.0, minTargetBeta = 21.0, betaRateGain = 0.12, minDriftGas = 0.82,
  inwardSteerGain = 1.85, maxBoostSteerDeg = 56.0, holdSteerGain = 0.52, catchSteerGain = 2.40,
  gainEaseRate = 6.0, gatherEaseRate = 15.0, offsetEaseRate = 4.2,
  -- Anti-plow brake limits, continuous burst floor, & Time-To-Edge (TTE) boundary protection:
  openMaxAIBrake = 0.68, slidingMaxAIBrake = 0.88, tightMaxAIBrake = 0.24,
  minBurstGas = 0.70, burstMaxAIBrake = 0.82,
  maxPlowBrakeTime = 0.38, plowBrakeThreshold = 0.46,
  edgeLookaheadS = 0.62, straightExitHold = 0.65,
  holdGearMinGas = 0.22, redlineRatio = 0.97, redlineHold = 0.28, upshiftWindow = 0.22,
  -- Pure v0.9.91 Neutral-Drop Pop + sustained re-engage & touge inside-wall clearance check:
  ndropMinGear = 2, ndropMinKmh = 42, ndropMaxKmh = 158, ndropMinLatG = 4.6,
  ndropLowSteerDeg = 42.0, ndropHighSteerDeg = 18.0,
  ndropMaxBeta = 10.5, ndropMaxSlip = 12.5, ndropMaxBetaRate = 14.0,
  ndropMinRpmRatio = 0.38, ndropMaxRpmRatio = 0.82, ndropSnapRpmRatio = 0.86,
  ndropLowInsideRoomM = 1.15, ndropHighInsideRoomM = 2.10,
  ndropLowWaitS = 0.14, ndropHighWaitS = 0.22,
  ndropDurationS = 0.065, ndropReengageS = 0.85, ndropConfirmFrames = 6, ndropCooldownS = 1.45,
  spinAngle = 54,
  rightNormal = 0, offsetSign = 1,
}

local abs, min, max, sqrt, floor = math.abs, math.min, math.max, math.sqrt, math.floor
local atan2 = math.atan2 or math.atan
local function clamp(x, a, b) return max(a, min(b, x)) end
local function unit(x) return clamp(x, 0, 1) end
local function smooth(x) x = unit(x); return x * x * (3 - 2 * x) end
local function lerp(a, b, t) return a + (b - a) * t end
local function sign(x) return x < 0 and -1 or 1 end
local function norm(x, z) return sqrt(x * x + z * z) end
local function finite(x) return type(x) == 'number' and x == x and abs(x) < math.huge end
local function vecXZ(v) return v and finite(v.x) and finite(v.z) end
local function tightness(k) return unit((23 - 1 / max(abs(k), 1e-6)) / 12) end
local function log(fmt, ...) if T.debug then ac.log(('AI tandem ' .. VERSION .. ': ' .. fmt):format(...)) end end

local setAbsolute = physics.setAISplineAbsoluteOffset
local setNormalized = physics.setAISplineOffset
local setThrottleLimit = physics.setAIThrottleLimit
local setShiftThresholds = type(physics) == 'table' and physics.setAIShiftingThresholds or nil
local setBrakeHint = type(physics) == 'table' and physics.setAIBrakeHint or nil
local setTyresHint = type(physics) == 'table' and physics.setAITyresHint or nil
local engageGear = type(physics) == 'table' and physics.engageGear or nil
local setTyresTemp = type(physics) == 'table' and physics.setTyresTemperature or nil
local WHEEL_MASKS = {
  [0] = type(ac) == 'table' and ac.Wheel and ac.Wheel.FrontLeft or 1,
  [1] = type(ac) == 'table' and ac.Wheel and ac.Wheel.FrontRight or 2,
  [2] = type(ac) == 'table' and ac.Wheel and ac.Wheel.RearLeft or 4,
  [3] = type(ac) == 'table' and ac.Wheel and ac.Wheel.RearRight or 8,
}
local lowSlipSmoke = type(ac) == 'table' and ac.Particles and ac.Particles.Smoke and ac.Particles.Smoke({
  color = rgbm(0.88, 0.88, 0.90, 0.10), colorConsistency = 0.25,
  thickness = 0.10, life = 4.0, size = 0.24, spreadK = 1.2, growK = 1.8, targetYVelocity = 0.4
}) or nil
if lowSlipSmoke and type(lowSlipSmoke.emit) ~= 'function' then lowSlipSmoke = nil end
local smokeVel = vec3(0, 0, 0)

local visible, owned, fault = false, false, false
local model, modelWait = nil, 0
local offset, steerGain, brakeOut, logTime = 0, 1, 0, 0
local driftDir, burstLeft, cooldown, shiftWait, lastGear = 0, 0, 0, 0, nil
local flickLeft, plowTimer, plowRecover, straightTime, redlineTime, upshiftRelease = 0, 0, 0, 0, 0, 0
local ndropStuckTime, ndropLeft, ndropReengageLeft, ndropConfirmHits, ndropCool, postDropLeft = 0, 0, 0, 0, 0, 0
local ndropGear, ndropElapsed, ndropStartRpm, ndropPeakRpm, ndropDisabled = 0, 0, 0, 0, false
local tyreFloorLogged, tyreFloorDisabled, cachedOptC, cachedCompound = false, false, nil, nil
local aiDefaultsLoaded, baseDownRpm, baseUpRpm, baseBrakeHint, baseTyresHint = false, nil, nil, 1.0, 1.0
local shiftHintActive, brakeHintActive, shiftDisabled, hintDisabled = false, false, false, false
local steerVotes, steerSign, loggedSteerSign = 0, 0, false
local prevAngle, betaRate = nil, 0
local prevRoomL, prevRoomR, roomRateL, roomRateR = nil, nil, 0, 0
local pedalTouched, pedalFlush, loggedPedals, lastCap = false, 0, false, 1

local function wheelSurfC(w)
  if not w then return nil end
  local ti, tm, to = w.tyreInsideTemperature, w.tyreMiddleTemperature, w.tyreOutsideTemperature
  return (finite(ti) and finite(tm) and finite(to)) and (ti + tm + to) / 3
    or (finite(tm) and tm or (finite(w.tyreCoreTemperature) and w.tyreCoreTemperature or nil))
end

local function tempsStr(ws, core)
  if not ws then return 'NA/NA/NA/NA' end
  local out = {}
  for i = 0, 3 do
    local v = ws[i] and (core and ws[i].tyreCoreTemperature or wheelSurfC(ws[i])) or nil
    out[i + 1] = finite(v) and ('%.1f'):format(v) or 'NA'
  end
  return table.concat(out, '/')
end

local function resolveOptTempC(car)
  local cIdx = (car and finite(car.compoundIndex) and car.compoundIndex >= 0) and floor(car.compoundIndex) or 0
  if cachedCompound == cIdx and cachedOptC ~= nil then return cachedOptC end
  cachedCompound = cIdx
  local opt = nil
  if ac and ac.INIConfig and ac.INIConfig.carData then
    local okI, ini = pcall(ac.INIConfig.carData, T.car, 'tyres.ini')
    if okI and ini and ini.get then
      local sec = cIdx <= 0 and 'THERMAL_REAR' or ('THERMAL_REAR_' .. cIdx)
      local _, lutName = pcall(ini.get, ini, sec, 'PERFORMANCE_CURVE', '')
      if (not lutName or lutName == '') and cIdx > 0 then
        _, lutName = pcall(ini.get, ini, 'THERMAL_REAR', 'PERFORMANCE_CURVE', '')
      end
      lutName = type(lutName) == 'string' and lutName:match('^%s*%(?(.-)%)?%s*$') or ''
      if lutName ~= '' and ac.DataLUT11 and ac.DataLUT11.carData then
        local okL, lut = pcall(ac.DataLUT11.carData, T.car, lutName)
        if okL and lut and lut.get then
          local best, sumT, nT = -1, 0, 0
          for t = 35, 140, 1 do
            local okG, v = pcall(lut.get, lut, t)
            if okG and finite(v) and v > best then best = v end
          end
          for t = 35, 140, 1 do
            local okG, v = pcall(lut.get, lut, t)
            if best > 0.1 and okG and finite(v) and v >= best * 0.995 then sumT, nT = sumT + t, nT + 1 end
          end
          if nT > 0 then opt = sumT / nT end
        end
      end
      if not opt then
        local fSec = cIdx <= 0 and 'FRONT' or ('FRONT_' .. cIdx)
        local _, sn = pcall(ini.get, ini, fSec, 'SHORT_NAME', '')
        sn = tostring(sn or ''):lower()
        opt = (sn == 'st' or sn == 'sv') and 75 or (sn == 'sm' and 84 or nil)
      end
    end
  end
  cachedOptC = (opt and opt >= 45 and opt <= 130) and opt or false
  return cachedOptC
end

local function updateTyreFloors(car)
  if not T.tyreTempFloor or tyreFloorDisabled or not setTyresTemp or not (car and car.wheels) then return end
  local opt = resolveOptTempC(car)
  local fFloor = clamp(opt or T.frontFloorFallbackC, T.frontFloorMinC, T.frontFloorMaxC)
  local rFloor = clamp(opt and (opt * T.rearFloorScale + T.rearFloorBiasC) or T.rearFloorFallbackC,
    T.rearFloorMinC, T.rearFloorMaxC)
  for idx = 0, 3 do
    local w = car.wheels[idx]
    local floorC = idx >= 2 and rFloor or fFloor
    local sC, cC = wheelSurfC(w), w and w.tyreCoreTemperature or nil
    local minC = (sC and finite(cC)) and min(sC, cC) or sC
    if w and (not minC or minC < floorC - 0.25) then
      local ok, err = pcall(setTyresTemp, T.car, WHEEL_MASKS[idx], floorC)
      if not ok then tyreFloorDisabled = true; log('tyre-floor disabled: %s', tostring(err)); return end
    end
  end
  if not tyreFloorLogged then
    tyreFloorLogged = true
    log('tyre-floor active: front=%.0fC rear=%.0fC (opt=%s)', fFloor, rFloor, opt and ('%.1fC'):format(opt) or 'fb')
  end
end

local function loadAIDefaults(car)
  if aiDefaultsLoaded then return end
  local lim = (car and finite(car.rpmLimiter) and car.rpmLimiter > 1000) and car.rpmLimiter or nil
  if not lim then return end
  aiDefaultsLoaded = true
  local up, down, bHint, tHint = lim * 0.90, lim * 0.56, 1.0, 1.0
  if ac and ac.INIConfig and ac.INIConfig.carData then
    local ok, ini = pcall(ac.INIConfig.carData, T.car, 'ai.ini')
    if ok and ini and ini.get then
      local _, u = pcall(ini.get, ini, 'GEARS', 'UP', up)
      local _, d = pcall(ini.get, ini, 'GEARS', 'DOWN', down)
      local _, bh = pcall(ini.get, ini, 'PEDALS', 'BRAKE_HINT', 1.0)
      local _, th = pcall(ini.get, ini, 'TYRES', 'HINT', 1.0)
      if finite(u) and u > 2000 then up = u end
      if finite(d) and d > 0 then down = d < 250 and (up * d / 100) or d end
      if finite(bh) and bh > 0.2 and bh < 3.0 then bHint = bh end
      if finite(th) and th > 0.2 and th < 3.0 then tHint = th end
    end
  end
  baseUpRpm, baseDownRpm, baseBrakeHint, baseTyresHint = up, min(down, up * 0.78), bHint, tHint
  log('ai.ini baseline: gearUp=%.0f gearDown=%.0f(lim=%.0f) brakeHint=%.2f tyresHint=%.2f',
    baseUpRpm, baseDownRpm, lim, baseBrakeHint, baseTyresHint)
end

-- CSP 0.2.11 C++ signature: physics.setAIShiftingThresholds(carIndex, gearUpRpm, gearDownRpm) (upRpm FIRST, downRpm SECOND!)
local function applyShiftPair(upRpm, downRpm)
  if not setShiftThresholds or shiftDisabled or not (upRpm and downRpm) then return end
  local hi, lo = max(upRpm, downRpm + 500), min(upRpm, downRpm)
  local ok, err = pcall(setShiftThresholds, T.car, hi, lo)
  if not ok then shiftDisabled = true; log('shift-hints disabled: %s', tostring(err)) end
end

local function updateNativeAIHints(car, wantShiftHold, wantBrakeRelief)
  loadAIDefaults(car)
  local lim = (car and finite(car.rpmLimiter) and car.rpmLimiter > 1000) and car.rpmLimiter or nil
  if T.useNativeShiftHints and setShiftThresholds and not shiftDisabled and lim and baseUpRpm then
    if wantShiftHold and not shiftHintActive then
      shiftHintActive = true
      applyShiftPair(max(baseUpRpm, lim * T.driftUpshiftRatio), max(baseDownRpm, lim * T.driftDownshiftRatio))
    elseif not wantShiftHold and shiftHintActive then
      shiftHintActive = false
      applyShiftPair(baseUpRpm, baseDownRpm)
    end
  end
  if T.useNativeBrakeHints and not hintDisabled then
    if wantBrakeRelief and not brakeHintActive then
      brakeHintActive = true
      if setBrakeHint then
        local ok, err = pcall(setBrakeHint, T.car, baseBrakeHint * T.driftBrakeHintMult)
        if not ok then hintDisabled = true; log('brake-hint disabled: %s', tostring(err)); return end
      end
      if setTyresHint then pcall(setTyresHint, T.car, baseTyresHint * T.driftTyresHintMult) end
    elseif not wantBrakeRelief and brakeHintActive then
      brakeHintActive = false
      if setBrakeHint then pcall(setBrakeHint, T.car, baseBrakeHint) end
      if setTyresHint then pcall(setTyresHint, T.car, baseTyresHint) end
    end
  end
end

local function tryEngageGear(g)
  if not engageGear or ndropDisabled then return false end
  local ok, err = pcall(engageGear, T.car, g)
  if not ok then ndropDisabled = true; log('ndrop disabled: %s', tostring(err)); return false end
  return true
end

local function index(m, i) return m.closed and i % m.n or clamp(i, 0, m.last) end
local function cell(m, s)
  local u = (m.closed and s % m.length or clamp(s, 0, m.length)) / m.step
  local i = floor(u)
  return index(m, i), index(m, i + 1), u - i
end
local function arcAtProgress(m, splinePos)
  local progress = clamp(splinePos, 0, 1) * m.rawN
  local j = min(m.rawN - 1, floor(progress))
  return lerp(m.arc[j], m.arc[j + 1], progress - j)
end

local function rightNormal(m)
  if T.rightNormal ~= 0 then return sign(T.rightNormal) end
  if not ac.trackCoordinateToWorld then return nil end
  local votes, seen = 0, 0
  for _, f in ipairs({ 0.05, 0.11, 0.29, 0.48, 0.58, 0.78, 0.92 }) do
    local i = floor(m.n * f)
    if m.left[i] and m.right[i] then
      local okL, a = pcall(ac.trackCoordinateToWorld, vec3(-0.45, 0, m.p[i]))
      local okR, b = pcall(ac.trackCoordinateToWorld, vec3(0.45, 0, m.p[i]))
      if okL and okR and vecXZ(a) and vecXZ(b) then
        local dx, dz = b.x - a.x, b.z - a.z
        local side = -m.tz[i] * dx + m.tx[i] * dz
        if abs(side) > 0.5 and abs(side) > 0.70 * norm(dx, dz) then
          votes, seen = votes + sign(side), seen + 1
        end
      end
    end
  end
  return seen >= 2 and abs(votes) >= 0.75 * seen and sign(votes) or nil
end

local function findBends(m)
  local groups = {}
  local function dir(i)
    local k = m.k[index(m, i)]
    return abs(k) >= T.bendK and sign(k) or 0
  end
  local start = 0
  if m.closed then
    while start < m.n and dir(start - 1) == dir(start) do start = start + 1 end
    if start == m.n then return groups end
  end
  local stop, g = start + m.last + 1, nil
  for j = start, stop do
    local i = index(m, j)
    local d = j == stop and 0 or dir(i)
    if g and g.dir ~= d then
      g.exit = (j - 0.5) * m.step
      if not m.closed then g.exit = min(g.exit, m.length) end
      if g.exit - g.entry >= 3 * m.step then groups[#groups + 1] = g end
      g = nil
    end
    if d ~= 0 then
      if not g then
        local entry = (j - 0.5) * m.step
        g = { dir = d, entry = m.closed and entry or max(0, entry), sweep = 0, peak = 0 }
      end
      local k = abs(m.k[i])
      g.sweep = g.sweep + math.deg(k * m.step)
      if k > g.peak then g.peak, g.apex = k, j * m.step end
    end
  end
  return groups
end

local function buildModel(sim)
  if not ac.getTrackAISplineSides or not ac.trackProgressToWorldCoordinate then return nil, 'missing CSP track API' end
  if ac.hasTrackSpline and not ac.hasTrackSpline() then return nil, 'no AI spline' end
  local hint = sim.trackLengthM
  local rawN = clamp(math.ceil((finite(hint) and hint > 0 and hint or 2500) / 2), 256, 4096)
  local xs, zs, arc = {}, {}, { [0] = 0 }
  for i = 0, rawN do
    local a = ac.trackProgressToWorldCoordinate(min(i / rawN, 0.9999999))
    if not vecXZ(a) then return nil, 'invalid AI spline sample' end
    xs[i], zs[i] = a.x, a.z
    if i > 0 then arc[i] = arc[i - 1] + norm(xs[i] - xs[i - 1], zs[i] - zs[i - 1]) end
  end
  local gap = norm(xs[rawN] - xs[0], zs[rawN] - zs[0])
  local closed = gap <= max(8, 5 * arc[rawN] / rawN)
    and (gap < 1 or (xs[3] - xs[0]) * (xs[rawN] - xs[rawN - 3]) + (zs[3] - zs[0]) * (zs[rawN] - zs[rawN - 3]) > 0)
  if closed then
    xs[rawN], zs[rawN] = xs[0], zs[0]
    arc[rawN] = arc[rawN - 1] + norm(xs[rawN] - xs[rawN - 1], zs[rawN] - zs[rawN - 1])
  end
  local length = arc[rawN]
  if length < 100 then return nil, 'AI spline too short' end
  local n = max(32, math.ceil(length / T.grid))
  local m = { n = n, last = closed and n - 1 or n, closed = closed,
    length = length, step = length / n, rawN = rawN, arc = arc,
    x = {}, z = {}, p = {}, left = {}, right = {}, tx = {}, tz = {}, k = {}, v2 = {}, pins = {} }
  local j, widths = 0, 0
  for i = 0, m.last do
    local s = i * m.step
    while j < rawN - 1 and arc[j + 1] <= s do j = j + 1 end
    local t = unit((s - arc[j]) / max(1e-6, arc[j + 1] - arc[j]))
    m.x[i], m.z[i], m.p[i] = lerp(xs[j], xs[j + 1], t), lerp(zs[j], zs[j + 1], t), (j + t) / rawN
    local sides = ac.getTrackAISplineSides(min(m.p[i], 0.9999999))
    if sides and finite(sides.x) and finite(sides.y) and min(sides.x, sides.y) > 0.1 then
      m.left[i], m.right[i], widths = sides.x, sides.y, widths + 1
    end
  end
  local h = max(1, floor(T.curvatureSpan / m.step + 0.5))
  for i = 0, m.last do
    local a, b = index(m, i - h), index(m, i + h)
    local dx, dz, ex, ez = m.x[i] - m.x[a], m.z[i] - m.z[a], m.x[b] - m.x[i], m.z[b] - m.z[i]
    local chord = norm(dx + ex, dz + ez)
    if chord < 0.01 then return nil, 'degenerate AI spline tangent' end
    m.tx[i], m.tz[i] = (dx + ex) / chord, (dz + ez) / chord
    m.k[i] = 2 * (dx * ez - dz * ex) / max(1e-6, norm(dx, dz) * norm(ex, ez) * chord)
  end
  if widths == 0 then return nil, 'no usable AI boundaries' end
  m.normal = rightNormal(m)
  if not m.normal then return nil, 'could not measure track normal' end
  local bends, vFree2 = findBends(m), (235 / 3.6)^2
  for i = 0, m.last do m.v2[i] = min(vFree2, T.latAccel / max(1e-5, abs(m.k[i]))) end
  for i, g in ipairs(bends) do
    if g.sweep >= T.hairpinSweep and 1 / g.peak <= T.hairpinRadius then
      local prevExit = i > 1 and bends[i - 1].exit or (closed and bends[#bends].exit - length or -5)
      g.tight = tightness(g.peak)
      g.lead = min(T.lead + T.tightExtraLead * g.tight, max(0, g.entry - prevExit - 5))
      g.release = min(23, max(8, (g.apex - g.entry) * 0.55))
      g.outside = -g.dir * m.normal
      m.pins[#m.pins + 1] = g
      for a = math.ceil(g.entry / m.step), floor(g.exit / m.step) do
        local k = index(m, a)
        local factor = 1 - (1 - T.tightSpeedFactor) * g.tight * unit(abs(m.k[k]) / g.peak)
        m.v2[k] = m.v2[k] * factor * factor
      end
      local ei, ej, et = cell(m, g.entry)
      local ai = cell(m, g.apex)
      local p1 = (closed and ej < ei) and (m.p[ej] + 1) or m.p[ej]
      log('bend %d: entry p=%.5f apex p=%.5f sweep=%.0f R=%.1fm outside=%s',
        #m.pins, lerp(m.p[ei], p1, et) % 1, m.p[ai], g.sweep, 1 / g.peak, g.outside > 0 and 'right' or 'left')
    end
  end
  for i = (closed and 2 * n or n) - 1, 0, -1 do
    local a, b = index(m, i), index(m, i + 1)
    m.v2[a] = min(m.v2[a], m.v2[b] + 2 * T.approachDecel * m.step)
  end
  log('geometry %s %.1fm, %d samples | shiftHints=%s(up,down) brakeHints=%s/%s ndrop=%s smoke=%s',
    closed and 'closed' or 'open', length, m.last + 1,
    setShiftThresholds and 'yes' or 'no', setBrakeHint and 'brake' or 'no',
    setTyresHint and 'tyres' or 'no', engageGear and 'engageGear' or 'no',
    lowSlipSmoke and 'yes' or 'no')
  return m
end

local function roadAt(m, s)
  local a, b, t = cell(m, s)
  if not m.left[a] or not m.left[b] then return nil end
  return lerp(m.left[a], m.left[b], t), lerp(m.right[a], m.right[b], t)
end

local function pathAt(m, s)
  local a, b, t = cell(m, s)
  local tx, tz = lerp(m.tx[a], m.tx[b], t), lerp(m.tz[a], m.tz[b], t)
  local mag = norm(tx, tz)
  return lerp(m.x[a], m.x[b], t), lerp(m.z[a], m.z[b], t), tx / mag, tz / mag
end

local function hairpinAt(m, s)
  for i, g in ipairs(m.pins) do
    local d = g.entry - s
    if m.closed then d = (d + m.length / 2) % m.length - m.length / 2 end
    if d >= -g.release and d <= g.lead then
      local w = d >= 0 and smooth((g.lead - d) / max(1, g.lead * 0.65)) or smooth(1 + d / g.release)
      return i, g, d, g.outside * (T.entryM + T.tightExtraEntryM * g.tight) * w
    end
  end
  return 0, nil, 0, 0
end

local function setCap(cap)
  if setThrottleLimit and cap ~= lastCap and (cap == 0 or cap == 1 or abs(cap - lastCap) > 0.005) then
    setThrottleLimit(T.car, cap)
    lastCap = cap
  end
end

local function pedals(c, gas, brake)
  c.steer = math.huge
  c.requestedGearIndex = 0
  c.gearUp, c.gearDown = false, false
  c.clutch, c.handbrake = 1, 0
  c.gas, c.brake = gas, brake
end

local function restoreOutputs(car)
  if ndropGear > 0 then tryEngageGear(ndropGear) end
  updateNativeAIHints(car, false, false)
  if owned then
    local c = (pedalTouched or pedalFlush > 0) and ac.overrideCarControls(T.car)
    if c then pedals(c, 0, 0) end
    setCap(1)
    physics.setAISteerMultiplier(T.car, 1)
    if setAbsolute then setAbsolute(T.car, 0, false) else setNormalized(T.car, 0, false) end
  end
  ndropLeft, ndropReengageLeft, ndropConfirmHits, ndropGear, ndropElapsed = 0, 0, 0, 0, 0
  owned, pedalTouched, pedalFlush = false, false, 0
end

local function clearDrift()
  if ndropLeft > 0 and ndropGear > 0 then
    ndropLeft, ndropReengageLeft, ndropConfirmHits = 0, T.ndropReengageS, 0
    tryEngageGear(ndropGear)
  end
  driftDir, burstLeft, flickLeft, straightTime, redlineTime, upshiftRelease = 0, 0, 0, 0, 0, 0
  plowTimer, plowRecover, ndropStuckTime = 0, 0, 0
end

local function release(car)
  restoreOutputs(car)
  offset, steerGain, brakeOut = 0, 1, 0
  clearDrift()
  cooldown, shiftWait, ndropCool, postDropLeft, lastGear, prevAngle, betaRate = 0, 0, 0, 0, nil, nil, 0
  prevRoomL, prevRoomR, roomRateL, roomRateR = nil, nil, 0, 0
end

local function apply(car, target, gain, gas, brake, left, right, cap, holding)
  if target == 0 and gain == 1 and gas == 0 and brake == 0 and cap >= 1 and not holding
    and not pedalTouched and pedalFlush == 0 then
    restoreOutputs(car); return true
  end
  if gas ~= 0 or brake ~= 0 then
    local c = ac.overrideCarControls(T.car)
    if not c then return false end
    if not loggedPedals then loggedPedals = true; log('pedals: CSP 0.2.11 combine-mode active') end
    owned, pedalTouched, pedalFlush = true, true, 2
    setCap(gas > 0 and 1 or cap)
    pedals(c, gas, brake)
  elseif pedalFlush > 0 then
    local c = ac.overrideCarControls(T.car)
    if not c then return false end
    pedalFlush = pedalFlush - 1
    setCap(cap)
    pedals(c, 0, 0)
    if pedalFlush == 0 then pedalTouched = false end
  else
    setCap(cap)
  end
  owned = true
  physics.setAISteerMultiplier(T.car, gain)
  local cmdSign = sign(T.offsetSign)
  if setAbsolute then setAbsolute(T.car, target * cmdSign, holding == true)
  else setNormalized(T.car, cmdSign * clamp(target / (target < 0 and left or right), -1, 1), holding == true) end
  return true
end

local function update(dt)
  if not visible or T.car < 1 then return end
  local sim, car = ac.getSim(), ac.getCar(T.car)
  if sim.isOnlineRace or sim.isReplayActive or sim.isPaused or not car or car.isAIControlled ~= true
    or car.isInPit or car.isInPitlane or car.isRetired or car.physicsAvailable == false then
    release(car); return
  end
  updateTyreFloors(car)
  if not finite(car.speedKmh) or car.speedKmh < 10 or not finite(car.splinePosition)
    or car.splinePosition < 0 or car.splinePosition > 1 then release(car); return end
  if not setAbsolute and not setNormalized then error('no CSP AI spline offset API') end
  if not model then
    modelWait = modelWait - dt
    if modelWait > 0 then return end
    local why
    model, why = buildModel(sim)
    if not model then modelWait = 5; log('inactive: %s', why); return end
  end
  local m = model
  local hintS = arcAtProgress(m, car.splinePosition)
  local pos, vel, look = car.position, car.velocity, car.look
  if not (vecXZ(pos) and vecXZ(vel) and vecXZ(look)) or not finite(car.clutch)
    or not finite(car.handbrake) or not finite(car.brake) or not finite(car.steer)
    or norm(look.x, look.z) < 0.1 then release(car); return end
  local x, z, tx, tz = pathAt(m, hintS)
  local s = hintS + clamp((pos.x - x) * tx + (pos.z - z) * tz, -4, 4)
  x, z, tx, tz = pathAt(m, s)
  local nx, nz = -tz * m.normal, tx * m.normal
  local along, across = vel.x * tx + vel.z * tz, vel.x * nx + vel.z * nz
  if along < 1 or (not m.closed and m.length - s <= max(6, along * T.brakePreview)) then
    release(car); return
  end
  local lat = (pos.x - x) * nx + (pos.z - z) * nz
  local l, r = roadAt(m, s)
  local fl, fr = roadAt(m, s + along * T.edgePreview)
  local pinchDist = clamp(along * T.pinchPreviewS, T.pinchMinM, T.pinchMaxM)
  local ml, mr = roadAt(m, s + pinchDist * 0.55)
  local pl, pr = roadAt(m, s + pinchDist)
  if not l or not fl then release(car); return end
  ml, mr, pl, pr = ml or fl, mr or fr, pl or fl, pr or fr

  local box = car.aabbSize
  local halfL = vecXZ(box) and clamp(box.z * 0.5, 1.8, 3.2) or 2.30
  local halfW = vecXZ(box) and clamp(box.x * 0.5, 0.8, 1.4) or 1.00
  local footprint = (halfL * abs(look.x * nx + look.z * nz) + halfW * abs(look.x * tx + look.z * tz))
    / norm(look.x, look.z) + T.edgeReserve
  local futureLat = lat + across * T.edgePreview
  local roomL, roomR = min(l + lat, fl + futureLat) - footprint, min(r - lat, fr - futureLat) - footprint
  local room = min(roomL, roomR)
  local fwdRoomL, fwdRoomR = ml + lat - footprint, mr - lat - footprint

  local roadPinching = ((l + r) - min(ml + mr, pl + pr)) > T.pinchNarrowM
  local minFwdL, minFwdR = min(ml, pl), min(mr, pr)
  local pinchRoom = min(minFwdL + lat - footprint, minFwdR - lat - footprint)

  if prevRoomL and prevRoomR then
    roomRateL = lerp(roomRateL, clamp((prevRoomL - roomL) / max(dt, 1e-3), -20, 20), 1 - math.exp(-dt * 14))
    roomRateR = lerp(roomRateR, clamp((prevRoomR - roomR) / max(dt, 1e-3), -20, 20), 1 - math.exp(-dt * 14))
  else
    roomRateL, roomRateR = 0, 0
  end
  prevRoomL, prevRoomR = roomL, roomR

  local angle = math.deg(atan2((look.z * vel.x - look.x * vel.z) * m.normal, look.x * vel.x + look.z * vel.z))
  betaRate = prevAngle and lerp(betaRate, clamp((angle - prevAngle) / max(dt, 1e-3), -180, 180), 1 - math.exp(-dt * 18)) or 0
  prevAngle = angle
  local beta = abs(angle)
  local wheels = car.wheelsOutside
  local outside = wheels == true or (type(wheels) == 'number' and wheels >= 1)

  local a, b, t = cell(m, s + along * T.brakePreview)
  local limit = 3.6 * sqrt(lerp(m.v2[a], m.v2[b], t))
  local excess = car.speedKmh - limit
  a = cell(m, s + m.step * 0.5)
  b = cell(m, s + clamp(along * 0.25, 6, 12) + m.step * 0.5)
  local k, kAhead = m.k[a], m.k[b]
  local activeK = abs(k) >= T.initMinK and k or kAhead
  local curveR = 1 / max(abs(activeK), 1e-4)
  local latDemand = along * along * abs(activeK)
  local corner = abs(activeK) >= T.initMinK and sign(activeK) * m.normal or 0
  local enteredCurve = abs(k) >= T.initMinK * 0.72 or abs(car.steer) >= 6.5

  if steerSign == 0 and abs(k) >= 0.008 and beta < 2.2 and abs(car.steer) >= 8 and car.speedKmh > 35 then
    steerVotes = steerVotes + sign(car.steer) * sign(k) * m.normal
    if abs(steerVotes) >= 8 then
      steerSign = sign(steerVotes)
      if not loggedSteerSign then loggedSteerSign = true; log('calibrated car.steer polarity: %+d', steerSign) end
    end
  end

  local id, hp, d, entry = hairpinAt(m, s)
  local preturn = T.wideEntry and hp and d > 2.5 and hp.lead > 4
  local speed = car.speedKmh
  local lowSpeed = speed <= T.minDriftKmh
  local outsideRoomAtInit = corner ~= 0 and (corner > 0 and roomL or roomR) or room
  local insideRoomAtInit = corner ~= 0 and (corner > 0 and roomR or roomL) or room

  local predRoomL = roomL - max(0, roomRateL - 1.2) * T.edgeLookaheadS
  local predRoomR = roomR - max(0, roomRateR - 1.2) * T.edgeLookaheadS
  local edgeWake = lerp(0.80, 1.45, smooth((beta - 8.0) / 8.0))
  local riskL = smooth((-across - 0.55) / 2.0) * smooth((0.85 - roomL) / 1.10)
  local riskR = smooth(( across - 0.55) / 2.0) * smooth((0.85 - roomR) / 1.10)
  local slideEdgeL = beta >= 6.0 and angle > 0 and smooth((edgeWake - min(roomL, predRoomL)) / 1.35) * 0.88 or 0
  local slideEdgeR = beta >= 6.0 and angle < 0 and smooth((edgeWake - min(roomR, predRoomR)) / 1.35) * 0.88 or 0
  local edgeRisk = lowSpeed and 0 or max(riskL, riskR, slideEdgeL, slideEdgeR)
  local danger = outside or edgeRisk > 0.80 or beta >= T.spinAngle

  postDropLeft, ndropCool = max(0, postDropLeft - dt), max(0, ndropCool - dt)
  local inNdropCycle = ndropLeft > 0 or ndropReengageLeft > 0 or postDropLeft > 0
  if lastGear and car.gear ~= lastGear then
    if not inNdropCycle and ndropGear == 0 and car.gear > 0 and lastGear > 0 then
      shiftWait, redlineTime, upshiftRelease = 0.16, 0, 0
    end
  end
  lastGear = car.gear
  shiftWait, cooldown, upshiftRelease = max(0, shiftWait - dt), max(0, cooldown - dt), max(0, upshiftRelease - dt)
  local ndropActive = ndropLeft > 0 or ndropReengageLeft > 0
  local clutchEngage = ndropActive and -1.0 or (postDropLeft > 0 and 0.55 or 0.90)
  local shifting = not car.gear or car.gear < 0 or (not ndropActive and car.gear == 0)
    or shiftWait > 0 or car.clutch < clutchEngage

  local stopReason = 'none'
  if danger or excess > T.paceMargin + 10 or lowSpeed then
    if driftDir ~= 0 then
      stopReason = outside and 'wheels-out' or lowSpeed and 'low-speed'
        or beta >= T.spinAngle and 'spin' or danger and 'edge' or 'overspeed'
    end
    clearDrift(); cooldown = 0.35
  elseif driftDir ~= 0 and corner ~= 0 and corner == -driftDir then
    clearDrift(); cooldown, stopReason = 0.04, 'transition'
  end

  local totalFlickTime = T.feintTime + T.biteTime
  if driftDir == 0 and not danger and not lowSpeed and not preturn and corner ~= 0 and enteredCurve
    and cooldown == 0 and not shifting and brakeOut < 0.04 and car.brake < 0.30
    and excess < T.paceMargin and outsideRoomAtInit > 0.85 and insideRoomAtInit > -0.35
    and (abs(car.steer) >= T.initSteerDeg or abs(k) >= 0.0105 or latDemand >= T.initLatG) then
    driftDir, burstLeft = corner, BURST_TIME
    plowTimer, plowRecover, ndropStuckTime = 0, 0, 0
    local initAngle = angle * corner
    flickLeft = (not hp and speed >= T.flickMinKmh and excess < 2.0 and car.brake < 0.08
      and outsideRoomAtInit > 2.6 and initAngle < T.flickMaxBeta) and totalFlickTime or 0
  end

  local wheelDir = driftDir ~= 0 and driftDir or corner
  local rearIndex = wheelDir == 0 and -1 or (wheelDir > 0 and 2 or 3)
  local rear = rearIndex >= 0 and car.wheels and car.wheels[rearIndex]
  local rearSlip = rear and rear.slipAngle
  rearSlip = finite(rearSlip) and abs(rearSlip) or nil

  local dirBeta, dirBetaRate = angle * driftDir, betaRate * driftDir
  if driftDir ~= 0 then
    burstLeft = max(0, burstLeft - dt)
    if flickLeft > 0 then
      flickLeft = max(0, flickLeft - dt)
      if dirBeta >= T.flickMaxBeta or car.brake > 0.22 then flickLeft = 0 end
    end
    straightTime = (corner == 0 and dirBeta < 3.6) and (straightTime + dt) or 0
    if ((rearSlip and rearSlip >= HOLD_SLIP) or dirBeta >= HOLD_BETA) and straightTime < T.straightExitHold then
      burstLeft = max(burstLeft, HOLD_GRACE)
    end
    if straightTime >= T.straightExitHold then
      clearDrift(); cooldown, stopReason = 0.15, 'straight'
    elseif burstLeft == 0 then
      clearDrift(); cooldown, stopReason = 0.25, 'expired'
    end
  end

  local holding = driftDir ~= 0
  local flicking = holding and flickLeft > 0 and not danger and not lowSpeed and not shifting
  local inFeint = flicking and flickLeft > T.biteTime
  local slideMargin = (holding and dirBeta >= 4.0) and (T.paceMargin + 7) or T.paceMargin
  local speedBrake = 0.48 * unit((excess - slideMargin) / 22)
  local edgeBrake = 0.22 * smooth((edgeRisk - 0.72) / 0.28)
  local flickBrake = flicking and (inFeint and T.flickBrake or T.flickBrake * 0.40) or 0
  local targetBrake = (lowSpeed or (outside and beta < 4.0)) and 0 or max(speedBrake, edgeBrake, flickBrake)
  brakeOut = lowSpeed and 0 or lerp(brakeOut, targetBrake, 1 - math.exp(-dt * (flicking and 36 or (targetBrake > brakeOut and 28 or 24))))
  if brakeOut < 0.008 then brakeOut = 0 end

  local gas, gain, cap = 0, (lowSpeed and 1 or T.normalSteerGain), 1
  if not lowSpeed then
    local riskCap = outside and (beta >= 4.0 and 0.15 or 1.0) or (1 - 0.85 * edgeRisk)
    cap = min(riskCap, 1 - 0.75 * unit((excess - slideMargin) / 16))
    if not holding and not hp and corner == 0 and abs(car.steer) < 20.0 and beta < 3.0 then
      cap = min(cap, T.straightThrottleCap)
    end
    if beta >= T.spinAngle then cap = min(cap, 0.25) end
  end

  local activeSteerSign = steerSign ~= 0 and steerSign or 1
  local inwardSteerDeg = holding and (car.steer * activeSteerSign * driftDir) or 0
  local predOutsideRoom = holding and (driftDir > 0 and min(roomL, predRoomL) or min(roomR, predRoomR)) or room
  local insideRoomGuard = holding and (driftDir > 0 and min(roomR, fwdRoomR) or min(roomL, fwdRoomL)) or room
  local goalBeta = lerp(T.minTargetBeta, T.targetBeta, smooth((predOutsideRoom - 0.85) / 2.8))
  local urgentSteer = false

  -- Native CSP shift & mid-corner brake-relief hints: active during safe-speed corner drifts, stock everywhere else.
  local wantShiftHold = holding and not danger and not lowSpeed
  local wantBrakeRelief = wantShiftHold and not flicking and brakeOut == 0
    and excess < (slideMargin - 2.0) and edgeRisk < 0.25 and predOutsideRoom > 1.6
  updateNativeAIHints(car, wantShiftHold, wantBrakeRelief)

  if holding then
    if flicking then
      gain, urgentSteer = (inFeint and T.feintSteerGain or T.biteSteerGain), true
    else
      local rawInward = lerp(2.40, T.inwardSteerGain, unit((speed - 50) / 75))
      local inwardGain = lerp(rawInward, 1.08, smooth((inwardSteerDeg - T.maxBoostSteerDeg) / 42.0))
      local counterT = steerSign ~= 0
        and max(smooth((3.0 - inwardSteerDeg) / 10.0), smooth((dirBeta - 12.0) / 4.5))
        or smooth((dirBeta - 8.5) / 4.0)
      local activeHoldGain = lerp(T.holdSteerGain, 1.25,
        smooth((dirBeta - 8.0) / 6.0) * smooth((2.3 - predOutsideRoom) / 1.4))
      local catchT = smooth((dirBeta + 0.14 * dirBetaRate - (goalBeta - 1.0)) / 6.5)
      if catchT > 0.25 or edgeRisk > 0.28 then urgentSteer = true end
      local driftGain = lerp(lerp(inwardGain, activeHoldGain, counterT), T.catchSteerGain, catchT)
      gain = inwardSteerDeg > 12 and lerp(driftGain, 0.85, smooth((edgeRisk - 0.25) / 0.45))
        or lerp(driftGain, T.catchSteerGain, smooth((edgeRisk - 0.25) / 0.45))
    end
  elseif not lowSpeed and (edgeRisk > 0.30 or (outside and beta >= 4.0)) then
    gain = lerp(T.normalSteerGain, T.catchSteerGain, outside and 1.0 or smooth((edgeRisk - 0.30) / 0.50))
    urgentSteer = true
  end

  local rpm, lim = car.rpm, car.rpmLimiter
  local validRpm = finite(rpm) and finite(lim) and lim > 1000
  if holding and not inNdropCycle and validRpm and rpm >= lim * T.redlineRatio and dirBeta < 6.5 then
    redlineTime = redlineTime + dt
    if redlineTime >= T.redlineHold then upshiftRelease, redlineTime = T.upshiftWindow, 0 end
  else
    redlineTime = max(0, redlineTime - 2 * dt)
  end

  -- Pure v0.9.91 Neutral-Drop Pop + sustained re-engage + inside-wall clearance check:
  local reqInsideRoom = lerp(T.ndropLowInsideRoomM, T.ndropHighInsideRoomM, unit((speed - 65) / 35))
  local firedNdrop, snappedNdrop, snapReason, snapFromGear, snapToGear = false, false, nil, nil, nil
  if ndropLeft > 0 then
    ndropLeft, ndropElapsed = max(0, ndropLeft - dt), ndropElapsed + dt
    if validRpm and rpm > ndropPeakRpm then ndropPeakRpm = rpm end
    local hitSnapRpm = validRpm and ndropElapsed >= 0.025 and rpm >= lim * T.ndropSnapRpmRatio
    local aiHijacked = ndropElapsed >= dt * 0.5 and car.gear and car.gear > 0 and car.gear ~= ndropGear
    local abortPop = not holding or danger or lowSpeed or car.brake > 0.32 or edgeRisk > 0.35
    if ndropLeft == 0 or hitSnapRpm or aiHijacked or abortPop then
      snapFromGear, snapToGear = car.gear or -1, ndropGear
      snapReason = abortPop and 'abort' or (aiHijacked and 'ai-shift' or (hitSnapRpm and 'peak-rpm' or 'timer'))
      ndropLeft, ndropReengageLeft, ndropConfirmHits = 0, T.ndropReengageS, 0
      if ndropGear > 0 then tryEngageGear(ndropGear) end
      snappedNdrop = true
    else
      tryEngageGear(0)
    end
  elseif ndropReengageLeft > 0 then
    ndropReengageLeft = max(0, ndropReengageLeft - dt)
    if ndropGear > 0 then
      if car.gear ~= ndropGear then
        ndropConfirmHits = 0
        tryEngageGear(ndropGear)
      else
        ndropConfirmHits = ndropConfirmHits + 1
        if ndropConfirmHits >= T.ndropConfirmFrames then
          ndropReengageLeft, ndropConfirmHits, ndropGear = 0, 0, 0
          postDropLeft = min(postDropLeft, 0.15)
        end
      end
    end
    if ndropReengageLeft == 0 then
      if ndropGear > 0 and car.gear ~= ndropGear then tryEngageGear(ndropGear) end
      ndropConfirmHits, ndropGear = 0, 0
    end
  elseif engageGear and not ndropDisabled and holding and not flicking
    and not shifting and upshiftRelease == 0 and ndropCool == 0
    and corner == driftDir and latDemand >= T.ndropMinLatG
    and (not hp or d <= -max(8.0, hp.release * 0.60))
    and car.gear and car.gear >= T.ndropMinGear
    and speed >= T.ndropMinKmh and speed <= T.ndropMaxKmh
    and (not validRpm or (rpm >= lim * T.ndropMinRpmRatio and rpm < lim * T.ndropMaxRpmRatio))
    and inwardSteerDeg >= lerp(T.ndropLowSteerDeg, T.ndropHighSteerDeg, unit((speed - 50) / 70))
    and dirBeta >= -0.5 and dirBeta < min(T.ndropMaxBeta, goalBeta - 9.0) and dirBetaRate < T.ndropMaxBetaRate
    and (rearSlip == nil or rearSlip < T.ndropMaxSlip)
    and predOutsideRoom > 2.2 and insideRoomGuard > reqInsideRoom and edgeRisk < 0.20
    and brakeOut < 0.04 and car.brake < 0.26 and excess < slideMargin then
    ndropStuckTime = ndropStuckTime + dt
    if ndropStuckTime >= lerp(T.ndropLowWaitS, T.ndropHighWaitS, unit((speed - 55) / 65)) then
      local saved = car.gear
      if tryEngageGear(0) then
        ndropGear, ndropLeft, ndropReengageLeft, ndropConfirmHits, ndropElapsed = saved, T.ndropDurationS, 0, 0, 0
        ndropStartRpm = rpm or 0
        ndropPeakRpm = ndropStartRpm
        ndropCool, postDropLeft, ndropStuckTime = T.ndropCooldownS, T.ndropDurationS + T.ndropReengageS + 0.10, 0
        firedNdrop = true
      end
    end
  else
    ndropStuckTime = max(0, ndropStuckTime - 2 * dt)
  end
  local ndropFlaring = holding and ndropLeft > 0 and not danger and not lowSpeed

  plowRecover = max(0, plowRecover - dt)
  local establishedSlide = (dirBeta >= 4.0 or (rearSlip ~= nil and rearSlip >= 5.5))
    and predOutsideRoom > 2.0 and edgeRisk < 0.28
  if holding and not establishedSlide and car.brake >= T.plowBrakeThreshold then
    plowTimer = plowTimer + dt
    if plowTimer >= T.maxPlowBrakeTime then plowRecover, plowTimer = 0.18, 0 end
  else
    plowTimer = max(0, plowTimer - 2.5 * dt)
  end

  local activeOpenBrake = establishedSlide and T.slidingMaxAIBrake or T.openMaxAIBrake
  local brakeLimit = lerp(T.tightMaxAIBrake, activeOpenBrake, smooth((predOutsideRoom - 1.25) / 1.8))
  local canFullPower = holding and not flicking and upshiftRelease == 0
    and plowRecover == 0 and brakeOut < 0.03 and car.brake <= brakeLimit
  local canBurstFloor = holding and not flicking and upshiftRelease == 0
    and plowRecover == 0 and brakeOut < 0.03 and car.brake <= T.burstMaxAIBrake
    and predOutsideRoom > 2.0 and edgeRisk < 0.30 and excess < slideMargin

  if ndropFlaring then
    gas = max(0.96, cap)
  elseif not shifting and not flicking and upshiftRelease == 0 then
    if canFullPower then
      local err = goalBeta - (dirBeta + T.betaRateGain * dirBetaRate)
      local demand = clamp(0.95 + 0.038 * err, T.minDriftGas, 1.0)
      if dirBeta < goalBeta - 2.0 then demand = 1.0 end
      if dirBeta > goalBeta + 13.0 then demand = 0.30 end
      gas = demand * cap
    elseif canBurstFloor then
      gas = lerp(T.minBurstGas, 0.90, smooth((predOutsideRoom - 2.0) / 2.5)) * cap
    elseif holding and not danger and not lowSpeed and dirBeta >= -1.5 and brakeOut < 0.05 and edgeRisk < 0.50 then
      gas = min(T.holdGearMinGas, cap)
    end
  end

  local target = T.wideEntry and hp and entry or 0
  if (not hp or not T.wideEntry) and driftDir ~= 0 and (corner == driftDir or dirBeta >= 4.0) then
    local insideSide = driftDir > 0 and min(r, fr, mr) or min(l, fl, ml)
    if roadPinching then insideSide = driftDir > 0 and min(insideSide, minFwdR) or min(insideSide, minFwdL) end
    local dynamicInsideM = clamp(insideSide * T.insideRatio * clamp(curveR / 40.0, 0.32, 1.0), T.minInsideM, T.maxInsideM)
    local insideClearScale = smooth((insideRoomGuard - T.insideWallMinM) / max(0.25, T.insideWallFullM - T.insideWallMinM))
    target = driftDir * dynamicInsideM * smooth((predOutsideRoom - 1.25) / 1.90) * insideClearScale
  end
  local pinchScale = roadPinching and smooth((pinchRoom - 1.35) / 1.65) or 1.0
  if danger then offset = 0 end
  target = danger and 0 or target * smooth((room - 0.35) / 1.65) * pinchScale
  local leftMax = max(0, (roadPinching and min(l, fl, minFwdL) or min(l, fl)) - footprint - 0.65)
  local rightMax = max(0, (roadPinching and min(r, fr, minFwdR) or min(r, fr)) - footprint - 0.65)
  local offsetRate = ((roadPinching or insideRoomGuard < T.insideWallFullM) and abs(target) < abs(offset))
    and T.pinchEaseRate or T.offsetEaseRate
  offset = clamp(lerp(offset, target, 1 - math.exp(-dt * offsetRate)), -leftMax, rightMax)

  local gainRate = flicking and 38 or (urgentSteer and T.gatherEaseRate or T.gainEaseRate)
  steerGain = lowSpeed and 1 or lerp(steerGain, gain, 1 - math.exp(-dt * gainRate))
  if target == 0 and abs(offset) < 0.002 then offset = 0 end
  if gain == 1 and abs(steerGain - 1) < 0.002 then steerGain = 1 end

  if not apply(car, offset, steerGain, gas, brakeOut, l, r, cap, holding) then
    release(car); return
  end

  if lowSlipSmoke and (beta >= 4.0 or (rearSlip and rearSlip >= T.smokeMinSlipDeg)) and car.wheels then
    smokeVel.x, smokeVel.y, smokeVel.z = vel.x * 0.25, vel.y * 0.25, vel.z * 0.25
    local emitCount = clamp(dt * 40, 1, 2)
    for i = 2, 3 do
      local w = car.wheels[i]
      if w and finite(w.load) and w.load > 50 and vecXZ(w.contactPoint)
        and ((finite(w.slipAngle) and abs(w.slipAngle) >= T.smokeMinSlipDeg)
          or (finite(w.slip) and abs(w.slip) >= T.smokeMinSlipRatio)) then
        lowSlipSmoke:emit(w.contactPoint, smokeVel, emitCount)
      end
    end
  end

  if firedNdrop then
    log('ndrop-start: p=%.5f v=%.1f gear=%d->N rpm=%.0f/%.0f steer=%+.1f beta=%+.1f latG=%.1f',
      car.splinePosition, speed, ndropGear, ndropStartRpm, lim or 0, inwardSteerDeg, angle, latDemand)
  end
  if snappedNdrop then
    log('ndrop-snap: p=%.5f v=%.1f gear=%d->%d rpm=%.0f->%.0f/%.0f dt=%.3fs reason=%s',
      car.splinePosition, speed, snapFromGear or -1, snapToGear or -1,
      ndropStartRpm, ndropPeakRpm, lim or 0, ndropElapsed, snapReason or 'timer')
  end

  if T.debug then
    logTime = logTime + dt
    if logTime >= 0.25 then
      logTime = 0
      log('p=%.5f hp=%d turnIn=%+.1fm v=%.1f limit=%.1f cap=%.2f beta=%+.1f rate=%+.1f goal=%.1f steer=%+.1f inSteer=%+.1f lat=%+.2f off=%+.2f roomL/R=%.2f/%.2f drift=%+d cmdG/B=%.2f/%.2f actual=%.2f/%.2f gear=%d out=%s edgeRisk=%.2f latG=%.1f rearSlip=%s hold=%.2f gain=%.2f hints=%s/%s temp4=%sC core4=%sC stop=%s',
        car.splinePosition, id, d, car.speedKmh, limit, cap,
        angle, betaRate, holding and goalBeta or 0, car.steer, inwardSteerDeg,
        lat, offset, roomL, roomR, driftDir, gas, brakeOut, car.gas, car.brake,
        car.gear or -1, tostring(wheels), edgeRisk, latDemand,
        rearSlip and ('%.1f'):format(rearSlip) or 'NA', burstLeft, steerGain,
        shiftHintActive and 'S' or '-', brakeHintActive and 'B' or '-',
        tempsStr(car.wheels, false), tempsStr(car.wheels, true), stopReason)
    end
  end
end

local toast = true
function windowMain(dt)
  if toast then toast = false; if ac.setMessage then ac.setMessage('AI Tandem Drift v' .. VERSION .. ' Enabled', '') end end
  visible = true
end

function windowHide()
  visible = false
  release(ac.getCar(T.car))
end

if ac.onRelease then ac.onRelease(windowHide) end
if ac.onSessionStart then
  ac.onSessionStart(function()
    release(ac.getCar(T.car))
    tyreFloorLogged, cachedOptC, cachedCompound = false, nil, nil
    aiDefaultsLoaded, baseDownRpm, baseUpRpm = false, nil, nil
    model, modelWait, steerVotes, steerSign, loggedSteerSign = nil, 0, 0, 0, false
  end)
end

function script.update(dt)
  if not visible or fault or not finite(dt) or dt <= 0 then return end
  if dt > 0.25 then release(ac.getCar(T.car)); return end
  local ok, why = pcall(update, min(dt, 0.10))
  if not ok then
    fault = true
    pcall(release, ac.getCar(T.car))
    ac.log('AI tandem ' .. VERSION .. ' disabled: ' .. tostring(why))
  end
end