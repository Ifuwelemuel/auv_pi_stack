--[[
Off-board test for auv_watchdog.lua. Runs the real script against a model of
the ArduSub 4.7.0 behaviour it relies on (read from the Sub-4.7.0 source):

  RC_Channel::update()     an override sets radio_in; when it times out,
                           radio_in KEEPS its last value (no receiver)
  SRV_Channel              have_pwm_mask starts all-set, so a pin outputs 0
                           (no pulse) until something clears it;
                           set_output_scaled(func) clears it for that func;
                           set_output_pwm_chan_timeout() holds a value for N
                           main loops (400 Hz) and keeps the mask as it was;
                           calc_pwm() then outputs pwm_from_angle(0) = TRIM
                           for Script1..16 (angle type)

    lua5.3 pixhawk/test_auv_watchdog.lua        (on the Pi: sudo apt install lua5.3)
--]]

local SCRIPT = (arg and arg[0] and arg[0]:match('(.*/)') or './') .. 'auv_watchdog.lua'
local LOOP_US = 2500                  -- ArduSub main loop, 400 Hz
local failures, checks = 0, 0

local function check(name, cond, detail)
  checks = checks + 1
  if cond then
    print('  PASS  ' .. name)
  else
    failures = failures + 1
    print('  FAIL  ' .. name .. (detail and ('   [' .. detail .. ']') or ''))
  end
end

-- ---------------------------------------------------------------- the model
local function new_vehicle(overrides)
  local V = {us = 0, params = {}, tables = {}, texts = {}, radio_in = {},
             srv = {}, scaled = {}, alive = true, next_ms = nil, fn = nil,
             inject_error = false}
  for c = 1, 16 do V.radio_in[c] = 0 end
  for c = 1, 16 do
    V.params['SERVO' .. c .. '_FUNCTION'] = 0
    V.params['SERVO' .. c .. '_TRIM'] = 1500
    V.params['SERVO' .. c .. '_MIN'] = 1100
    V.srv[c] = {out = 0, have_pwm = true, counter = 0, override = false}
  end
  V.params.SERVO9_FUNCTION, V.params.SERVO10_FUNCTION, V.params.SERVO11_FUNCTION = 94, 95, 96
  for k, v in pairs(overrides or {}) do V.params[k] = v end
  return V
end

local V   -- current vehicle, read by the fake bindings below

local function ms() return V.us // 1000 end

param = {}
function param:add_table(key, prefix, n) V.tables[key] = prefix; return true end
function param:add_param(key, idx, name, default)
  local full = V.tables[key] .. name
  if V.params[full] == nil then V.params[full] = default end
  return true
end
function param:get(name) return V.params[name] end
function param:set(name, v)
  if V.params[name] == nil then return false end
  V.params[name] = v
  return true
end
function Parameter(name)
  return {get = function(self) return V.params[name] end}
end

rc = {}
function rc:get_pwm(c)
  if V.inject_error then error('injected failure') end
  if c < 1 or c > 16 then error('bad argument #1 to get_pwm') end
  return V.radio_in[c]
end

SRV_Channels = {}
function SRV_Channels:set_output_scaled(func, value)
  V.scaled[func] = value
  for c = 1, 16 do
    if V.params['SERVO' .. c .. '_FUNCTION'] == func then V.srv[c].have_pwm = false end
  end
end
function SRV_Channels:set_output_pwm_chan_timeout(chan, pwm, timeout_ms)
  local s = V.srv[chan + 1]
  s.counter = (timeout_ms * 1000 + LOOP_US - 1) // LOOP_US
  s.override = true
  local had = s.have_pwm
  s.out = pwm
  s.have_pwm = true
  if not had then s.have_pwm = false end
end

gcs = {}
function gcs:send_text(sev, text) V.texts[#V.texts + 1] = text end

function millis()
  local v = ms()
  return {toint = function() return v end}
end

local function calc_pwm()            -- SRV_Channels::calc_pwm, every main loop
  for c = 1, 16 do
    local s = V.srv[c]
    if s.counter == 0 then s.override = false else s.override = true; s.counter = s.counter - 1 end
    if not s.have_pwm and not s.override then
      local f = V.params['SERVO' .. c .. '_FUNCTION']
      if f >= 94 and f <= 109 then
        s.out = V.params['SERVO' .. c .. '_TRIM']        -- angle type, output 0
      else
        s.out = V.params['SERVO' .. c .. '_MIN']         -- range type, output 0
      end
    end
  end
end

-- the Pi: RC overrides at 20 Hz, toggle on RC16
local PI = {on = false, cmd = {1500, 1000, 1500}, toggle = false, freeze_toggle = false, next_ms = 0}
local function pi_tick()
  if not PI.on or ms() < PI.next_ms then return end
  PI.next_ms = PI.next_ms + 50
  for i = 1, 4 do
    if PI.cmd[i] ~= nil then V.radio_in[8 + i] = PI.cmd[i] end
  end
  if not PI.freeze_toggle then PI.toggle = not PI.toggle end
  V.radio_in[16] = PI.toggle and 1900 or 1100
end

local function boot(params, script_start_ms)
  V = new_vehicle(params)
  PI.on, PI.toggle, PI.freeze_toggle, PI.next_ms = false, false, false, 0
  V.start_ms = script_start_ms or 2000      -- scripting starts after boot
end

local function run(seconds)
  local stop_us = V.us + math.floor(seconds * 1e6)
  while V.us < stop_us do
    V.us = V.us + LOOP_US
    pi_tick()
    if V.alive then
      if V.fn == nil and ms() >= V.start_ms then
        local chunk = assert(loadfile(SCRIPT))
        V.fn, V.next_ms = chunk()
        V.next_ms = ms() + V.next_ms
      elseif V.fn ~= nil and ms() >= V.next_ms then
        local delay
        V.fn, delay = V.fn()
        V.next_ms = V.next_ms + delay
      end
    end
    calc_pwm()
  end
end

local function out(aux) return V.srv[8 + aux].out end
local function outs() return string.format('%d/%d/%d', out(1), out(2), out(3)) end
local function said(pattern)
  for _, t in ipairs(V.texts) do if t:find(pattern) then return true end end
  return false
end
-- time until all three outputs equal want (nil if not within limit_s)
local function time_until(want, limit_s)
  local t0 = V.us
  while V.us - t0 <= limit_s * 1e6 do
    if out(1) == want[1] and out(2) == want[2] and out(3) == want[3] then
      return (V.us - t0) / 1e6
    end
    run(0.0025)
  end
  return nil
end

local STOPS = {AUVW_STOP1 = 1500, AUVW_STOP2 = 1000, AUVW_STOP3 = 1500}
local function with(extra)
  local p = {}
  for k, v in pairs(STOPS) do p[k] = v end
  for k, v in pairs(extra or {}) do p[k] = v end
  return p
end

-- ---------------------------------------------------------------- tests
print('== boot, no Pi')
boot(with())
run(1.9)
check('before the script starts: no pulse on AUX1-3', outs() == '0/0/0', outs())
run(0.3)
check('script running: every ESC at its stop pulse', outs() == '1500/1000/1500', outs())
check('SERVO10_TRIM synced to AUVW_STOP2', V.params.SERVO10_TRIM == 1000, tostring(V.params.SERVO10_TRIM))
run(5)
check('still at stop 5 s later with no Pi', outs() == '1500/1000/1500', outs())
check('reported the stop pulses', said('AUX2 stop pulse 1000 us'))

print('== Pi streams commands')
PI.on, PI.next_ms, PI.cmd = true, ms(), {1600, 1200, 1400}
local t = time_until({1600, 1200, 1400}, 1.0)
check('outputs follow the Pi', t ~= nil, outs())
check('...within 0.2 s (3 toggle flips)', t and t <= 0.2, tostring(t))
check('reported link up', said('Pi link up'))
run(3)
check('keeps following', outs() == '1600/1200/1400', outs())

print('== Pi goes silent (driver, mavros or Pi dead)')
PI.on = false
t = time_until({1500, 1000, 1500}, 1.0)
check('every ESC back at stop', t ~= nil, outs())
check('...within AUVW_TMO_MS + 2 loops (<= 0.35 s)', t and t <= 0.35, tostring(t))
check('reported thrusters STOPPED', said('thrusters STOPPED'))
run(5)
check('stays stopped although radio_in still holds 1600/1200/1400', outs() == '1500/1000/1500', outs())

print('== Pi comes back')
PI.on, PI.next_ms = true, ms()
check('follows again', time_until({1600, 1200, 1400}, 1.0) ~= nil, outs())

print('== commands keep coming but the toggle freezes')
PI.freeze_toggle = true
t = time_until({1500, 1000, 1500}, 1.0)
check('stopped (a stuck sender is not a live Pi)', t ~= nil and t <= 0.35, tostring(t) .. ' ' .. outs())
PI.freeze_toggle = false
time_until({1600, 1200, 1400}, 1.0)

print('== invalid command on one channel')
PI.cmd = {2500, 1200, 1400}
run(0.2)
check('AUX1 at stop, the others follow', outs() == '1500/1200/1400', outs())
PI.cmd = {1600, 1200, 1400}
run(0.2)

print('== the script itself dies while the thrusters run')
check('precondition: running at 1600/1200/1400', outs() == '1600/1200/1400', outs())
V.alive = false
t = time_until({1500, 1000, 1500}, 1.0)
check('ArduPilot returns every pin to SERVOn_TRIM = stop', t ~= nil, outs())
check('...within HOLD_MS (<= 0.11 s)', t and t <= 0.11, tostring(t))
run(5)
check('and holds it', outs() == '1500/1000/1500', outs())

print('== Lua error inside the loop')
boot(with())
PI.on, PI.next_ms, PI.cmd = true, 0, {1600, 1200, 1400}
run(3)
check('precondition: following', outs() == '1600/1200/1400', outs())
V.inject_error = true
run(0.2)
check('error caught, ESCs at stop... ', outs() == '1500/1000/1500', outs())
check('...error reported', said('error, thrusters stopped'))
V.inject_error = false
run(0.5)
check('recovers and follows again', outs() == '1600/1200/1400', outs())

print('== AUVW_ENABLE = 0')
V.params.AUVW_ENABLE = 0
run(0.2)
check('ignores the Pi, holds stop', outs() == '1500/1000/1500', outs())
check('reported', said('AUVW_ENABLE = 0'))
V.params.AUVW_ENABLE = 1
check('re-enabled: follows within 0.3 s', time_until({1600, 1200, 1400}, 0.3) ~= nil, outs())

print('== AUVW_STOP3 not set')
boot(with({AUVW_STOP3 = 0}))
PI.on, PI.next_ms = true, 2500
run(4)
check('AUX3 never driven (no pulse, ESC never arms)', out(3) == 0, outs())
check('AUX1/AUX2 still work', out(1) == 1600 and out(2) == 1200, outs())
check('reported', said('AUVW_STOP3 not set'))

print('== SERVO11_FUNCTION left at 0 (Disabled)')
boot(with({SERVO11_FUNCTION = 0}))
PI.on, PI.next_ms = true, 2500
run(4)
check('AUX3 never driven', out(3) == 0, outs())
check('reported the fix', said('set SERVO11_FUNCTION = 96'))

print('== bad AUVW_TOG_RC')
boot(with({AUVW_TOG_RC = 20}))
PI.on, PI.next_ms = true, 2500
run(4)
check('never follows, holds stop', outs() == '1500/1000/1500', outs())
check('reported', said('AUVW_TOG_RC = 20 is invalid'))

-- ---------------------------------------------------------------- AUX4 (rear depth thruster)
print('== AUX4 not configured: the first three outputs are unaffected')
boot(with())
PI.on, PI.next_ms, PI.cmd = true, 2500, {1600, 1200, 1400, 1700}
run(4)
check('AUX4 never driven (no pulse)', out(4) == 0, tostring(out(4)))
check('AUX1-3 follow as before', outs() == '1600/1200/1400', outs())
check('reported why', said('set SERVO12_FUNCTION = 97'))

print('== AUX4 configured: SERVO12_FUNCTION = 97, AUVW_STOP4 = 1500')
boot(with({SERVO12_FUNCTION = 97, AUVW_STOP4 = 1500}))
run(2.3)
check('no Pi: AUX4 at its stop pulse', out(4) == 1500, tostring(out(4)))
check('SERVO12_TRIM synced to AUVW_STOP4', V.params.SERVO12_TRIM == 1500, tostring(V.params.SERVO12_TRIM))
check('reported the stop pulse', said('AUX4 stop pulse 1500 us'))
PI.on, PI.next_ms, PI.cmd = true, ms(), {1600, 1200, 1400, 1700}
run(1.0)
check('AUX4 follows the Pi on RC12', out(4) == 1700, tostring(out(4)))
check('AUX1-3 follow too', outs() == '1600/1200/1400', outs())
PI.on = false
run(0.5)
check('Pi silent: AUX4 back at stop within 0.5 s', out(4) == 1500, tostring(out(4)))
check('...and so are AUX1-3', outs() == '1500/1000/1500', outs())
PI.on, PI.next_ms, PI.cmd = true, ms(), {1600, 1200, 1400, 900}
run(1.0)
check('"no command" (900) on RC12 holds AUX4 at stop', out(4) == 1500, tostring(out(4)))
PI.cmd = {1600, 1200, 1400, 1700}
run(1.0)
check('precondition: AUX4 running at 1700', out(4) == 1700, tostring(out(4)))
V.alive = false
run(0.3)
check('script dies: AUX4 returns to SERVO12_TRIM = stop', out(4) == 1500, tostring(out(4)))

print('== forward-only ESC on AUX4 (AUVW_STOP4 = 1000)')
boot(with({SERVO12_FUNCTION = 97, AUVW_STOP4 = 1000}))
PI.on, PI.next_ms, PI.cmd = true, 2500, {1500, 1000, 1500, 1300}
run(4)
check('follows', out(4) == 1300, tostring(out(4)))
PI.on = false
run(0.5)
check('Pi silent: stops at 1000, not 1500', out(4) == 1000, tostring(out(4)))

print('== toggle on RC12 is no longer allowed (RC12 is AUX4 now)')
boot(with({AUVW_TOG_RC = 12}))
PI.on, PI.next_ms = true, 2500
run(4)
check('never follows, holds stop', outs() == '1500/1000/1500', outs())
check('reported', said('AUVW_TOG_RC = 12 is invalid %(use 13..16%)'))

print(string.format('\n%d/%d checks passed', checks - failures, checks))
os.exit(failures == 0 and 0 or 1)
