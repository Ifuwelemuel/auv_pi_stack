--[[
auv_watchdog.lua: the Pixhawk (ArduSub 4.7) half of the thruster output (D18).

The Raspberry Pi's thruster_driver streams RC overrides through mavros at 20 Hz:
    RC9..RC12         pulse width for AUX1..AUX4 (SERVO9..12), in us
    RC16              toggle: 1100 / 1900, flipped on EVERY message
This script copies RC9-12 to AUX1-4 only while the toggle keeps flipping.
If it stops flipping for AUVW_TMO_MS (Pi, driver or mavros dead, cable cut),
every AUX output goes to its own stop pulse, AUVW_STOPn.

Why a script: ArduSub on its own holds the last value. Both DO_SET_SERVO and
an expired RC override left the thruster spinning in the 29 Oct 2026 tests,
because RC_Channel::update() keeps radio_in when an override times out.

Why SERVOn_FUNCTION = Script1..4 and not Disabled: each write below lasts
HOLD_MS. If this script itself dies, ArduPilot then recomputes the output
from the Script function, which is angle-type with output 0, i.e.
SERVOn_TRIM. The script keeps SERVOn_TRIM equal to AUVW_STOPn, so even a dead
script leaves the ESCs at their stop pulse within HOLD_MS. With function 0
(Disabled) the pin would keep the last value forever.

At boot the AUX pins send no pulse at all until this script starts (a few
seconds after power-up); from then on they send the stop pulses, with or
without the Pi. An ESC therefore arms whenever its battery is switched on
after the Pixhawk has booted.

Parameters (created by this script; change them in QGC, no reboot needed):
    AUVW_ENABLE    1 = run. 0 = ignore the Pi, hold every ESC at stop.
    AUVW_TMO_MS    Pi silence that trips the failsafe (default 300 ms)
    AUVW_TOG_RC    RC channel carrying the toggle, 13..16 (default 16)
    AUVW_STOP1..4  stop pulse of the ESC on AUX1..4, in us. 0 = NOT SET:
                   that output is never driven, so that ESC never arms.
                   Must equal *_stop_us in calibration.yaml; thruster_driver
                   checks this at every start and refuses to run otherwise.

Also required (once, then reboot):
    SCR_ENABLE = 1, BRD_SAFETY_DEFLT = 0,
    SERVO9_FUNCTION = 94, SERVO10_FUNCTION = 95, SERVO11_FUNCTION = 96,
    SERVO12_FUNCTION = 97
Install: copy this file to the SD card as APM/scripts/auv_watchdog.lua
--]]

local PARAM_TABLE_KEY    = 87
local PARAM_TABLE_PREFIX = 'AUVW_'
local NUM_AUX            = 4      -- AUX1..4 = SERVO9..12, fed by RC9..12
local FUNC_SCRIPT1       = 94     -- SERVOn_FUNCTION of AUXi must be 93 + i
local LOOP_MS            = 20     -- 50 Hz
local HOLD_MS            = 100    -- each write lasts this long; then SERVOn_TRIM
local PULSE_MIN          = 950    -- anything outside this is not an ESC command
local PULSE_MAX          = 2050
local TOGGLE_LO, TOGGLE_HI, TOGGLE_TOL = 1100, 1900, 50
local REARM_TOGGLES      = 3      -- flips needed before following the Pi again
local CONFIG_EVERY_MS    = 1000   -- parameter lookups are slow; re-read 1 Hz
local SEV_CRITICAL, SEV_WARNING, SEV_INFO = 2, 4, 6

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 3 + NUM_AUX),
       'AUVW: could not add param table')
local function add_param(name, idx, default)
  assert(param:add_param(PARAM_TABLE_KEY, idx, name, default),
         'AUVW: could not add param ' .. name)
  return Parameter(PARAM_TABLE_PREFIX .. name)
end
local ENABLE = add_param('ENABLE', 1, 1)
local TMO_MS = add_param('TMO_MS', 2, 300)
local TOG_RC = add_param('TOG_RC', 3, 16)
local STOP = {}
for i = 1, NUM_AUX do
  STOP[i] = add_param('STOP' .. i, 3 + i, 0)
end

-- state -------------------------------------------------------------------
local cfg = {}            -- cfg[i] = stop pulse of AUXi, or false = do not drive
local cfg_state = {}      -- last reported config text per AUX (report changes only)
local cfg_ms = nil
local last_toggle = nil   -- 0 or 1
local last_flip_ms = nil
local flips = 0
local passing = false     -- true = AUX outputs follow the Pi
local was_enabled = nil
local bad_tog_rc = false
local last_err_ms = nil

local function say(sev, fmt, ...)
  gcs:send_text(sev, 'AUVW: ' .. string.format(fmt, ...))
end

local function valid_pulse(v)
  return v ~= nil and v >= PULSE_MIN and v <= PULSE_MAX
end

-- Stop pulse for AUXi, or nil plus the reason it must not be driven.
local function channel_config(i)
  local servo = 8 + i
  local want_func = FUNC_SCRIPT1 + i - 1
  if param:get(string.format('SERVO%d_FUNCTION', servo)) ~= want_func then
    return nil, string.format('AUX%d not driven: set SERVO%d_FUNCTION = %d and reboot',
                              i, servo, want_func)
  end
  local stop = STOP[i]:get()
  if not valid_pulse(stop) then
    return nil, string.format('AUX%d not driven: AUVW_STOP%d not set', i, i)
  end
  return math.floor(stop + 0.5)
end

local function refresh_config(now)
  for i = 1, NUM_AUX do
    local stop, why = channel_config(i)
    if stop then
      -- The pin falls back to SERVOn_TRIM if this script dies: keep it = stop.
      -- param:set changes RAM only, nothing is written to storage.
      local trim = string.format('SERVO%d_TRIM', 8 + i)
      if param:get(trim) ~= stop then
        param:set(trim, stop)
      end
    end
    local text = stop and string.format('AUX%d stop pulse %d us', i, stop) or why
    if text ~= cfg_state[i] then
      say(stop and SEV_INFO or SEV_CRITICAL, '%s', text)
      cfg_state[i] = text
    end
    cfg[i] = stop or false
  end
  cfg_ms = now
end

local function read_toggle()
  local ch = math.floor(TOG_RC:get())
  if ch < 8 + NUM_AUX + 1 or ch > 16 then
    if not bad_tog_rc then
      say(SEV_CRITICAL, 'AUVW_TOG_RC = %d is invalid (use %d..16)', ch, 8 + NUM_AUX + 1)
      bad_tog_rc = true
    end
    return nil
  end
  bad_tog_rc = false
  local v = rc:get_pwm(ch)
  if v == nil then return nil end
  if math.abs(v - TOGGLE_LO) <= TOGGLE_TOL then return 0 end
  if math.abs(v - TOGGLE_HI) <= TOGGLE_TOL then return 1 end
  return nil
end

-- Is the Pi alive? It is if the toggle flipped within AUVW_TMO_MS, and has
-- flipped REARM_TOGGLES times in a row with no gap longer than that.
local function update_link(now)
  local tmo = TMO_MS:get()
  local tog = read_toggle()
  if tog ~= nil and tog ~= last_toggle then
    if last_flip_ms ~= nil and now - last_flip_ms <= tmo then
      flips = math.min(flips + 1, REARM_TOGGLES)
    else
      flips = 1
    end
    last_toggle = tog
    last_flip_ms = now
  end
  local fresh = last_flip_ms ~= nil and now - last_flip_ms <= tmo
  if not fresh then
    flips = 0
  end
  local follow = fresh and flips >= REARM_TOGGLES
  if follow ~= passing then
    passing = follow
    if passing then
      say(SEV_INFO, 'Pi link up, thrusters follow the Pi')
    else
      say(SEV_CRITICAL, 'Pi silent for %d ms, thrusters STOPPED', math.floor(tmo))
    end
  end
end

local function drive_all(follow_pi)
  for i = 1, NUM_AUX do
    local stop = cfg[i]
    if stop then
      local pwm = stop
      if follow_pi then
        local cmd = rc:get_pwm(8 + i)
        if valid_pulse(cmd) then
          pwm = cmd
        end
      end
      -- Clear ArduPilot's "PWM set directly" flag for this output, so that
      -- when the write below expires the pin returns to SERVOn_TRIM instead
      -- of holding this value.
      SRV_Channels:set_output_scaled(FUNC_SCRIPT1 + i - 1, 0)
      SRV_Channels:set_output_pwm_chan_timeout(8 + i - 1, pwm, HOLD_MS)
    end
  end
end

local function update()
  local now = millis():toint()
  if cfg_ms == nil or now - cfg_ms >= CONFIG_EVERY_MS then
    refresh_config(now)
  end
  if ENABLE:get() ~= 1 then
    if was_enabled ~= false then
      say(SEV_WARNING, 'AUVW_ENABLE = 0: ignoring the Pi, thrusters held at stop')
      was_enabled = false
    end
    passing, flips, last_flip_ms = false, 0, nil
    drive_all(false)
    return
  end
  if was_enabled ~= true then
    say(SEV_INFO, 'watchdog running, timeout %d ms', math.floor(TMO_MS:get()))
    was_enabled = true
  end
  update_link(now)
  drive_all(passing)
end

-- Any Lua error: report it (at most every 5 s), stop the thrusters, carry on.
local function protected()
  local ok, err = pcall(update)
  if not ok then
    passing, flips, last_flip_ms = false, 0, nil
    local now = millis():toint()
    if last_err_ms == nil or now - last_err_ms >= 5000 then
      gcs:send_text(SEV_CRITICAL, 'AUVW: error, thrusters stopped: ' .. tostring(err))
      last_err_ms = now
    end
    pcall(drive_all, false)
  end
  return protected, LOOP_MS
end

gcs:send_text(SEV_INFO, 'AUVW: auv_watchdog.lua loaded')
return protected, 100
