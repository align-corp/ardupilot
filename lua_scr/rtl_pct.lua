-- Monitor battery percentage and trigger RTL / LAND at fixed thresholds
-- RTL is triggered only when far enough from home, LAND is always triggered

----------------------------------------------
--- Configuration parameters
----------------------------------------------
local DEFAULT_RTL_PCT = 15  -- battery % to trigger RTL
local DEFAULT_LAND_PCT = 5  -- battery % to trigger LAND
local DEFAULT_DIST = 30     -- minimum distance/altitude from home (m) to trigger RTL

----------------------------------------------
--- script start, don't change below this line
----------------------------------------------
local UPDATE_MS = 1000
local BATT_INSTANCE = 0
local RTL_MODE = 6
local LAND_MODE = 9
local PARAM_TABLE_KEY = 83

-- Variables
local rtl_engaged = false
local land_engaged = false

-- add a parameter and bind it to a variable
local function bind_add_param(name, idx, default_value)
    assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_value), string.format('could not add param %s', name))
    local p = Parameter()
    assert(p:init('RTLP_' .. name), string.format('could not find %s parameter', name))
    return p
end

-- add param table
assert(param:add_table(PARAM_TABLE_KEY, "RTLP_", 4), 'rtl_pct: could not add param table')

local RTLP_ENABLE = bind_add_param('ENABLE', 1, 1)
local RTLP_RTL_PCT = bind_add_param('RTL_PCT', 2, DEFAULT_RTL_PCT)
local RTLP_LAND_PCT = bind_add_param('LAND_PCT', 3, DEFAULT_LAND_PCT)
local RTLP_DIST = bind_add_param('DIST', 4, DEFAULT_DIST)

local function update()
    -- reset when disarmed
    if not arming:is_armed() then
        rtl_engaged = false
        land_engaged = false
        return update, UPDATE_MS
    end

    -- return if not enabled
    if RTLP_ENABLE:get() < 1 then
        return update, UPDATE_MS
    end

    -- needs a current sensor or a percentage override from another script
    local percent = battery:capacity_remaining_pct(BATT_INSTANCE)
    if not percent then
        return update, UPDATE_MS
    end

    -- return if already in LAND
    local mode = vehicle:get_mode()
    if mode == LAND_MODE or land_engaged then
        return update, UPDATE_MS
    end

    if percent < RTLP_LAND_PCT:get() then
        if vehicle:set_mode(LAND_MODE) then
            gcs:send_text(3, string.format("Low battery! %d%% remaining, start LAND", percent))
            land_engaged = true
        else
            gcs:send_text(3, "rtl_pct: failed to set LAND")
        end
        return update, UPDATE_MS
    end

    -- return if already in RTL
    if mode == RTL_MODE or rtl_engaged then
        return update, UPDATE_MS
    end

    if percent >= RTLP_RTL_PCT:get() then
        return update, UPDATE_MS
    end

    -- return if home position is not valid
    if not ahrs:home_is_set() then
        return update, UPDATE_MS
    end

    local home = ahrs:get_home()
    local current_loc = ahrs:get_location()
    local negative_alt = ahrs:get_relative_position_D_home()
    if not home or not current_loc or not negative_alt then
        return update, UPDATE_MS
    end

    -- skip RTL if close to home (both horizontally and vertically)
    local distance_m = home:get_distance(current_loc)
    local alt = -negative_alt
    local minimum_dist = math.max(RTLP_DIST:get(), 0)
    if distance_m < minimum_dist and alt < minimum_dist then
        return update, UPDATE_MS
    end

    if vehicle:set_mode(RTL_MODE) then
        gcs:send_text(3, string.format("Low battery! %d%% remaining, start RTL", percent))
        rtl_engaged = true
    else
        gcs:send_text(3, "rtl_pct: failed to set RTL")
    end

    return update, UPDATE_MS
end

gcs:send_text(6, "rtl_pct.lua is running")
return update, UPDATE_MS
