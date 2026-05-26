-- BeamPilot destination bridge
--
-- Lives in the GameEngine Lua VM. Exposes the player-selected navigation route
-- and destination to the Python backend via BeamNGpy's queue_lua_command.
--
-- Source of truth (beampilot_technical_spec.md §3): the player sets a destination
-- via the in-game BigMap, which populates core_groundMarkers.routePlanner.path
-- with a list of vec3 waypoints. The destination is the last entry.

local M = {}

local function log_info(msg)
    log('I', 'beampilot', msg)
end

-- Use bare identifier access so Lua's normal lookup (custom env → _G) finds
-- the global wherever BeamNG actually places it. rawget(_G, ...) skips
-- metatable __index and misses globals stored on a sandboxed env.
local function getGroundMarkers()
    if core_groundMarkers then return core_groundMarkers end
    if core_groundmarkers then return core_groundmarkers end
    if extensions then
        if extensions.core_groundMarkers then return extensions.core_groundMarkers end
        if extensions.core_groundmarkers then return extensions.core_groundmarkers end
        if extensions.load then
            pcall(extensions.load, 'core/groundMarkers')
            if core_groundMarkers then return core_groundMarkers end
            if extensions.core_groundMarkers then return extensions.core_groundMarkers end
        end
    end
    return nil
end

-- BeamNG's vec3 may be a Lua table (with metatable), userdata, or LuaJIT cdata
-- (FFI-backed). pcall the field access so metatables that throw on missing
-- fields don't take the whole bridge down.
local function vec3ToList(v)
    if v == nil then return nil end
    local t = type(v)
    if t == "table" or t == "userdata" or t == "cdata" then
        local ok, x, y, z = pcall(function() return v.x, v.y, v.z end)
        if ok and type(x) == "number" and type(y) == "number" and type(z) == "number" then
            return {x, y, z}
        end
    end
    if t == "table" and type(v[1]) == "number" and type(v[2]) == "number" and type(v[3]) == "number" then
        return {v[1], v[2], v[3]}
    end
    return nil
end

-- routePlanner.path entries are usually waypoint names (strings) or node IDs,
-- not vec3 positions — BeamNG's router returns map node references. Resolve
-- them through map.getMap().nodes[name].pos. Also accept the rare case where
-- they're already vec3 or a table embedding one.
local function pathEntryToList(p)
    local pos = vec3ToList(p)
    if pos then return pos end

    if (type(p) == "string" or type(p) == "number") and map and map.getMap then
        local m = map.getMap()
        if m and m.nodes then
            local node = m.nodes[p]
            if node then
                local v = vec3ToList(node.pos or node)
                if v then return v end
            end
        end
    end

    if type(p) == "table" then
        for _, fname in ipairs({"pos", "position", "wp", "node"}) do
            if p[fname] then
                local v = vec3ToList(p[fname])
                if v then return v end
            end
        end
    end

    return nil
end

-- Try every plausible spelling and shape for the route data. BeamNG's
-- groundMarkers extension has gone through a couple of API shapes; cover them
-- all and tell the caller which one matched.
local function extractPath(gm)
    if gm.routePlanner and gm.routePlanner.path then
        return gm.routePlanner.path, 'routePlanner.path'
    end
    if gm.routePlanners then
        local first = gm.routePlanners[1]
        if first and first.path then
            return first.path, 'routePlanners[1].path'
        end
    end
    if gm.path then return gm.path, 'path' end
    if gm.route and gm.route.path then return gm.route.path, 'route.path' end
    return nil, nil
end

-- Survey of every plausible global / extensions entry that might hold
-- groundMarkers, navigation, or related route state. Logged once per session.
local _diag_logged = false
local function logOneShotDiagnostics()
    if _diag_logged then return end
    _diag_logged = true

    local function present(name)
        return _G[name] ~= nil
    end

    log_info('BEAMPILOT_BRIDGE_DIAG: bare globals: '
        .. 'core_groundMarkers=' .. tostring(present('core_groundMarkers'))
        .. ', core_groundmarkers=' .. tostring(present('core_groundmarkers'))
        .. ', core_navigation=' .. tostring(present('core_navigation'))
        .. ', map=' .. tostring(present('map'))
        .. ', extensions=' .. tostring(present('extensions')))

    if extensions then
        local extList = {}
        for k, _ in pairs(extensions) do
            local kStr = tostring(k)
            if kStr:find('groundMarker') or kStr:find('groundmarker')
                or kStr:find('navigation') or kStr:find('route') then
                table.insert(extList, kStr)
            end
        end
        log_info('BEAMPILOT_BRIDGE_DIAG: matching extensions keys: ['
            .. table.concat(extList, ', ') .. ']')
    end

    local gm = getGroundMarkers()
    if gm then
        local fields = {}
        for k, _ in pairs(gm) do
            table.insert(fields, tostring(k))
        end
        log_info('BEAMPILOT_BRIDGE_DIAG: gm fields: [' .. table.concat(fields, ', ') .. ']')
    else
        log_info('BEAMPILOT_BRIDGE_DIAG: gm NOT resolved by any lookup')
    end
end

function M.onExtensionLoaded()
    log_info('destination_bridge loaded')
end

function M.getRoutePositions()
    logOneShotDiagnostics()

    local routeArr = {}
    -- Force JSON-array encoding even when empty (dkjson convention used by BeamNG).
    setmetatable(routeArr, {__jsontype = 'array'})

    local result = {
        route = routeArr,
        destination = nil,
        debug = {
            has_groundMarkers_global = (core_groundMarkers ~= nil),
            has_groundmarkers_lc_global = (core_groundmarkers ~= nil),
            has_ext_groundMarkers = (extensions ~= nil and extensions.core_groundMarkers ~= nil),
            has_ext_groundmarkers_lc = (extensions ~= nil and extensions.core_groundmarkers ~= nil),
            has_map = (map ~= nil),
        }
    }

    local gm = getGroundMarkers()
    result.debug.gm_resolved = (gm ~= nil)
    if not gm then
        return result
    end

    -- Expose what fields exist on the extension so we can adapt if the API moves.
    local fields = {}
    for k, _ in pairs(gm) do
        table.insert(fields, tostring(k))
    end
    result.debug.gm_fields = fields

    local path, pathSource = extractPath(gm)
    result.debug.path_source = pathSource
    result.debug.path_found = (path ~= nil)
    if not path then
        return result
    end

    result.debug.path_len = #path
    -- Record the shape of the first entry so we can adapt if our heuristics miss.
    if path[1] ~= nil then
        result.debug.path1_type = type(path[1])
        result.debug.path1_str = tostring(path[1])
        if type(path[1]) == "table" then
            local keys = {}
            local sample = {}
            for k, v in pairs(path[1]) do
                table.insert(keys, tostring(k))
                if #sample < 6 then
                    table.insert(sample, tostring(k) .. '=' .. tostring(v))
                end
            end
            result.debug.path1_keys = keys
            result.debug.path1_sample = sample
        end
    end

    for _, p in ipairs(path) do
        local pos = pathEntryToList(p)
        if pos then
            table.insert(result.route, pos)
        end
    end
    result.debug.resolved_count = #result.route

    -- Destination: prefer the extension's own getTargetPos() (always a vec3),
    -- fall back to the last resolved path point.
    if gm.getTargetPos then
        local ok, target = pcall(gm.getTargetPos)
        if ok then
            local v = vec3ToList(target)
            if v then result.destination = v end
        end
    end
    if not result.destination and #result.route > 0 then
        result.destination = result.route[#result.route]
    end

    return result
end

-- Returns a JSON string. Python decodes this to avoid relying on BeamNGpy's
-- recursive Lua-table → Python-dict conversion (which struggles with mixed
-- numeric/string key tables).
function M.getRoutePositionsJSON()
    local data = M.getRoutePositions()
    return jsonEncode(data)
end

function M.ping()
    return 'pong'
end

return M
