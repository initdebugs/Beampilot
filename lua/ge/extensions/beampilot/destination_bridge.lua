-- BeamPilot destination bridge (Phase 0 stub)
--
-- Lives in the GameEngine Lua VM. In Phase 4 this exposes the player-selected
-- destination position and nearby traffic signal states to the Python backend
-- via BeamNGpy's queue_lua_command interface. For Phase 0 it is a stub that
-- only logs on load and answers a ping — used to confirm the mod installs
-- and the GE VM picks it up.

local M = {}

local function log_info(msg)
    log('I', 'beampilot', msg)
end

function M.onExtensionLoaded()
    log_info('destination_bridge loaded (Phase 0 stub)')
end

function M.ping()
    return 'pong'
end

return M
