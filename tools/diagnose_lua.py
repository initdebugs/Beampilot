import os
import logging
from beamngpy import BeamNGpy

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

DEFAULT_BEAMNG_HOME = r"C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0"

def diagnose():
    bng = BeamNGpy('localhost', 64256, home=DEFAULT_BEAMNG_HOME)
    try:
        logger.info("Connecting to BeamNG...")
        bng.open(launch=False)
        
        def run_lua(cmd):
            if hasattr(bng, 'execute_lua_chunk'):
                return bng.execute_lua_chunk(cmd)
            else:
                return bng.queue_lua_command(cmd)

        # 1. Query paths
        home_path = run_lua("return FS:getHomePath()")
        user_path = run_lua("return FS:getUserPath()")
        logger.info(f"HomePath: {home_path}")
        logger.info(f"UserPath: {user_path}")
        
        # 2. Get project paths
        project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        lua_root = os.path.join(project_root, "lua")
        lua_root = lua_root.replace("\\", "/")
        
        lua_file_rel = "ge/extensions/beampilot/destination_bridge.lua"
        lua_file_abs = os.path.join(lua_root, lua_file_rel).replace("\\", "/")
        
        logger.info(f"Project root: {project_root}")
        logger.info(f"LUA root: {lua_root}")
        logger.info(f"LUA file (abs): {lua_file_abs}")
        
        # 3. Check if file exists physically
        if os.path.exists(lua_file_abs):
            logger.info("File exists physically on disk.")
        else:
            logger.error("File DOES NOT exist physically on disk at that path!")
            return

        # 4. Try FS:fileExists before mounting
        vpath = f"/lua/{lua_file_rel}"
        exists = run_lua(f"return FS:fileExists('{vpath}')")
        logger.info(f"FS:fileExists('{vpath}') before mount: {exists}")
        
        # 5. Try mounting
        # FS:mount(physicalPath, virtualPath)
        mount_cmd = f"return FS:mount('{lua_root}', '/')"
        mount_success = run_lua(mount_cmd)
        logger.info(f"FS:mount('{lua_root}', '/') result: {mount_success}")
        
        # 6. Check FS:fileExists after mounting
        exists = run_lua(f"return FS:fileExists('{vpath}')")
        logger.info(f"FS:fileExists('{vpath}') after mount: {exists}")
        
        # 7. Try mounting to a unique path
        unique_vpath = "/beampilot_mod/"
        mount_cmd2 = f"return FS:mount('{lua_root}', '{unique_vpath}')"
        mount_success2 = run_lua(mount_cmd2)
        logger.info(f"FS:mount('{lua_root}', '{unique_vpath}') result: {mount_success2}")
        
        exists2 = run_lua(f"return FS:fileExists('{unique_vpath}{lua_file_rel}')")
        logger.info(f"FS:fileExists('{unique_vpath}{lua_file_rel}') after unique mount: {exists2}")

        # 8. Try require
        req_path = "beampilot/destination_bridge"
        logger.info(f"Trying require('{req_path}')...")
        run_lua(f"package.loaded['{req_path}'] = nil")
        res = run_lua(f"return require('{req_path}') ~= nil")
        logger.info(f"require('{req_path}') result: {res}")

        # 9. Try dofile (absolute path)
        logger.info(f"Trying dofile('{lua_file_abs}')...")
        try:
            dofile_cmd = f"return pcall(dofile, '{lua_file_abs}')"
            df_res = run_lua(dofile_cmd)
            logger.info(f"pcall(dofile, '{lua_file_abs}') result: {df_res}")
        except Exception as e:
            logger.error(f"dofile failed: {e}")

    finally:
        bng.close()

if __name__ == "__main__":
    diagnose()
