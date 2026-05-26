import os
import logging
from beamngpy import BeamNGpy

logging.basicConfig(level=logging.DEBUG)

def probe():
    home = r"C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0"
    bng = BeamNGpy("localhost", 64256, home=home)
    try:
        bng.open(launch=False)
        print("Methods of BNG object:")
        for m in dir(bng):
            if not m.startswith("_"):
                print(f"  {m}")
                
        # Try to get user path with various methods
        cmds = [
            "return FS:getUserPath()",
            "FS:getUserPath()"
        ]
        
        print("\nTesting queue_lua_command with response=True...")
        try:
            res = bng.queue_lua_command("return 'hello_success'", response=True)
            print(f"  Result: {res}")
        except Exception as e:
            print(f"  Error: {e}")

        # Try to see what queue_lua_command actually does
        import inspect
        print(f"\nqueue_lua_command signature: {inspect.signature(bng.queue_lua_command)}")

    finally:
        # Don't close so we don't annoy the user
        pass

if __name__ == "__main__":
    probe()
