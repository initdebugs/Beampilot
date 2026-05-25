@echo off
REM Launch BeamNG.tech with the BeamNGpy RPC listener enabled on port 64256.
REM Without these arguments BeamNG starts but does not open the BeamNGpy port,
REM so BeamPilot's Connect button fails with BNGDisconnectedError.
REM
REM Args:
REM   -nosteam       Skip Steam integration (required for .tech use)
REM   -tcom          Enable the tech communication server
REM   -tport 64256   Port BeamPilot connects to (matches DEFAULT_PORT in connection.py)

set BEAMNG_EXE=C:\Users\initd\Documents\BeamNG.tech.v0.38.5.0\Bin64\BeamNG.tech.x64.exe

if not exist "%BEAMNG_EXE%" (
    echo ERROR: BeamNG.tech not found at:
    echo   %BEAMNG_EXE%
    echo Edit the BEAMNG_EXE variable at the top of this script.
    pause
    exit /b 1
)

echo Launching BeamNG.tech with BeamNGpy listener on port 64256...
start "" "%BEAMNG_EXE%" -nosteam -tcom -tport 64256
