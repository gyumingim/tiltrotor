@echo off
rem STL -> STEP GUI (build123d venv)
start "" "%~dp0.venv\Scripts\pythonw.exe" "%~dp0tiltrotor\tools\stl2step_gui.py"
