# Agricultural Robot Tracking

Study how passive front casters affect the tracking of a heavy rear-driven agricultural robot. The Python simulations compare a controller that models caster motion with a baseline during turns, reversals, payload changes and torque saturation.

## Getting started

Python 3 with NumPy, SciPy and Matplotlib for simulation. The hardware tools additionally require pyserial, smbus2, a configured STM32 board and the matching robot. Fusion scripts require Autodesk Fusion.

Run from the repository root:

```sh
python -m pip install -r requirements.txt
python code/run_all.py
```

## Project structure

`code/` contains the model, controller, reference trajectories and simulation driver. `implementation/` contains hardware experiments and embedded source. The enclosure folders contain supporting CAD scripts.

## Configuration

Adjust vehicle and controller parameters in `code/params.py`. The simulation writes figures and a result summary under `paper/`. Hardware scripts in `implementation/` require the matching board, motor interfaces and local device settings.
