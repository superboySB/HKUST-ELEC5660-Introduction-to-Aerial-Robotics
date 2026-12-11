"""Recreate the simulator logs used in lectures 4 and 5, without launching the GUI.

Run once per phase with Python 3.10+ and NumPy:
    python learning/replay_planning.py 2
    python learning/replay_planning.py 3
"""
import argparse
from pathlib import Path
import sys
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("phase", type=int, choices=[2,3])
phase = parser.parse_args().phase
directory = Path(__file__).resolve().parent
sys.path.insert(0,str(directory.parent/"assignments"/f"proj1phase{phase}"))
from sim.simulator import run_simulation
from sim.trajectories import build_generator, trajectory_fn_from_generator

logs = {}
cases = ["smooth","jerk","snap"] if phase == 2 else ["Map 1","Map 2","Map 3"]
for name in cases:
    if phase == 2:
        generator = build_generator("Path 1",name)
        obstacles = np.empty((0,3))
    else:
        from sim.trajectories import build_map, build_generator_from_map
        grid = build_map(name,np.random.default_rng(5660))
        generator = build_generator_from_map(grid,"smooth")
        obstacles = grid[1:-1]-.5
    result = run_simulation(trajectory_fn_from_generator(generator),t_final=25,t_step=.005,
                            control_step=.01,fnoise=0,seed=5660)
    actual, reference = result.states[:,:3], result.desired[:,:3]
    def occupied_samples(points):
        return np.any(np.all(abs(points[:,None,:]-obstacles[None,:,:]) < .5,axis=2),axis=1).sum()
    values = dict(wp=generator.waypoints,obs=obstacles,t=result.times[::25].round(3),
                  p=actual[::25].round(5),ref=reference[::25].round(5),
                  rmse=result.rmse_pos,vel_rmse=result.rmse_vel,yaw_rmse=result.rmse_yaw_deg,
                  smoothness=result.smoothness,ref_hits=occupied_samples(reference),
                  actual_hits=occupied_samples(actual),end_error=np.linalg.norm(actual[-1]-generator.waypoints[-1]))
    for label, samples in {"v":result.desired[:,3:6],"a":result.desired[:,6:9],
                           "j":np.gradient(result.desired[:,6:9],result.times,axis=0)}.items():
        values["peak_"+label] = np.linalg.norm(samples,axis=1).max()
    logs.update({name+"_"+k:v for k,v in values.items()})
    print(name,"position RMSE",result.rmse_pos)
np.savez_compressed(directory/f"lecture-{phase+2:02d}"/f"project1-phase{phase}.npz",**logs)
