"""Candidate F: reproducible offline inference and stance-to-step transitions.
No ROS/DDS transport, robot-specific control commands, or actuator access.
"""
import numpy as np
import json,math
from pathlib import Path
from evolution import Balance
from motion_adapter import read_coefficients,choose
from rig import infer
DEFAULTS=(.10052716588,.29691436413,.25983255029,.61408810761,.46654034329,1.1427413649,1.9097319011,.00198718944)
STOP_FRAMES={'y':11,'yn':28,'r':11,'rn':11}
class Candidate(Balance):
    def __init__(self,net,params=None):
        weights=params if params is not None else read_coefficients('trialD.json')
        super().__init__(net,weights,{'y':DEFAULTS},brake=11)
    def command(self,x):
        action=super().command(x)
        # Limit the lateral input to the measured low-effort stroke
        # range. Larger side requests can saturate in this mode.
        if self.which in ('y','yn'):
            action[7]=float(np.clip(action[7],-.057,.057))
        return action
    def __call__(self,x):
        if self.which in self.p:self.brake=STOP_FRAMES[self.which]
        return super().__call__(x)
def bundle(output):
    weights=read_coefficients('trialD.json')
    obj={'version':1,'dt':.02,'source':'offline, SDK factory network remains an external dependency',
         'brake_frames':STOP_FRAMES,'y_feedback':DEFAULTS,
         'coefficients':{k:v.tolist()for k,v in weights.items()}}
    Path(output).write_text(json.dumps(obj,indent=2)+'\n',encoding='utf8')
if __name__=='__main__':bundle('offline-coefficients.json')
