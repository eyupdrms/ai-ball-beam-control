"""Offline Sugeno candidate for 1458/1470/1482 us, 7 us backlash.""" 
import json
from pathlib import Path
from control import membership, clip

params = json.loads(Path(__file__).with_name('metrics.json').read_text())['parameters']
rules = ((0,-1,-2),(1,0,-1),(2,1,0))

def effort(error, velocity, positive_span=16, negative_span=8):
    e = membership(error/params['error_mm'])
    v = membership(velocity/params['velocity_mm_s'])
    value = sum(e[i]*v[j]*rules[i][j] for i in range(3) for j in range(3))/2
    value = clip(value*params['gain'], -1, 1)
    return value*(positive_span if value>=0 else negative_span)
