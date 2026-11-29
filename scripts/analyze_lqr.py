#!/usr/bin/env python3
"""Model-only LQR comparison. Reads the repository model; does not change tuning.
Run: python3 scripts/analyze_lqr.py
Assumes a 20 ms loop, independent robot axes, correct feedforward and no saturation
for response metrics. This is not a robot or complete follower simulation.
"""
from pathlib import Path
import cmath
import json
import math
import re

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
CONSTANTS = (BASE / 'core/Util/utils/Constants.java').read_text()
TUNER = (BASE / 'OpModes/SpeediTuningAndTesting/Tuning/LQRGainCalculator.java').read_text()

def value(name, source=CONSTANTS):
    return float(re.search(r'\b' + re.escape(name) + r'\s*=\s*([-+\d.eE]+)', source)[1])

def solve(kv, ka, qp, qv, effort, dt):
    decay = math.exp(-dt * kv / ka)
    a12 = (1 - decay) * ka / kv
    b1, b2 = (dt - a12) / kv, (1 - decay) / kv
    p11, p12, p22 = qp, 0., qv
    for _ in range(10000):
        pb1, pb2 = p11*b1 + p12*b2, p12*b1 + p22*b2
        s = effort + b1*pb1 + b2*pb2
        k1, k2 = pb1/s, (pb1*a12 + pb2*decay)/s
        n11 = qp + p11 - pb1*k1
        n12 = p11*a12 + p12*decay - pb1*k2
        n22 = qv + a12*a12*p11 + 2*a12*decay*p12 + decay*decay*p22 - (a12*pb1 + decay*pb2)*k2
        diff = abs(n11-p11) + abs(n12-p12) + abs(n22-p22)
        p11, p12, p22 = n11, n12, n22
        if diff < 1e-12: break
    pb1, pb2 = p11*b1+p12*b2, p12*b1+p22*b2
    s = effort+b1*pb1+b2*pb2
    return pb1/s, (pb1*a12+pb2*decay)/s, (a12, decay, b1, b2)

def row(axis, effort):
    model = {'Along':'forward','Cross':'strafe','Heading':'heading'}[axis]
    kv, ka = value(model+'KV'), value(model+'KA')
    dt = value('loopTimeSeconds', TUNER)
    kp, kd, (a12, decay, b1, b2) = solve(kv, ka, value('qPosition'+axis,TUNER), value('qVelocity'+axis,TUNER), effort, dt)
    a,b,c,d = 1-b1*kp, a12-b1*kd, -b2*kp, decay-b2*kd
    discriminant = cmath.sqrt((a+d)**2-4*(a*d-b*c))
    poles = [(a+d+discriminant)/2, (a+d-discriminant)/2]
    continuous_poles = [cmath.log(p)/dt for p in poles]
    damping = [-p.real/abs(p) for p in continuous_poles]
    # Initial position error 5cm (5deg for heading), zero error velocity.
    initial = math.radians(5) if axis == 'Heading' else 5
    e, edot = initial, 0
    errors=[]
    for i in range(int(10/dt)):
        errors.append(abs(e))
        e,edot = a*e+b*edot,c*e+d*edot
    threshold = initial*.2
    last_outside = max((i for i,e in enumerate(errors) if e>threshold), default=-1)
    return {'axis':axis,'R':effort,'Kposition':kp,'Kvelocity':kd,
            'power_at_3cm_or_deg':kp*(math.radians(3) if axis=='Heading' else 3),
            'power_at_5cm_or_deg':kp*initial,
            'power_at_5cm_plus_10cm_s_outward':None if axis=='Heading' else kp*5+kd*10,
            'time_5_to_1_s':(last_outside+1)*dt,
            'closed_loop_pole_magnitudes':[abs(p) for p in poles],
            'equivalent_damping_ratios':damping,
            'steady_error_0.1_missing_power_without_integral':.1/kp}

if __name__ == '__main__':
    rows = [row(axis,effort) for axis,efforts in [('Along',[3000,1500]),('Cross',[1500,1000,700,500]),('Heading',[5])] for effort in efforts]
    for axis in ['Along','Cross','Heading']:
        current = row(axis,value('rEffort'+axis,TUNER))
        prefix=axis.lower()
        assert abs(current['Kposition']-value(prefix+'KPosition'))<1e-10, 'Calculator gain mismatch'
        assert abs(current['Kvelocity']-value(prefix+'KVelocity'))<1e-10, 'Calculator gain mismatch'
    print(json.dumps({'assumptions':__doc__,'comparisons':rows,
        'current_cross_error_speed_targets': {str(e):1-(1-value('minPathSpeedScale'))*min(1,max(0,(e-value('crossTrackSlowdownStart'))/(value('crossTrackSlowdownEnd')-value('crossTrackSlowdownStart')))) for e in [1,2,3,4,5]},
        'proposed_cross_error_speed_targets': {str(e):1-.9*min(1,max(0,(e-3)/2)) for e in [1,2,3,4,5]},
        'bryson_equivalent_R_for_4cm_and_0.125_power':4**2/.125**2},indent=2))
