"""Deterministic safety / first-return checks, no ROS dependency."""
import math, pathlib, sys
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]))
from simulator import World, SCENES, STOP_DISTANCE, SLOW_DISTANCE, MAX_SCAN

w=World()
# Obstacle's near surface at x=5.25. Use actual geometry, not screen position.
w.set_pose(3.0,4.,0.); w.command(0.6,0)
assert abs(w.snapshot()['v']-.6)<1e-9
w.set_pose(4.15,4.,0.); w.command(.6,0)
s=w.snapshot(); print('Slow zone: distance',round(s['front'],3),'requested',s['request_v'],'applied',round(s['v'],3))
assert s['front_zone']=='slow' and 0<s['v']<.6
# Continuous command cannot drive through the stop zone.
for _ in range(500):
    w.command(.6,0); w.step(.025)
s=w.snapshot(); print('Continuous command: distance',round(s['front'],6),'speed',s['v'],'collisions',s['collision_count'])
assert abs(s['front']-STOP_DISTANCE)<1e-6 and s['v']==0 and s['collision_count']==0
x=s['x']
for _ in range(80): w.command(1.5,0); w.step(.025)
assert w.snapshot()['x']==x
# Retreat remains possible; disabling latches independent of commands.
w.command(-.3,0); w.step(.025); assert w.snapshot()['x']<x
w.enable(False); x=w.snapshot()['x']; w.command(.8,.5); w.step(.025); assert w.snapshot()['x']==x and w.snapshot()['w']==0
# Test a screenshot-like pose already inside stop zone.
w.enable(True); w.set_pose(4.62,4,0); w.command(.6,0); w.step(.1)
assert w.snapshot()['x']==4.62 and w.snapshot()['v']==0
# Reverse obstacle guard.
w.set_pose(4.62,4,math.pi); w.command(-.6,0); w.step(.1)
assert w.snapshot()['x']==4.62 and w.snapshot()['rear_zone']=='stop'
# Both yaw directions and mixed commands are blocked at either stop sector.
for heading, toward in [(0.,1.),(math.pi,-1.)]:
    for angular in (-2., 2.):
        w.set_pose(4.62,4,heading)
        for v in (0., toward*.6):
            for _ in range(20):
                w.command(v,angular); w.step(.025)
            s=w.snapshot()
            assert s['rotation_blocked'] and s['safety_state']=='stop'
            assert s['x']==4.62 and s['y']==4 and s['theta']==heading
            assert s['v']==s['w']==0.
        # Retreat is straight even when the command requests a turn.
        w.command(-toward*.3,angular); w.step(.025)
        s=w.snapshot(); assert s['x']<4.62 and s['theta']==heading and s['w']==0.
# Rotate freely in clear space, and recover after leaving stop zone.
w.set_pose(4.62,4,0.)
for _ in range(20): w.command(-.3,0.); w.step(.025)
assert not w.snapshot()['rotation_blocked']
w.command(0.,.5); w.step(.025); assert w.snapshot()['theta']>0.
w.reset('clear'); w.command(0.,-.5); w.step(.025); assert w.snapshot()['theta']<0.
# Both ends blocked: translation and yaw both zero.
SCENES['sandwich']=[(5.,4.,.3),(3.,4.,.3)]
try:
    w.reset('sandwich'); w.set_pose(4.,4.,0.)
    # move obstacles closer to give center-to-surface distance 0.6 m
    SCENES['sandwich']=[(4.9,4.,.3),(3.1,4.,.3)]
    for v in (-.6,0.,.6):
        w.command(v,1.); w.step(.1); s=w.snapshot()
        assert s['v']==s['w']==0. and s['x']==4. and s['theta']==0.
finally: del SCENES['sandwich']
print('PASS: forward/rear yaw lock, curved-command lock, straight escape, rotation recovery, double stop')
# Collinear opaque obstacles: nearer circle must hide farther circle and wall.
SCENES['occlusion_test']=[(4.,4.,.5),(6.,4.,.5)]
try:
    w.reset('occlusion_test'); w.set_pose(2.,4.,0.)
    s=w.snapshot(); assert s['scan_valid'][36] and s['scan_kind'][36]=='obstacle'
    assert abs(s['scan'][36]-1.5)<1e-9
    # Every ray endpoint must be the first intersection; no points inside circles.
    for i,(d,k) in enumerate(zip(s['scan'],s['scan_kind'])):
        a=s['angle_min']+i*s['angle_increment']; dx,dy=math.cos(a),math.sin(a)
        hits=[]
        for ox,oy,r in SCENES['occlusion_test']:
            b=(ox-s['x'])*dx+(oy-s['y'])*dy
            disc=b*b-((ox-s['x'])**2+(oy-s['y'])**2-r*r)
            if disc>=0 and b-math.sqrt(disc)>=0: hits.append(b-math.sqrt(disc))
        if hits and min(hits)<d+1e-8: assert abs(min(hits)-d)<1e-7
        if k=='none': assert d==MAX_SCAN and not s['scan_valid'][i]
        if k=='obstacle':
            ex,ey=s['x']+d*dx,s['y']+d*dy
            assert any(abs(math.hypot(ex-ox,ey-oy)-r)<1e-7 for ox,oy,r in SCENES['occlusion_test'])
    # Turn to face same obstacles from a different heading, 0° is body forward.
    w.set_pose(2,4,math.pi/2); s=w.snapshot(); assert abs(s['scan'][18]-1.5)<1e-9
    print('Occlusion: nearest range 1.5 m; rear object and wall blocked along same ray')
finally: del SCENES['occlusion_test']
w.reset('clear'); w.set_pose(2,4,0); s=w.snapshot(); assert not s['scan_valid'][36] and s['scan'][36]==6
w.set_pose(6,4,0); s=w.snapshot(); assert s['scan_valid'][36] and s['scan_kind'][36]=='wall' and s['scan'][36]==6
print('PASS: slow zone, latched stop, reverse protection, nearest hit, no-return and exact-range hit')
