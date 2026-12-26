"""Warehouse geometry, ray occlusion, editing and route simulation (no ROS)."""
import sys, pathlib, math
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]))
from simulator import World, rect_ray, rect_distance, valid_map
w=World(); w.reset('warehouse'); s=w.snapshot()
assert len(s['rectangles'])==6 and len(s['waypoints'])==4
assert (s['x'],s['y'],s['theta'])==(1.5,1.5,0.)
assert rect_ray(1,4,1,0,(3,3,1,2))==2
assert rect_ray(1,6,1,0,(3,3,1,2)) is None
assert rect_ray(4,6,0,-1,(3,3,1,2))==1
assert rect_distance(2.8,3.4,(3,3,1,2))<.28
# Rectangle occludes another rectangle, circle and wall on the same beam.
data={'obstacles':[[7,4,.5]],'rectangles':[[4,3,1,2],[6,3,1,2]],'start':[[2,4,0]],'waypoints':[]}
w.apply_map(data,w.map_revision); s=w.snapshot(); assert not s['enabled'] and s['scan_kind'][36]=='obstacle' and s['scan'][36]==2
assert w.collides(3.8,4) and not w.collides(3.6,4)
try: w.apply_map(data,w.map_revision-1); raise AssertionError('stale edit')
except ValueError: pass
bad=dict(data,start=[[4.5,4,0]])
try: w.apply_map(bad,w.map_revision); raise AssertionError('occupied start')
except ValueError: pass
w.enable(True)
for _ in range(500): w.command(.8,0); w.step(.025)
s=w.snapshot(); assert abs(s['front']-.65)<1e-6 and s['v']==0 and s['collision_count']==0
w.command(0,1); w.step(.1); assert w.theta==0
w.reset('clear'); w.reset('custom'); assert w.snapshot()['rectangles']==[(4.,3.,1.,2.),(6.,3.,1.,2.)]
# Run the teaching route with feedback control on the real core, accelerated simulated ticks.
w.reset('warehouse'); points=w.snapshot()['waypoints']; visited=[]
for target in points[1:]+points[:1]:
    for _ in range(3000):
        x,y=w.x,w.y; dx,dy=target[0]-x,target[1]-y; d=math.hypot(dx,dy)
        if d<=.035: break
        e=math.atan2(math.sin(math.atan2(dy,dx)-w.theta),math.cos(math.atan2(dy,dx)-w.theta))
        w.command(0 if abs(e)>.045 else min(1.,max(.12,d*1.3)),max(-1.5,min(1.5,2.8*e)))
        w.step(.025)
    else: raise AssertionError('route timeout at '+str(target))
    w.command(0,0); visited.append((w.x,w.y))
for _ in range(300):
    e=math.atan2(-math.sin(w.theta),math.cos(w.theta))
    if abs(e)<.025: break
    w.command(0,max(-1.5,min(1.5,2.8*e))); w.step(.025)
w.command(0,0); s=w.snapshot(); assert math.hypot(s['x']-1.5,s['y']-1.5)<.06 and s['collision_count']==0 and abs(s['theta'])<.03
print('PASS: rectangle first-return, mixed geometry collision, safety limits, map validation, revision, warehouse route',visited)
w.reset('indoor'); assert not w.collides(w.x,w.y) and len(w.snapshot()['rectangles'])==6
