#!/usr/bin/env python3
"""Local 2-D teaching simulator. Python standard library only."""
import argparse, json, math, threading, time, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs

W, H, R, MAX_SCAN = 12.0, 8.0, 0.28, 6.0
SLOW_DISTANCE, STOP_DISTANCE = 1.5, 0.65  # measured from lidar origin
SCAN_COUNT, ANGLE_MIN, ANGLE_STEP = 72, -math.pi, math.pi/36
SCENES = {'clear': [], 'obstacles': [(5.8,4.0,0.55),(8.6,5.5,0.7),(8.5,2.1,0.55)]}
# Rectangle coordinates: lower-left x/y, width, height, all in metres.
SCENES.update({'warehouse': [], 'indoor': [(10.2,5.6,.38)], 'custom': []})
RECT_SCENES = {
    'warehouse': [(x,y,1.25,.8) for x in (3.0,5.35,7.7) for y in (2.8,4.4)],
    'indoor': [(3.0,0,0.22,3.1),(3.0,4.7,.22,3.3),(6.0,2.2,.22,3.8),
               (8.7,0,.22,3.6),(8.7,5.1,.22,2.9),(6.22,5.8,2.48,.22)],
}
STARTS = {'warehouse': (1.5,1.5,0.), 'indoor': (1.5,4.,0.)}
WAYPOINTS = {'warehouse': [(1.5,1.5),(10.5,1.5),(10.5,6.5),(1.5,6.5)]}

def rect_distance(x,y,rect):
    a,b,w,h=rect
    return math.hypot(max(a-x,0.,x-a-w),max(b-y,0.,y-b-h))

def rect_ray(x,y,dx,dy,rect):
    # Slab intersection: first intersection of a ray with an axis-aligned rectangle.
    a,b,w,h=rect; lo,hi=-math.inf,math.inf
    for pos,d,mn,mx in ((x,dx,a,a+w),(y,dy,b,b+h)):
        if abs(d)<1e-12:
            if not mn<=pos<=mx: return None
            continue
        t1,t2=sorted(((mn-pos)/d,(mx-pos)/d)); lo=max(lo,t1); hi=min(hi,t2)
        if lo>hi: return None
    return max(0.,lo) if hi>=0. else None

def valid_map(data):
    if not isinstance(data,dict): raise ValueError('map object required')
    def rows(key,n,limit):
        arr=data.get(key,[])
        if not isinstance(arr,list) or len(arr)>limit: raise ValueError('invalid '+key)
        out=[]
        for row in arr:
            if not isinstance(row,(tuple,list)) or len(row)!=n: raise ValueError('invalid '+key+' row')
            row=tuple(float(v) for v in row)
            if not all(map(math.isfinite,row)): raise ValueError('nonfinite geometry')
            out.append(row)
        return out
    circles=rows('obstacles',3,80); rects=rows('rectangles',4,80); points=rows('waypoints',2,40)
    if len(circles)+len(rects)>80: raise ValueError('最多 80 个障碍物')
    for x,y,r in circles:
        if not (.1<=r<=3 and r<=x<=W-r and r<=y<=H-r): raise ValueError('圆形障碍物越界或尺寸无效')
    for x,y,w,h in rects:
        if not (.1<=w<=W and .1<=h<=H and 0<=x<=W-w+1e-9 and 0<=y<=H-h+1e-9): raise ValueError('矩形越界或尺寸无效')
    start=rows('start',3,1)
    if len(start)!=1: raise ValueError('缺少初始位姿')
    x,y,t=start[0]; start=(x,y,math.atan2(math.sin(t),math.cos(t)))
    def free(x,y):
        return R<=x<=W-R and R<=y<=H-R and all(math.hypot(x-a,y-b)>=R+r for a,b,r in circles) and all(rect_distance(x,y,r)>=R for r in rects)
    if not free(x,y): raise ValueError('初始位姿与障碍物重叠或越界')
    if not all(free(x,y) for x,y in points): raise ValueError('巡检点与障碍物重叠或越界')
    return dict(obstacles=circles,rectangles=rects,waypoints=points,start=[start])

class World:
    def __init__(self):
        self.lock=threading.RLock(); self.started=time.monotonic(); self.custom={'obstacles':[], 'rectangles':[], 'waypoints':[], 'start':[(1.5,4.,0.)]}; self.map_revision=0; self.reset('obstacles')
    def reset(self, scene):
        with self.lock:
            self.enabled=True; self.collision_count=0; self.scene=scene; self.map_revision+=1; self.x,self.y,self.theta=self.map_data()['start'][0]; self.v=0.; self.w=0.; self.request_v=0.; self.request_w=0.; self.last=0.; self.hit=False; self.trail=[(self.x,self.y)]
    def map_data(self):
        if self.scene=='custom': return self.custom
        return dict(obstacles=SCENES[self.scene],rectangles=RECT_SCENES.get(self.scene,[]),
                    waypoints=WAYPOINTS.get(self.scene,[]),start=[STARTS.get(self.scene,(1.5,4.,0.))])
    def apply_map(self,data,revision):
        with self.lock:
            if revision!=self.map_revision: raise ValueError('地图已变化，请重新操作')
            new=valid_map(data)
            self.custom=new; self.reset('custom'); self.enable(False)
    def command(self,v,w):
        if not math.isfinite(v) or not math.isfinite(w): raise ValueError('finite velocity required')
        with self.lock:
            self.request_v=max(-1.5,min(1.5,v)) if self.enabled else 0.
            self.request_w=max(-2.,min(2.,w)) if self.enabled else 0.
            self.last=time.monotonic()
            self.apply_limits()
    def set_pose(self,x,y,theta):
        with self.lock:
            if not all(map(math.isfinite,(x,y,theta))) or self.collides(x,y):
                raise ValueError('invalid or occupied pose')
            self.x,self.y,self.theta=x,y,math.atan2(math.sin(theta),math.cos(theta))
            self.v=self.w=self.request_v=self.request_w=0.; self.last=0.; self.hit=False; self.trail=[(x,y)]
    def enable(self,enabled):
        with self.lock:
            self.enabled=enabled; self.v=self.w=self.request_v=self.request_w=0.; self.last=0.
    def clear_path(self):
        with self.lock: self.trail=[(self.x,self.y)]
    def collides(self,x,y):
        return not (R<=x<=W-R and R<=y<=H-R) or any(math.hypot(x-a,y-b)<R+r for a,b,r in self.map_data()['obstacles']) or any(rect_distance(x,y,rect)<R for rect in self.map_data()['rectangles'])
    def ray_hit(self,angle):
        """Nearest opaque surface only. A max-range miss is not a return."""
        dx,dy=math.cos(angle),math.sin(angle)
        best,kind=MAX_SCAN,'none'
        def consider(t,k):
            nonlocal best,kind
            if 0 <= t <= MAX_SCAN and (t < best or kind == 'none'):
                best,kind=t,k
        if abs(dx)>1e-10: consider(((W if dx>0 else 0)-self.x)/dx,'wall')
        if abs(dy)>1e-10: consider(((H if dy>0 else 0)-self.y)/dy,'wall')
        for a,b,r in self.map_data()['obstacles']:
            ux,uy=a-self.x,b-self.y
            proj=ux*dx+uy*dy
            disc=r*r-(ux*ux+uy*uy-proj*proj)
            if disc>=-1e-10:
                root=math.sqrt(max(0.,disc))
                for t in (proj-root,proj+root):
                    if t>=0:
                        consider(t,'obstacle'); break
        for rect in self.map_data()['rectangles']:
            t=rect_ray(self.x,self.y,dx,dy,rect)
            if t is not None: consider(t,'obstacle')
        return best,kind
    def ray(self,angle): return self.ray_hit(angle)[0]
    def scan_hits(self):
        return [self.ray_hit(self.theta+ANGLE_MIN+i*ANGLE_STEP) for i in range(SCAN_COUNT)]
    def scan(self): return [d for d,k in self.scan_hits()]
    def directional_distance(self,reverse=False):
        # +/-30 degrees, same angular grid as the published scan.
        center=self.theta+(math.pi if reverse else 0.)
        return min(self.ray(center+i*ANGLE_STEP) for i in range(-6,7))
    @staticmethod
    def zone(distance):
        if distance<=STOP_DISTANCE+1e-8: return 'stop'
        if distance<SLOW_DISTANCE: return 'slow'
        return 'clear'
    def rotation_blocked(self):
        # A stop sector at either end locks yaw, even on a circular model.
        return any(self.zone(self.directional_distance(reverse)) == 'stop'
                   for reverse in (False, True))
    def apply_limits(self,dt=None):
        if not self.enabled or time.monotonic()-self.last>0.65:
            self.request_v=self.request_w=0.
        self.v,self.w=self.request_v,self.request_w
        if self.w and self.rotation_blocked():
            self.w=0.
        if self.v:
            distance=self.directional_distance(self.v<0)
            if self.zone(distance)=='stop': self.v=0.
            elif distance<SLOW_DISTANCE:
                factor=(distance-STOP_DISTANCE)/(SLOW_DISTANCE-STOP_DISTANCE)
                # A small minimum creep speed avoids asymptotic never-stopping.
                limit=min(abs(self.v),max(min(0.12,abs(self.v)),abs(self.v)*factor))
                if dt: limit=min(limit,max(0.,distance-STOP_DISTANCE)/dt)
                self.v=math.copysign(limit,self.v)
    def step(self,dt):
        with self.lock:
            self.apply_limits(dt)
            # Small substeps prevent tunneling and handle turning arcs.
            n=max(1,math.ceil(abs(self.v)*dt/0.02),math.ceil(abs(self.w)*dt/math.radians(1))); h=dt/n
            was_hit=self.hit; self.hit=False
            for _ in range(n):
                self.apply_limits(h)
                ang=self.theta+self.w*h/2
                x=self.x+self.v*math.cos(ang)*h; y=self.y+self.v*math.sin(ang)*h
                if self.v and self.collides(x,y):
                    self.hit=True
                    if not was_hit: self.collision_count+=1
                    self.v=0.; self.request_v=0.
                else: self.x,self.y=x,y
                self.theta=math.atan2(math.sin(self.theta+self.w*h),math.cos(self.theta+self.w*h))
            self.apply_limits()
            if math.hypot(self.x-self.trail[-1][0],self.y-self.trail[-1][1])>0.06:
                self.trail.append((self.x,self.y)); self.trail=self.trail[-1800:]
    def snapshot(self):
        with self.lock:
            returns=self.scan_hits(); scan=[d for d,k in returns]; kinds=[k for d,k in returns]
            front=min(scan[30:43]); rear=min(scan[:7]+scan[-6:]); forward_zone=self.zone(front); rear_zone=self.zone(rear)
            return dict(x=self.x,y=self.y,theta=self.theta,v=self.v,w=self.w,front=front,rear=rear,
                        scan=scan,scan_valid=[k!='none' for k in kinds],scan_kind=kinds,
                        angle_min=ANGLE_MIN,angle_increment=ANGLE_STEP,range_max=MAX_SCAN,
                        slow_distance=SLOW_DISTANCE,stop_distance=STOP_DISTANCE,front_zone=forward_zone,rear_zone=rear_zone,
                        rotation_blocked='stop' in (forward_zone,rear_zone),
                        safety_state='stop' if 'stop' in (forward_zone,rear_zone) else (rear_zone if self.request_v<0 else forward_zone),
                        request_v=self.request_v,request_w=self.request_w,
                        obstacles=self.map_data()['obstacles'],rectangles=self.map_data()['rectangles'],waypoints=self.map_data()['waypoints'],map_start=self.map_data()['start'],map_revision=self.map_revision,scene=self.scene,trail=self.trail[:],hit=self.hit,enabled=self.enabled,
                        collision_count=self.collision_count,elapsed=time.monotonic()-self.started)
world=World()

def loop():
    last=time.monotonic()
    while True:
        time.sleep(.025); now=time.monotonic(); world.step(min(now-last,.05)); last=now

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args): pass
    def reply(self,data,kind='text/plain; charset=utf-8',status=200):
        body=data.encode('utf-8') if isinstance(data,str) else data
        self.send_response(status); self.send_header('Content-Type',kind); self.send_header('Content-Length',str(len(body))); self.send_header('Cache-Control','no-store'); self.end_headers(); self.wfile.write(body)
    def do_GET(self):
        path=urlsplit(self.path).path
        if path=='/': return self.reply(Path(__file__).with_name('index.html').read_bytes(),'text/html; charset=utf-8')
        if path not in ('/api/state','/api/pose','/api/front','/api/scan'): return self.reply('not found',status=404)
        s=world.snapshot()
        if path=='/api/state': return self.reply(json.dumps(s,separators=(',',':')),'application/json')
        if path=='/api/pose': return self.reply(f'{s["x"]:.6f} {s["y"]:.6f} {s["theta"]:.6f}\n')
        if path=='/api/front': return self.reply(f'{s["front"]:.6f}\n')
        return self.reply(' '.join(f'{r:.6f}' for r in s['scan'])+'\n')
    def do_POST(self):
        origin=self.headers.get('Origin')
        if origin and origin not in (f'http://127.0.0.1:{self.server.server_port}',f'http://localhost:{self.server.server_port}'):
            return self.reply('forbidden origin',status=403)
        url=urlsplit(self.path); q=parse_qs(url.query)
        try:
            if url.path=='/api/velocity': world.command(float(q['v'][0]),float(q['w'][0]))
            elif url.path=='/api/reset':
                scene=q.get('scene',['obstacles'])[0]
                if scene not in SCENES: raise ValueError('invalid scene')
                world.reset(scene)
            elif url.path=='/api/stop': world.command(0,0)
            elif url.path=='/api/set_pose': world.set_pose(float(q['x'][0]),float(q['y'][0]),float(q['theta'][0]))
            elif url.path=='/api/enable':
                value=q['enabled'][0]
                if value not in ('0','1'): raise ValueError('invalid enabled')
                world.enable(value=='1')
            elif url.path=='/api/clear_path': world.clear_path()
            elif url.path=='/api/map':
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=65536: raise ValueError('invalid map length')
                payload=json.loads(self.rfile.read(n))
                if not isinstance(payload,dict): raise ValueError('invalid map')
                world.apply_map(payload['map'],payload['revision'])
            else: return self.reply('not found',status=404)
        except (KeyError,ValueError,IndexError,TypeError,OverflowError) as e: return self.reply(str(e)[:200] or 'invalid parameters',status=400)
        self.reply('OK\n')

if __name__=='__main__':
    p=argparse.ArgumentParser(description='MiniRobot standalone local simulator'); p.add_argument('--port',type=int,default=8765); p.add_argument('--no-browser',action='store_true'); p.add_argument('--map',type=Path,help='load a local map JSON at startup'); a=p.parse_args()
    if a.map:
        try:
            if a.map.stat().st_size>65536: raise ValueError('地图文件过大')
            data=json.loads(a.map.read_text(encoding='utf-8'))
            if not isinstance(data,dict) or data.get('version')!=1 or data.get('width')!=W or data.get('height')!=H: raise ValueError('不支持的地图格式或尺寸')
            world.apply_map(data,world.map_revision)
        except (OSError,ValueError,TypeError,OverflowError) as e: p.error(str(e))
    server=ThreadingHTTPServer(('127.0.0.1',a.port),Handler); threading.Thread(target=loop,daemon=True).start()
    url=f'http://127.0.0.1:{a.port}'; print('MiniRobot Sim:',url,flush=True)
    if not a.no_browser: threading.Timer(.3,lambda:webbrowser.open(url)).start()
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()
