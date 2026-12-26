import pathlib, subprocess, sys, time, socket, tempfile, math
from urllib.request import urlopen, Request
from urllib.error import HTTPError
import json
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/'sdk/python'))
from minirobot_sdk import Robot as PythonRobot

root = pathlib.Path(__file__).resolve().parents[1]

def request(port, path, method='GET', body=None):
    data = None if body is None else json.dumps(body).encode()
    req = Request(f'http://127.0.0.1:{port}{path}', data=data, method=method,
                  headers={'Content-Type':'application/json'} if data else {})
    with urlopen(req, timeout=2) as response:
        return response.read().decode()

with socket.socket() as sock:
    sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
proc = subprocess.Popen([sys.executable, str(root/'simulator.py'), '--port', str(port), '--no-browser'],
                        cwd=root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
try:
    for _ in range(50):
        try:
            state = json.loads(request(port, '/api/state'))
            break
        except OSError:
            time.sleep(.1)
    else:
        raise RuntimeError('simulator startup failed')

    assert len(state['scan']) == 72 and abs(state['front'] - 3.75) < .02
    py_robot = PythonRobot(port)
    assert len(py_robot.get_pose()) == 3 and len(py_robot.get_scan()) == 72
    assert len(py_robot.get_state()['trail']) == 1
    request(port, '/api/reset?scene=clear', 'POST')
    x0 = json.loads(request(port, '/api/state'))['x']
    for _ in range(10):
        request(port, '/api/velocity?v=0.5&w=0', 'POST'); time.sleep(.1)
    request(port, '/api/stop', 'POST')
    state = json.loads(request(port, '/api/state'))
    assert .40 < state['x'] - x0 < .65 and state['v'] == 0

    request(port, '/api/enable?enabled=0', 'POST')
    request(port, '/api/velocity?v=0.5&w=0', 'POST'); time.sleep(.2)
    assert json.loads(request(port, '/api/state'))['v'] == 0
    request(port, '/api/enable?enabled=1', 'POST')
    request(port, '/api/velocity?v=0.5&w=0', 'POST'); time.sleep(.8)
    assert json.loads(request(port, '/api/state'))['v'] == 0

    request(port, '/api/set_pose?x=2&y=3&theta=1.0', 'POST')
    state = json.loads(request(port, '/api/state'))
    assert (state['x'], state['y'], state['theta']) == (2,3,1.0)
    try:
        request(port, '/api/set_pose?x=-1&y=3&theta=0', 'POST')
        raise AssertionError('invalid pose accepted')
    except HTTPError as exc:
        assert exc.code == 400
    request(port, '/api/clear_path', 'POST')
    assert len(json.loads(request(port, '/api/state'))['trail']) == 1
    request(port, '/api/reset?scene=obstacles', 'POST')

    src = (root/'examples/cpp/drive.cpp').read_text()
    src = src.replace('Robot robot;', f'Robot robot({port});')
    with tempfile.TemporaryDirectory() as directory:
        source = pathlib.Path(directory)/'test.cpp'
        binary = pathlib.Path(directory)/'test'
        source.write_text(src)
        subprocess.run(['g++','-std=c++17','-pthread','-I',str(root/'sdk/include'),str(source),'-o',str(binary)],check=True)
        subprocess.run([str(binary)],check=True,timeout=30,capture_output=True,text=True)

    state = json.loads(request(port, '/api/state'))
    assert .5 < state['front'] < .81 and state['v'] == 0 and not state['hit']

    # Verify C++ pose and full-scan getters from the independent header-only SDK.
    probe = '#include \"robot_control/robot.hpp\"\nint main(){Robot r('+str(port)+'); auto p=r.get_pose(); auto scan=r.get_scan(); return (scan.size()==72 && p.x>0)?0:2;}\n'
    with tempfile.TemporaryDirectory() as directory:
        source=pathlib.Path(directory)/'probe.cpp'; binary=pathlib.Path(directory)/'probe'
        source.write_text(probe)
        subprocess.run(['g++','-std=c++17','-pthread','-I',str(root/'sdk/include'),str(source),'-o',str(binary)],check=True)
        subprocess.run([str(binary)],check=True,timeout=10)

    print('PASS: standalone HTTP API, Python SDK, C++ SDK pose/scan/motion, velocity watchdog, enable lock and pose validation')
finally:
    proc.terminate(); proc.wait(timeout=5)
