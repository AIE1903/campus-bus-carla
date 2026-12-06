import sys, time, json, os
sys.path.insert(0, r'C:\carla\PythonAPI\carla')
import carla

c = carla.Client('127.0.0.1', 2000); c.set_timeout(90)
w = None
for _ in range(6):
    try:
        w = c.get_world(); break
    except RuntimeError:
        time.sleep(10)
if w is None:
    raise SystemExit('world not ready')
for _ in range(6):
    try:
        w.get_map(); break
    except RuntimeError:
        time.sleep(10)

poses = json.load(open(r'C:\carla\traj.json'))
step = 30
sel = poses[::step]
print('FRAMES_TO_RENDER', len(sel), flush=True)

s = w.get_settings()
s.synchronous_mode = True
s.fixed_delta_seconds = 0.05
w.apply_settings(s)

lib = w.get_blueprint_library()
bp = lib.filter('vehicle.aie1903.campusbus')[0]
x, y, z, yaw = sel[0]
v = w.spawn_actor(bp, carla.Transform(carla.Location(x=x, y=y, z=z + 1.0), carla.Rotation(yaw=yaw)))
time.sleep(1.0)
try:
    v.set_simulate_physics(False)
except Exception as e:
    print('PHYS_OFF_FAIL', e, flush=True)

cam_bp = lib.find('sensor.camera.rgb')
cam_bp.set_attribute('image_size_x', '960')
cam_bp.set_attribute('image_size_y', '540')
cam_bp.set_attribute('fov', '65')
cam = w.spawn_actor(cam_bp, carla.Transform(carla.Location(x=-20.0, y=0.0, z=8.0), carla.Rotation(pitch=-13, yaw=0)), attach_to=v)

os.makedirs(r'C:\carla\vframes', exist_ok=True)
state = {'save': False, 'n': 0}

def on_image(img):
    if state['save']:
        img.save_to_disk(r'C:\carla\vframes\v_%05d.png' % state['n'])
        state['n'] += 1

cam.listen(on_image)

for i, (px, py, pz, pyaw) in enumerate(sel):
    v.set_transform(carla.Transform(carla.Location(x=px, y=py, z=pz + 0.6), carla.Rotation(yaw=pyaw)))
    state['save'] = True
    w.tick()
    state['save'] = False
    w.tick()
    if i % 40 == 0:
        print('RENDERED', i, flush=True)

print('DONE_FRAMES', state['n'], flush=True)
cam.destroy()
v.destroy()
