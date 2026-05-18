from omni.isaac.kit import SimulationApp

# Pornim aplicatia Isaac Sim
simulation_app = SimulationApp({"headless": False})

from omni.isaac.core import World
from omni.isaac.core.utils.stage import add_reference_to_stage
from omni.isaac.core.utils.nucleus import get_assets_root_path
from omni.isaac.dynamic_control import _dynamic_control
import time

# Initializam lumea
world = World()

# Adaugam planul de sol
world.scene.add_default_ground_plane()

# Adaugam TurtleBot3
assets_root_path = get_assets_root_path()
turtlebot_usd_path = assets_root_path + "/Isaac/Robots/Turtlebot/turtlebot3_burger.usd"
add_reference_to_stage(turtlebot_usd_path, "/World/TurtleBot")

# Initializare fizica
world.reset()
world.step(render=True)
time.sleep(1)

# Conectam la Dynamic Control
dc = _dynamic_control.acquire_dynamic_control_interface()
art = dc.get_articulation("/World/TurtleBot")
dc.wake_up_articulation(art)

# Cautam articulațiile rotilor
left_wheel = right_wheel = None
for _ in range(50):
    left_wheel = dc.find_articulation_dof(art, "wheel_left_joint")
    right_wheel = dc.find_articulation_dof(art, "wheel_right_joint")
    if left_wheel and right_wheel:
        break
    world.step(render=True)
    time.sleep(0.1)

if not left_wheel or not right_wheel:
    print("❌ Nu am gasit articulațiile rotilor.")
    simulation_app.close()
    exit()

# Cautam corpul bazei pentru pozitie
base = None
body_count = dc.get_articulation_body_count(art)
for i in range(body_count):
    body = dc.get_articulation_body(art, i)
    name = dc.get_rigid_body_name(body)
    if "base" in name:
        base = body
        break

if not base:
    print("❌ Nu am gasit corpul bazei TurtleBot.")
    simulation_app.close()
    exit()

# Setam efort maxim permis pentru roti (important sa poata impinge)
dc.set_dof_effort_limit(left_wheel, 20.0)
dc.set_dof_effort_limit(right_wheel, 20.0)

# Calculam viteza necesara pentru 1m in 10 secunde
velocity_target = 0.1  # m/s aproximativ

# Aplicam comanda de viteza pe roti (egal stanga/dreapta => mers drept)
dc.set_dof_velocity_target(left_wheel, velocity_target)
dc.set_dof_velocity_target(right_wheel, velocity_target)

print("🚀 Robotul incepe sa se deplaseze spre X=1...")

# Simulam 10 secunde
for step in range(20):  # 0.5s x 20 = 10s
    world.step(render=True)
    time.sleep(0.5)
    pose = dc.get_rigid_body_pose(base)
    print(f"[{step * 0.5:.1f}s] Pozitie: x={pose.p.x:.2f} m, y={pose.p.y:.2f} m, orientare Z: {pose.r.z:.2f}")

# Oprim robotul
print("🛑 Oprire robot.")
dc.set_dof_velocity_target(left_wheel, 0.0)
dc.set_dof_velocity_target(right_wheel, 0.0)

simulation_app.close()
