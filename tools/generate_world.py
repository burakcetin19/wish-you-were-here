#!/usr/bin/env python3
"""Deniz dünyasını üretir: dalgalı deniz tabanı mesh'i, kayalar, şamandıralar. Yalnız numpy ister."""
import math
import os
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
rng = np.random.default_rng(7)
DEPTH = 12.0  # katlı kanatla dalıştan toparlanmak 5-6 m ister


def seabed(path, size=500, n=110):
    g = np.linspace(-size / 2, size / 2, n)
    X, Y = np.meshgrid(g, g, indexing="ij")
    Z = np.zeros_like(X)
    for lam, amp in ((90, 0.5), (37, 0.25), (17, 0.12)):
        for _ in range(3):
            a, p = rng.uniform(0, 2 * math.pi, 2)
            Z += amp / 3 * np.sin(2 * math.pi / lam * (X * math.cos(a) + Y * math.sin(a)) + p)
    Z -= Z.max()  # en yüksek nokta -DEPTH: fizikteki taban hiçbir yerde görselin altında kalmaz
    dx = g[1] - g[0]
    gx, gy = np.gradient(Z, dx)
    N = np.dstack([-gx, -gy, np.ones_like(Z)])
    N /= np.linalg.norm(N, axis=2, keepdims=True)
    os.makedirs(path, exist_ok=True)
    with open(f"{path}/taban.obj", "w") as f:
        f.write("o taban\n")
        for a in np.dstack([X, Y, Z]).reshape(-1, 3):
            f.write("v %.3f %.3f %.3f\n" % tuple(a))
        for a in N.reshape(-1, 3):
            f.write("vn %.3f %.3f %.3f\n" % tuple(a))
        for i in range(n - 1):
            for j in range(n - 1):
                a, b, c, d = i * n + j + 1, (i + 1) * n + j + 1, (i + 1) * n + j + 2, i * n + j + 2
                f.write(f"f {a}//{a} {b}//{b} {c}//{c}\nf {a}//{a} {c}//{c} {d}//{d}\n")


def mat(r, g, b, a=1.0, spec=0.1, em=0.0):
    return (f"<material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse>"
            f"<specular>{spec} {spec} {spec} 1</specular><emissive>{r*em:.3f} {g*em:.3f} {b*em:.3f} 1</emissive></material>")


def main():
    seabed(os.path.join(ROOT, "models", "deniz_tabani", "meshes"))
    with open(os.path.join(ROOT, "models", "deniz_tabani", "model.config"), "w") as f:
        f.write('<?xml version="1.0"?>\n<model><name>deniz_tabani</name><sdf version="1.9">model.sdf</sdf></model>\n')
    with open(os.path.join(ROOT, "models", "deniz_tabani", "model.sdf"), "w") as f:
        f.write(f"""<?xml version='1.0'?>
<sdf version='1.9'><model name='deniz_tabani'><static>true</static><link name='l'>
<visual name='v'><geometry><mesh><uri>model://deniz_tabani/meshes/taban.obj</uri></mesh></geometry>{mat(.17,.29,.30,1,0)}</visual>
<collision name='c'><geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry></collision>
</link></model></sdf>
""")
    objs = []
    for i in range(90):  # kayalar
        x, y = rng.uniform(-110, 110, 2)
        a, b, c = rng.uniform(0.2, 1.1, 3)
        s = rng.uniform(0.25, 0.42)
        objs.append(f"<visual name='kaya_{i}'><cast_shadows>false</cast_shadows><pose>{x:.1f} {y:.1f} {-DEPTH-0.35:.2f} 0 0 {rng.uniform(0,3):.2f}</pose>"
                    f"<geometry><ellipsoid><radii>{a:.2f} {b:.2f} {c*0.8:.2f}</radii></ellipsoid></geometry>{mat(s, s*0.95, s*0.85)}</visual>")
    k = 0
    for x in range(-100, 101, 50):  # şamandıralar ve halatları: hız ve derinlik hissi verir
        for y in range(-100, 301, 50):
            if x == 0 and y == 0:
                continue
            col = mat(.95, .35, .05, em=.3) if (x + y) % 100 == 0 else mat(.95, .85, .1, em=.3)
            objs.append(f"<visual name='sam_{k}'><pose>{x} {y} 0.1 0 0 0</pose><geometry><sphere><radius>0.35</radius></sphere></geometry>{col}</visual>"
                        f"<visual name='halat_{k}'><cast_shadows>false</cast_shadows><pose>{x} {y} {-DEPTH/2} 0 0 0</pose><geometry><cylinder><radius>0.03</radius><length>{DEPTH}</length></cylinder></geometry>{mat(.8,.8,.7)}</visual>")
            k += 1
    # Su: yüzey + altında yarı saydam katmanlar. Üstten bakınca derin mavi, içindeyken uzaklık sisi verir.
    # Gazebo'da hacimsel su yok; bu yalnız görüntüdür, fizik src/dipper_core.hpp içindedir.
    su = []
    for i, (z, alpha) in enumerate([(-0.01, 0.45)] + [(-0.8 - 1.3 * k, 0.14) for k in range(9)]):
        su.append(f"<visual name='su_{i}'><cast_shadows>false</cast_shadows><transparency>{1-alpha:.2f}</transparency>"
                  f"<pose>0 80 {z:.2f} 0 0 0</pose><geometry><box><size>3000 3000 0.004</size></box></geometry>"
                  f"{mat(.02, .22, .32, 1, .5 if i == 0 else 0, .30 if i == 0 else .10)}</visual>")
    nl = "\n      "
    with open(os.path.join(ROOT, "worlds", "dipper_deniz.sdf"), "w") as f:
        f.write(f"""<?xml version='1.0'?>
<!-- tools/generate_world.py tarafından üretildi. Su yüzeyi z=0, ENU. -->
<sdf version='1.9'>
<world name='dipper_deniz'>
  <physics name='1ms' type='ignore'><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
  <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
  <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
  <plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'><render_engine>ogre2</render_engine></plugin>
  <gravity>0 0 -9.80665</gravity>
  <magnetic_field>2.5e-05 2.0e-06 -3.8e-05</magnetic_field>
  <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
    <latitude_deg>36.95</latitude_deg><longitude_deg>28.10</longitude_deg><elevation>0</elevation><heading_deg>0</heading_deg></spherical_coordinates>
  <scene><ambient>0.55 0.6 0.65 1</ambient><background>0.55 0.75 0.9 1</background><grid>false</grid><shadows>true</shadows></scene>
  <light type='directional' name='gunes'><cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose>
    <diffuse>0.95 0.92 0.85 1</diffuse><specular>0.4 0.4 0.4 1</specular><direction>-0.4 0.35 -0.85</direction></light>
  <include><uri>model://deniz_tabani</uri><pose>0 80 {-DEPTH} 0 0 0</pose></include>
  <model name='cevre'><static>true</static><link name='l'>
      {nl.join(objs)}
      {nl.join(su)}
      <visual name='uzak_taban'><cast_shadows>false</cast_shadows><pose>0 80 {-DEPTH-1.6} 0 0 0</pose>
        <geometry><box><size>3000 3000 0.1</size></box></geometry>{mat(.03,.16,.21,1,0,.2)}</visual>
  </link></model>
  <model name='takip_kamerasi'><static>true</static><pose>-4 -4 2 0 0.3 0.78</pose><link name='l'>
    <sensor name='takip' type='camera'><update_rate>30</update_rate><topic>/dipper/takip_kamerasi</topic>
      <camera><horizontal_fov>1.15</horizontal_fov><image><width>1280</width><height>720</height></image>
        <clip><near>0.05</near><far>1500</far></clip></camera>
      <plugin filename='gz-sim-camera-video-recorder-system' name='gz::sim::systems::CameraVideoRecorder'>
        <service>/dipper/video</service><use_sim_time>true</use_sim_time><fps>30</fps><bitrate>9000000</bitrate></plugin></sensor></link></model>
  <include><uri>model://dipper</uri><name>dipper</name><pose>0 0 0 0 0 1.5707963</pose></include>
</world>
</sdf>
""")
    print("worlds/dipper_deniz.sdf yazıldı")


if __name__ == "__main__":
    main()
