import numpy as np, os, shutil, controller3 as C
P = C.parts()
rot = {"kopfschale": [180, 0, 0], "getriebeplatte": [180, 0, 0], "zwischenrad": [180, 0, 0],
       "abzug": [0, -90, 0], "griff": [180, 0, 0]}                 # Griff kopfüber: Oberkante plan aufs Bett
P["schlitten"] = C.schlitten(); rot["schlitten"] = [-90, 0, 0]
P["bodendeckel"] = C.bodendeckel_local()
for k_, t_ in C.TB_WALL.items():
    P["tpu_block_" + k_] = C.tpu_block(t_); # flach, Unterseite aufs Bett, TPU 85A
P.pop("tpu_block", None)
P["tasterkappe_2x"] = C.taster_kappe_local()                    # Kragen aufs Bett, 2× drucken                            # flach, Unterseite aufs Bett
out = "stl_v3"; shutil.rmtree(out, ignore_errors=True); os.makedirs(out)
for k, m in P.items():
    m = m.rotate(rot.get(k, [0, 0, 0]))
    b = m.bounding_box(); m = m.translate([-(b[0]+b[3])/2, -(b[1]+b[4])/2, -b[2]])
    t = C.to_tm(m); t.export(f"{out}/{k}.stl")
    n = t.face_normals; c = t.triangles_center; a = t.area_faces
    over = a[(n[:, 2] < -0.72) & (c[:, 2] > 0.3)].sum()
    print(f"{k:14s} dicht={t.is_watertight} Teile={len(t.split(only_watertight=False))} Größe={np.round(t.extents,1)} Überhang>45°={over:6.1f} mm²")
