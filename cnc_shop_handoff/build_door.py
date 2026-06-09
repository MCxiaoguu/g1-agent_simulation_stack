"""Build a CLEAN sliding machine-guard door (prismatic, 1 DOF) as rigged USD.

Replaces the CAD-converted door_task.usd, whose rig kept misbehaving (sunk,
floating panel, loose frame, spawn-snap kick). Uses the SAME proven recipe as the
cabinet/locker/chest (which all work with stiffness 0, no creep):
  - Body = fixed frame (top rail + bottom track + left jamb), anchored to world.
  - Panel = framed glass on a prismatic joint, authored AT the joint-zero (closed)
    position with clearance from the frame -> no spawn penetration, no init snap.
Slides along local +X (0..1.0 m). Front face +Y. Output: door_clean_task.usd
"""

import os

from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "door_clean_task.usd")

_C = [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
      (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]
_F = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
      2, 3, 7, 2, 7, 6, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5]

stage = Usd.Stage.CreateNew(OUT)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
world = UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(world.GetPrim())


def mat(path, color, metallic=0.4, roughness=0.5, opacity=1.0):
    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    if opacity < 1.0:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m


def box(parent, name, center, half, material, phys=None):
    path = f"{parent}/{name}"
    mesh = UsdGeom.Mesh.Define(stage, path)
    pts = [Gf.Vec3f(center[0] + c[0] * half[0], center[1] + c[1] * half[1],
                    center[2] + c[2] * half[2]) for c in _C]
    mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
    mesh.CreateFaceVertexCountsAttr([3] * 12)
    mesh.CreateFaceVertexIndicesAttr(_F)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    binding = UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
    binding.Bind(material)
    if phys is not None:
        binding.Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    return mesh


def d_handle_z(parent, prefix, cx, cz, face_y, height, mat, phys):
    """Vertical D-pull handle on a +Y face (grab bar along Z on two posts)."""
    so = 0.06
    box(parent, prefix + "_bar", (cx, face_y + so, cz), (0.012, 0.012, height), mat, phys=phys)
    box(parent, prefix + "_pa", (cx, face_y + so / 2, cz - height + 0.012), (0.012, so / 2, 0.012), mat, phys=phys)
    box(parent, prefix + "_pb", (cx, face_y + so / 2, cz + height - 0.012), (0.012, so / 2, 0.012), mat, phys=phys)


frame_mat = mat("/World/Looks/Frame", (0.45, 0.47, 0.50), 0.7, 0.4)
glass_mat = mat("/World/Looks/Glass", (0.30, 0.45, 0.50), 0.2, 0.2, opacity=0.45)
handle_mat = mat("/World/Looks/Handle", (0.85, 0.85, 0.88), 0.9, 0.25)

# grippy physics material for the handle — high friction for the robot to grip
grippy = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/Grippy")
_gp = UsdPhysics.MaterialAPI.Apply(grippy.GetPrim())
_gp.CreateStaticFrictionAttr(1.3)
_gp.CreateDynamicFrictionAttr(1.1)
_gp.CreateRestitutionAttr(0.0)

root = UsdGeom.Xform.Define(stage, "/World/Door")
UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())

# ---- BODY: fixed frame (tracks span the full travel so the panel stays guided) -
body = UsdGeom.Xform.Define(stage, "/World/Door/Body")
UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
box("/World/Door/Body", "bottom_track", (0.5, -0.06, 0.03), (1.25, 0.05, 0.03), frame_mat)
box("/World/Door/Body", "top_rail", (0.5, -0.06, 1.99), (1.25, 0.05, 0.04), frame_mat)
box("/World/Door/Body", "left_jamb", (-0.72, -0.06, 1.0), (0.04, 0.05, 1.0), frame_mat)

# ---- PANEL: framed glass on the prismatic slide, authored CLOSED (joint 0) ------
# panel at y=+0.02 (front of the tracks at y=-0.06) -> clearance, no penetration
panel = UsdGeom.Xform.Define(stage, "/World/Door/Panel")
UsdPhysics.RigidBodyAPI.Apply(panel.GetPrim())
UsdPhysics.MassAPI.Apply(panel.GetPrim()).CreateMassAttr(8.0)
box("/World/Door/Panel", "glass", (0.0, 0.02, 1.0), (0.60, 0.012, 0.92), glass_mat)
box("/World/Door/Panel", "p_top", (0.0, 0.02, 1.94), (0.62, 0.02, 0.03), frame_mat)
box("/World/Door/Panel", "p_bot", (0.0, 0.02, 0.06), (0.62, 0.02, 0.03), frame_mat)
box("/World/Door/Panel", "p_left", (-0.61, 0.02, 1.0), (0.02, 0.02, 0.95), frame_mat)
box("/World/Door/Panel", "p_right", (0.61, 0.02, 1.0), (0.02, 0.02, 0.95), frame_mat)
d_handle_z("/World/Door/Panel", "handle", 0.50, 1.0, 0.032, 0.12, handle_mat, grippy)

# ---- joints: Body fixed to world; Panel slides +X, 0..1.0 m --------------------
fixed = UsdPhysics.FixedJoint.Define(stage, "/World/Door/FixToWorld")
fixed.CreateBody1Rel().SetTargets(["/World/Door/Body"])

pj = UsdPhysics.PrismaticJoint.Define(stage, "/World/Door/doorSlide")
pj.CreateBody0Rel().SetTargets(["/World/Door/Body"])
pj.CreateBody1Rel().SetTargets(["/World/Door/Panel"])
pj.CreateAxisAttr(UsdPhysics.Tokens.x)
pj.CreateLowerLimitAttr(0.0)
pj.CreateUpperLimitAttr(1.0)
pj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
pj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
drv = UsdPhysics.DriveAPI.Apply(pj.GetPrim(), "linear")
drv.CreateTypeAttr("force")
drv.CreateStiffnessAttr(0.0)
drv.CreateDampingAttr(8.0)

stage.GetRootLayer().Save()
print("saved", OUT, "(clean sliding guard: Body=fixed frame, Panel=prismatic X 0..1.0m)")
