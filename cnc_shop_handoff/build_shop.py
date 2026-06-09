"""Build a set of interactive industrial-shop assets as rigged USD (pure pxr).

Reuses the verified fixed-base articulation recipe from build_cabinet.py:
  Body = base link (RigidBody) anchored to world by a FixedJoint, the moving
  link(s) on prismatic/revolute joints (body0=Body -> body1=mover), and an
  ArticulationRootAPI on the top prim -> fixed-base articulation.

All assets: meters, Z-up, front opening = +Y, sit on floor (z=0). Drives are
passive (stiffness 0, light damping) so the robot opens them by pushing.

Generates:
  locker_task.usd     - tall cabinet, hinged door  (revolute, 1 DOF, axis Z)
  toolchest_task.usd  - 2 stacked pull-out drawers  (prismatic, 2 DOF, axis Y)
  lever_task.usd      - post + swinging lever        (revolute, 1 DOF, axis X)
  workbench_task.usd  - static table (collision only, no articulation)
"""

import os

from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

HERE = os.path.dirname(os.path.abspath(__file__))

# unit box corners + 12-triangle faces
_C = [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
      (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]
_F = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
      2, 3, 7, 2, 7, 6, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5]


def new_stage(path):
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    return stage


def mat(stage, path, color, metallic=0.4, roughness=0.5):
    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m


def box(stage, parent_path, name, center, half, material, collide=True, phys=None):
    path = f"{parent_path}/{name}"
    mesh = UsdGeom.Mesh.Define(stage, path)
    pts = [Gf.Vec3f(center[0] + c[0] * half[0],
                    center[1] + c[1] * half[1],
                    center[2] + c[2] * half[2]) for c in _C]
    mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
    mesh.CreateFaceVertexCountsAttr([3] * 12)
    mesh.CreateFaceVertexIndicesAttr(_F)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    if collide:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        mca = UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim())
        mca.CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    binding = UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
    binding.Bind(material)
    if phys is not None:
        binding.Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    return mesh


def grippy_mat(stage):
    """High-friction physics material so the robot can grip/pull handles."""
    m = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/Grippy")
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(1.3)
    api.CreateDynamicFrictionAttr(1.1)
    api.CreateRestitutionAttr(0.0)
    return m


def d_handle_y(stage, parent, prefix, cx, cz, face_y, width, mat, phys):
    """Horizontal D-pull handle on a +Y face (grab bar along X on two posts)."""
    so = 0.06
    box(stage, parent, prefix + "_bar", (cx, face_y + so, cz), (width, 0.012, 0.012), mat, phys=phys)
    box(stage, parent, prefix + "_pa", (cx - width + 0.012, face_y + so / 2, cz), (0.012, so / 2, 0.012), mat, phys=phys)
    box(stage, parent, prefix + "_pb", (cx + width - 0.012, face_y + so / 2, cz), (0.012, so / 2, 0.012), mat, phys=phys)


def d_handle_z(stage, parent, prefix, cx, cz, face_y, height, mat, phys):
    """Vertical D-pull handle on a +Y face (grab bar along Z on two posts)."""
    so = 0.06
    box(stage, parent, prefix + "_bar", (cx, face_y + so, cz), (0.012, 0.012, height), mat, phys=phys)
    box(stage, parent, prefix + "_pa", (cx, face_y + so / 2, cz - height + 0.012), (0.012, so / 2, 0.012), mat, phys=phys)
    box(stage, parent, prefix + "_pb", (cx, face_y + so / 2, cz + height - 0.012), (0.012, so / 2, 0.012), mat, phys=phys)


def rigid(stage, path, mass=None):
    xf = UsdGeom.Xform.Define(stage, path)
    UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
    if mass is not None:
        UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(mass)
    return xf


def fix_to_world(stage, joint_path, body_path):
    j = UsdPhysics.FixedJoint.Define(stage, joint_path)
    j.CreateBody1Rel().SetTargets([body_path])
    return j


def prismatic(stage, joint_path, body0, body1, axis, lo, hi, damping):
    j = UsdPhysics.PrismaticJoint.Define(stage, joint_path)
    j.CreateBody0Rel().SetTargets([body0])
    j.CreateBody1Rel().SetTargets([body1])
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(lo)
    j.CreateUpperLimitAttr(hi)
    j.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    drv.CreateTypeAttr("force")
    drv.CreateStiffnessAttr(0.0)
    drv.CreateDampingAttr(damping)
    return j


def revolute(stage, joint_path, body0, body1, axis, lo_deg, hi_deg, anchor, damping):
    """Hinge: anchor is the pivot point (world == each body's local, since all
    body prims are at identity). lp0 == lp1 == anchor so at angle 0 the mover is
    at its authored pose and it rotates about `axis` through the anchor."""
    j = UsdPhysics.RevoluteJoint.Define(stage, joint_path)
    j.CreateBody0Rel().SetTargets([body0])
    j.CreateBody1Rel().SetTargets([body1])
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(lo_deg)
    j.CreateUpperLimitAttr(hi_deg)
    j.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
    j.CreateLocalPos1Attr(Gf.Vec3f(*anchor))
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force")
    drv.CreateStiffnessAttr(0.0)
    drv.CreateDampingAttr(damping)
    return j


# ----------------------------------------------------------------------------
def build_locker():
    out = os.path.join(HERE, "locker_task.usd")
    s = new_stage(out)
    steel = mat(s, "/World/Looks/Steel", (0.50, 0.52, 0.55), 0.6, 0.4)
    doorm = mat(s, "/World/Looks/Door", (0.30, 0.45, 0.35), 0.5, 0.5)
    chrome = mat(s, "/World/Looks/Handle", (0.85, 0.85, 0.88), 0.9, 0.25)
    grippy = grippy_mat(s)

    root = UsdGeom.Xform.Define(s, "/World/Locker")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())

    t = 0.02
    body = rigid(s, "/World/Locker/Body")
    box(s, "/World/Locker/Body", "bottom", (0, 0, t), (0.225, 0.225, t), steel)
    box(s, "/World/Locker/Body", "top", (0, 0, 1.8 - t), (0.225, 0.225, t), steel)
    box(s, "/World/Locker/Body", "back", (0, -0.215, 0.9), (0.225, t / 2, 0.9), steel)
    box(s, "/World/Locker/Body", "left", (-0.215, 0, 0.9), (t / 2, 0.225, 0.9), steel)
    box(s, "/World/Locker/Body", "right", (0.215, 0, 0.9), (t / 2, 0.225, 0.9), steel)

    # hinged door over the +Y opening, hinged on the LEFT vertical edge (x=-0.215)
    door = rigid(s, "/World/Locker/Door", mass=6.0)
    box(s, "/World/Locker/Door", "panel", (0.0, 0.235, 0.9), (0.215, 0.012, 0.88), doorm)
    d_handle_z(s, "/World/Locker/Door", "handle", 0.16, 0.9, 0.247, 0.14, chrome, grippy)

    fix_to_world(s, "/World/Locker/FixToWorld", "/World/Locker/Body")
    revolute(s, "/World/Locker/DoorHinge", "/World/Locker/Body", "/World/Locker/Door",
             UsdPhysics.Tokens.z, 0.0, 120.0, (-0.215, 0.235, 0.9), 3.0)
    s.GetRootLayer().Save()
    print("saved", out, "(hinged door, revolute Z 0..120deg)")


def build_toolchest():
    out = os.path.join(HERE, "toolchest_task.usd")
    s = new_stage(out)
    bodym = mat(s, "/World/Looks/Body", (0.65, 0.15, 0.15), 0.6, 0.4)   # red chest
    drawm = mat(s, "/World/Looks/Drawer", (0.20, 0.20, 0.22), 0.5, 0.4)
    chrome = mat(s, "/World/Looks/Handle", (0.85, 0.85, 0.88), 0.9, 0.25)
    grippy = grippy_mat(s)

    root = UsdGeom.Xform.Define(s, "/World/ToolChest")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())

    t = 0.02
    rigid(s, "/World/ToolChest/Body")
    box(s, "/World/ToolChest/Body", "bottom", (0, 0, t), (0.25, 0.25, t), bodym)
    box(s, "/World/ToolChest/Body", "top", (0, 0, 0.8 - t), (0.25, 0.25, t), bodym)
    box(s, "/World/ToolChest/Body", "back", (0, -0.24, 0.4), (0.25, t / 2, 0.4), bodym)
    box(s, "/World/ToolChest/Body", "left", (-0.24, 0, 0.4), (t / 2, 0.25, 0.4), bodym)
    box(s, "/World/ToolChest/Body", "right", (0.24, 0, 0.4), (t / 2, 0.25, 0.4), bodym)
    box(s, "/World/ToolChest/Body", "mid", (0, 0, 0.40), (0.25, 0.25, t), bodym)  # shelf between drawers

    def drawer(name, zc):
        d = rigid(s, f"/World/ToolChest/{name}", mass=2.5)
        box(s, f"/World/ToolChest/{name}", "floor", (0, 0, zc - 0.075), (0.22, 0.22, 0.012), drawm)
        box(s, f"/World/ToolChest/{name}", "dback", (0, -0.21, zc), (0.22, 0.01, 0.075), drawm)
        box(s, f"/World/ToolChest/{name}", "dleft", (-0.215, 0, zc), (0.01, 0.22, 0.075), drawm)
        box(s, f"/World/ToolChest/{name}", "dright", (0.215, 0, zc), (0.01, 0.22, 0.075), drawm)
        box(s, f"/World/ToolChest/{name}", "front", (0, 0.235, zc), (0.24, 0.012, 0.085), drawm)
        d_handle_y(s, f"/World/ToolChest/{name}", "handle", 0.0, zc + 0.04, 0.247, 0.09, chrome, grippy)

    drawer("Drawer1", 0.18)   # lower drawer
    drawer("Drawer2", 0.60)   # upper drawer

    fix_to_world(s, "/World/ToolChest/FixToWorld", "/World/ToolChest/Body")
    prismatic(s, "/World/ToolChest/Drawer1Joint", "/World/ToolChest/Body",
              "/World/ToolChest/Drawer1", UsdPhysics.Tokens.y, 0.0, 0.35, 8.0)
    prismatic(s, "/World/ToolChest/Drawer2Joint", "/World/ToolChest/Body",
              "/World/ToolChest/Drawer2", UsdPhysics.Tokens.y, 0.0, 0.35, 8.0)
    s.GetRootLayer().Save()
    print("saved", out, "(2 drawers, prismatic Y 0..0.35m, 2 DOF)")


def build_lever():
    out = os.path.join(HERE, "lever_task.usd")
    s = new_stage(out)
    postm = mat(s, "/World/Looks/Post", (0.40, 0.40, 0.43), 0.7, 0.4)
    armm = mat(s, "/World/Looks/Arm", (0.80, 0.30, 0.05), 0.5, 0.5)  # orange lever
    grip = mat(s, "/World/Looks/Grip", (0.10, 0.10, 0.10), 0.2, 0.7)
    grippy = grippy_mat(s)

    root = UsdGeom.Xform.Define(s, "/World/Lever")
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())

    rigid(s, "/World/Lever/Body")
    box(s, "/World/Lever/Body", "base", (0, 0, 0.02), (0.10, 0.10, 0.02), postm)
    box(s, "/World/Lever/Body", "column", (0, 0, 0.5), (0.04, 0.04, 0.5), postm)  # z 0..1.0

    # lever arm pivots about X at the post top (z=1.0), extends +Y, swings in Y-Z
    arm = rigid(s, "/World/Lever/Arm", mass=1.5)
    box(s, "/World/Lever/Arm", "bar", (0, 0.22, 1.0), (0.025, 0.22, 0.025), armm)
    box(s, "/World/Lever/Arm", "grip", (0, 0.44, 1.0), (0.04, 0.05, 0.04), grip, phys=grippy)

    fix_to_world(s, "/World/Lever/FixToWorld", "/World/Lever/Body")
    revolute(s, "/World/Lever/LeverJoint", "/World/Lever/Body", "/World/Lever/Arm",
             UsdPhysics.Tokens.x, -60.0, 60.0, (0.0, 0.0, 1.0), 2.0)
    s.GetRootLayer().Save()
    print("saved", out, "(swinging lever, revolute X -60..60deg)")


def build_workbench():
    out = os.path.join(HERE, "workbench_task.usd")
    s = new_stage(out)
    woodm = mat(s, "/World/Looks/Top", (0.45, 0.32, 0.18), 0.0, 0.7)
    legm = mat(s, "/World/Looks/Leg", (0.30, 0.30, 0.33), 0.7, 0.4)
    # static: collision geometry directly under /World, no rigid body
    top = UsdGeom.Xform.Define(s, "/World/Workbench")
    box(s, "/World/Workbench", "top", (0, 0, 0.88), (0.60, 0.30, 0.03), woodm)
    for nm, (lx, ly) in {"lf": (-0.55, -0.25), "rf": (0.55, -0.25),
                         "lb": (-0.55, 0.25), "rb": (0.55, 0.25)}.items():
        box(s, "/World/Workbench", f"leg_{nm}", (lx, ly, 0.43), (0.03, 0.03, 0.43), legm)
    s.GetRootLayer().Save()
    print("saved", out, "(static workbench, top at z=0.91)")


build_locker()
build_toolchest()
build_lever()
build_workbench()
print("done.")
