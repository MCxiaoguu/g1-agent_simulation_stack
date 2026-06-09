"""Build + rig a tool cabinet with one pull-out drawer (prismatic, 1 DOF).

Pure pxr / usd-core — no Isaac, no CAD. Generates box-mesh panels, then applies
the SAME articulation recipe that made the door slide:
  - Body  = base link: rigid body, FIXED to the world.
  - Drawer = moving link: rigid body on a prismatic joint, body0=Body -> body1=Drawer.
  - ArticulationRootAPI on the top prim -> fixed-base articulation, drawer = 1 DOF.

Front (open) face is +Y; drawer pulls out along +Y. Sits on the floor (z=0).
Output: cabinet_task.usd
"""

import os

from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "cabinet_task.usd")

# box corner offsets (unit half-box), 12 triangles
_C = [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
      (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]
_F = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
      2, 3, 7, 2, 7, 6, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5]

stage = Usd.Stage.CreateNew(OUT)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
world = UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(world.GetPrim())


def mat(path, color, metallic=0.2, roughness=0.5):
    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m


def box(parent_path, name, center, half, material, phys=None):
    """Author a box mesh at world `center` with half-extents `half`, + collider."""
    path = f"{parent_path}/{name}"
    mesh = UsdGeom.Mesh.Define(stage, path)
    pts = [Gf.Vec3f(center[0] + c[0] * half[0],
                    center[1] + c[1] * half[1],
                    center[2] + c[2] * half[2]) for c in _C]
    mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
    mesh.CreateFaceVertexCountsAttr([3] * 12)
    mesh.CreateFaceVertexIndicesAttr(_F)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    mca = UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim())
    mca.CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    binding = UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
    binding.Bind(material)
    if phys is not None:
        binding.Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    return mesh


def d_handle(parent, prefix, cx, cz, face_y, width, mat, phys):
    """D-pull handle on a +Y face: a grab bar standing off the face on two posts,
    leaving a finger gap so the robot can hook and pull it. Grippy physics material."""
    so = 0.07
    box(parent, prefix + "_bar", (cx, face_y + so, cz), (width, 0.013, 0.013), mat, phys=phys)
    box(parent, prefix + "_pa", (cx - width + 0.013, face_y + so / 2, cz), (0.013, so / 2, 0.013), mat, phys=phys)
    box(parent, prefix + "_pb", (cx + width - 0.013, face_y + so / 2, cz), (0.013, so / 2, 0.013), mat, phys=phys)


body_mat = mat("/World/Looks/Body", (0.55, 0.57, 0.60), 0.6, 0.4)    # gray steel
drawer_mat = mat("/World/Looks/Drawer", (0.20, 0.42, 0.70), 0.5, 0.4)  # blue front
handle_mat = mat("/World/Looks/Handle", (0.85, 0.85, 0.88), 0.9, 0.25)  # chrome

# grippy physics material for handles — high friction so the robot can grip/pull
grippy = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/Grippy")
_gp = UsdPhysics.MaterialAPI.Apply(grippy.GetPrim())
_gp.CreateStaticFrictionAttr(1.3)
_gp.CreateDynamicFrictionAttr(1.1)
_gp.CreateRestitutionAttr(0.0)

# ---- top container + articulation root ---------------------------------------
cab = UsdGeom.Xform.Define(stage, "/World/Cabinet")
UsdPhysics.ArticulationRootAPI.Apply(cab.GetPrim())

# ---- BODY (base link) : box open at +Y ---------------------------------------
body = UsdGeom.Xform.Define(stage, "/World/Cabinet/Body")
UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
t = 0.02
box("/World/Cabinet/Body", "bottom", (0.0, 0.0, t), (0.30, 0.275, t), body_mat)
box("/World/Cabinet/Body", "top", (0.0, 0.0, 0.90 - t), (0.30, 0.275, t), body_mat)
box("/World/Cabinet/Body", "back", (0.0, -0.265, 0.45), (0.30, t / 2, 0.45), body_mat)
box("/World/Cabinet/Body", "left", (-0.29, 0.0, 0.45), (t / 2, 0.275, 0.45), body_mat)
box("/World/Cabinet/Body", "right", (0.29, 0.0, 0.45), (t / 2, 0.275, 0.45), body_mat)

# ---- DRAWER (moving link) : tray + front face + handle ------------------------
drawer = UsdGeom.Xform.Define(stage, "/World/Cabinet/Drawer")
UsdPhysics.RigidBodyAPI.Apply(drawer.GetPrim())
dmass = UsdPhysics.MassAPI.Apply(drawer.GetPrim())
dmass.CreateMassAttr(3.0)
box("/World/Cabinet/Drawer", "floor", (0.0, 0.0, 0.06), (0.27, 0.25, 0.015), drawer_mat)
box("/World/Cabinet/Drawer", "dback", (0.0, -0.24, 0.45), (0.27, 0.01, 0.40), drawer_mat)
box("/World/Cabinet/Drawer", "dleft", (-0.26, 0.0, 0.45), (0.01, 0.25, 0.40), drawer_mat)
box("/World/Cabinet/Drawer", "dright", (0.26, 0.0, 0.45), (0.01, 0.25, 0.40), drawer_mat)
box("/World/Cabinet/Drawer", "front", (0.0, 0.26, 0.45), (0.29, 0.015, 0.43), drawer_mat)
d_handle("/World/Cabinet/Drawer", "handle", 0.0, 0.62, 0.275, 0.10, handle_mat, grippy)

# ---- FIXED joint: Body -> world (anchors the base link) ----------------------
fixed = UsdPhysics.FixedJoint.Define(stage, "/World/Cabinet/FixToWorld")
fixed.CreateBody1Rel().SetTargets(["/World/Cabinet/Body"])

# ---- PRISMATIC joint: Body -> Drawer, slide along +Y, 0..0.40 m --------------
pj = UsdPhysics.PrismaticJoint.Define(stage, "/World/Cabinet/DrawerJoint")
pj.CreateBody0Rel().SetTargets(["/World/Cabinet/Body"])
pj.CreateBody1Rel().SetTargets(["/World/Cabinet/Drawer"])
pj.CreateAxisAttr(UsdPhysics.Tokens.y)
pj.CreateLowerLimitAttr(0.0)
pj.CreateUpperLimitAttr(0.40)
pj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
pj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))

# light damping so it slides smoothly under the robot's hand instead of flopping
drv = UsdPhysics.DriveAPI.Apply(pj.GetPrim(), "linear")
drv.CreateTypeAttr("force")
drv.CreateStiffnessAttr(0.0)
drv.CreateDampingAttr(8.0)

stage.GetRootLayer().Save()
print("saved", OUT)
print("  Body = fixed base, Drawer = prismatic (Y, 0..0.40m). Pull-out face is +Y.")
