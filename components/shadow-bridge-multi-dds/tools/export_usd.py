"""Export ThreeRooms visual geometry in metres, Z-up, with independent door pivots."""

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt


def write_usd(out, spec, groups):
    path = out / "apartment.usdc"
    stage = Usd.Stage.CreateNew(str(path.resolve()))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    dome = UsdLux.DomeLight.Define(stage, "/World/Sky")
    dome.CreateIntensityAttr(350.0)
    for i, light in enumerate(spec["lights"]):
        lamp = UsdLux.SphereLight.Define(stage, f"/World/Lamp{i}")
        lamp.AddTranslateOp().Set(Gf.Vec3d(*light["pos"]))
        lamp.CreateRadiusAttr(0.08)
        lamp.CreateColorAttr(Gf.Vec3f(*light["rgb"]))
        lamp.CreateIntensityAttr(1800.0)
    for group, scene in groups.items():
        parent = "/World/" + group
        xf = UsdGeom.Xform.Define(stage, parent)
        if group != "apartment":
            d = next(x for x in spec["doors"] if x["id"] == group)
            xf.AddTranslateOp().Set(Gf.Vec3d(*d["pivot"]))
            xf.AddRotateZOp().Set(float(np.degrees(d["yaw"] + d["angle"])))
        for key, m in scene.geometry.items():
            shape = UsdGeom.Mesh.Define(stage, parent + "/" + key)
            shape.CreatePointsAttr(
                Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(m.vertices, np.float32))
            )
            shape.CreateFaceVertexCountsAttr([3] * len(m.faces))
            shape.CreateFaceVertexIndicesAttr(
                Vt.IntArray.FromNumpy(np.ascontiguousarray(m.faces.flatten(), np.int32))
            )
            shape.CreateSubdivisionSchemeAttr("none")
            shape.CreateDoubleSidedAttr(True)
            uv = getattr(m.visual, "uv", None)
            if uv is None:
                rgba = m.visual.face_colors[0] / 255.0
                shape.CreateDisplayColorAttr([Gf.Vec3f(*map(float, rgba[:3]))])
                shape.CreateDisplayOpacityAttr([float(rgba[3])])
                continue
            texname = f"{group}_{key}.png"
            m.visual.material.baseColorTexture.save(out / texname)
            value = Sdf.ValueTypeNames
            primvar = UsdGeom.PrimvarsAPI(shape).CreatePrimvar(
                "st", value.TexCoord2fArray, "vertex"
            )
            primvar.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(uv, np.float32)))
            base = f"/World/Looks/{group}_{key}"
            mat = UsdShade.Material.Define(stage, base)
            reader = UsdShade.Shader.Define(stage, base + "/UV")
            reader.CreateIdAttr("UsdPrimvarReader_float2")
            reader.CreateInput("varname", value.Token).Set("st")
            tex = UsdShade.Shader.Define(stage, base + "/Image")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", value.Asset).Set(Sdf.AssetPath("./" + texname))
            for axis in ("S", "T"):
                tex.CreateInput("wrap" + axis, value.Token).Set("repeat")
            tex.CreateInput("st", value.Float2).ConnectToSource(
                reader.ConnectableAPI(), "result"
            )
            surface = UsdShade.Shader.Define(stage, base + "/Surface")
            surface.CreateIdAttr("UsdPreviewSurface")
            surface.CreateInput("diffuseColor", value.Color3f).ConnectToSource(
                tex.ConnectableAPI(), "rgb"
            )
            mat.CreateSurfaceOutput().ConnectToSource(
                surface.ConnectableAPI(), "surface"
            )
            UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()
