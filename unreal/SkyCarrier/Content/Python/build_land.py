"""Creates /Game/Materials/M_Land for the relief of the survey course: grass, rock on the slopes, and a contour every 10 m. Leaves every other asset alone."""
import unreal

mel = unreal.MaterialEditingLibrary
assets = unreal.EditorAssetLibrary
PATH = "/Game/Materials/M_Land"
if assets.does_asset_exist(PATH):
    assets.delete_asset(PATH)
mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset("M_Land", "/Game/Materials", unreal.Material, unreal.MaterialFactoryNew())
wp = mel.create_material_expression(mat, unreal.MaterialExpressionWorldPosition)
normal = mel.create_material_expression(mat, unreal.MaterialExpressionVertexNormalWS)
look = mel.create_material_expression(mat, unreal.MaterialExpressionCustom)
inputs = []
for name in ("WP", "N"):
    i = unreal.CustomInput()
    i.set_editor_property("input_name", name)
    inputs.append(i)
look.set_editor_properties({"output_type": unreal.CustomMaterialOutputType.CMOT_FLOAT3, "inputs": inputs, "code": """
struct T {
    float hash(float2 p) { p = frac(p * float2(0.1031, 0.1030)); p += dot(p, p.yx + 33.33); return frac((p.x + p.y) * p.x); }
    float noise(float2 p) { float2 i = floor(p), f = frac(p); f *= f * (3 - 2 * f);
        return lerp(lerp(hash(i), hash(i + float2(1, 0)), f.x), lerp(hash(i + float2(0, 1)), hash(i + 1), f.x), f.y); }
} t;
float3 m = WP / 100;
float wide = t.noise(m.xy / 70 + 300), fine = t.noise(m.xy / 9 + 700) * 0.6 + t.noise(m.xy / 2.7 + 100) * 0.4;
float3 grass = lerp(float3(0.045, 0.062, 0.028), float3(0.105, 0.108, 0.052), wide * 0.6 + fine * 0.4);
float3 rock = lerp(float3(0.13, 0.12, 0.105), float3(0.21, 0.195, 0.17), fine);
float3 c = lerp(grass, rock, smoothstep(0.10, 0.34, 1 - normalize(N).z + 0.10 * (fine - 0.5)));
c = lerp(float3(0.24, 0.21, 0.16), c, smoothstep(1.0, 4.0, m.z + 2 * fine)); // beach
float h = m.z / 10, d = max(fwidth(h), 1e-4);
float contour = (1 - smoothstep(0.6, 1.6, abs(frac(h + 0.5) - 0.5) / d)) * saturate(1.5 - d * 6) * step(0.5, h);
return lerp(c, c * 0.45, contour);
"""})
rough = mel.create_material_expression(mat, unreal.MaterialExpressionConstant)
rough.set_editor_property("r", 0.92)
P = unreal.MaterialProperty
if not all((mel.connect_material_expressions(wp, "", look, "WP"), mel.connect_material_expressions(normal, "", look, "N"),
            mel.connect_material_property(look, "", P.MP_BASE_COLOR), mel.connect_material_property(rough, "", P.MP_ROUGHNESS))):
    raise RuntimeError("cannot connect M_Land")
mel.recompile_material(mat)
assets.save_loaded_asset(mat)
unreal.log("LAND_ASSETS_OK")
