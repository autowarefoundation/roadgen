"""Runs inside Unreal's Python, not yours: `roadgen.carla_sky()` hands it to the
editor with `-run=pythonscript`. It gives one imported level a sky and saves it.
Everything it reads comes in through the environment.

Two skies, chosen by the caller (`ROADGEN_SKY`):

- `weather`: CARLA's own `BP_Carla_Sky`, the rig its weather drives. CARLA 1.0 lights
  a level with nothing but that rig (it spawns one itself when a level has none), so
  `set_weather()` moves the sun, darkens the sky at night and sets the exposure. Any
  other sun, sky light, atmosphere, fog or post-process volume in the level stays as
  it is whatever the weather says — a 75 000 lux sun shining through the night — so
  they are taken out, `BaseMap`'s dim pair included.
- `daylight`: a plain Unreal daylight for a CARLA whose weather cannot light a level
  by itself (its towns have baked weather sublevels): atmosphere, fog, a physical sun,
  a sky light capturing that sky and an unbound volume with auto exposure. The
  weather does not move it. A weather rig an earlier run left in the level is taken
  out first, with the sun it hangs off itself: CARLA would go on lighting the level
  through it, beside the daylight.
"""

import json
import math
import os

import unreal  # only exists inside the editor

LEVEL = os.environ["ROADGEN_LEVEL"]
SKY = os.environ.get("ROADGEN_SKY", "daylight")
SUN_ALTITUDE = float(os.environ.get("ROADGEN_SUN_ALTITUDE", "45"))
SUN_AZIMUTH = float(os.environ.get("ROADGEN_SUN_AZIMUTH", "-50"))
#: A clear-sky sun, in lux, which is what the atmosphere is calibrated for.
SUN_LUX = 75000.0
#: CARLA's weather-driven sky rig.
RIG = "/Game/Carla/Blueprints/LevelDesign/BP_Carla_Sky"
#: The rig's actors' class names start with this (the blueprint's class is
#: `BP_Carla_Sky_C`).
RIG_NAME = RIG.rsplit("/", 1)[1]
#: What the dome that a picture of a sky is on is called in the level, and the tag of all
#: that is a scene's own there, so that it goes when the scene's sky does.
DOME = "roadgen_sky"
#: What lights a level besides the rig, and which the weather does not move.
UNBOUND_LIGHTING = (
    "DirectionalLight",
    "SkyLight",
    "SkyAtmosphere",
    "ExponentialHeightFog",
    "VolumetricCloud",
    "PostProcessVolume",
)


#: What a `sky.manifest` says of the scene's own sky, if the package has one: what an
#: `Environment` has, by the same names. The daylight is then that.
ENVIRONMENT = os.environ.get("ROADGEN_ENVIRONMENT")
#: The strength of its sun, in W/m2, that is a clear day's, `SUN_LUX`.
CLEAR_SUN = 3.0


def say(message):
    unreal.log_warning("roadgen-sky: %s" % message)


unreal.EditorLoadingAndSavingUtils.load_map(LEVEL)
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
by_class = {}
for actor in actors.get_all_level_actors():
    if DOME in [str(tag) for tag in actor.tags]:
        # Of the sky that a scene had the last time.
        actors.destroy_actor(actor)
        continue
    by_class.setdefault(actor.get_class().get_name(), []).append(actor)


def one(cls, name):
    """The level's actor of this class, made if there is none."""
    if name in by_class:
        return by_class[name][0]
    actor = actors.spawn_actor_from_class(cls, unreal.Vector(0, 0, 0), unreal.Rotator(0, 0, 0))
    by_class[name] = [actor]
    say("added %s" % name)
    return actor


# CARLA's weather gives altitude and azimuth in degrees; Unreal's light points the
# way it shines, so the altitude goes in as a negative pitch.
SUN_ROTATION = unreal.Rotator(roll=0.0, pitch=-SUN_ALTITUDE, yaw=SUN_AZIMUTH)


def weather_sky():
    rig_class = None
    if unreal.EditorAssetLibrary.does_asset_exist(RIG):
        rig_class = unreal.EditorAssetLibrary.load_blueprint_class(RIG)
    if rig_class is None:
        raise RuntimeError("roadgen-sky: this CARLA has no %s for the weather to drive" % RIG)

    rig_name = rig_class.get_name()
    for name in UNBOUND_LIGHTING:
        for actor in by_class.pop(name, []):
            # The rig hangs a DirectionalLight of its own off itself (the sky
            # sphere's sun reference): that one the weather does drive.
            parent = actor.get_attach_parent_actor()
            if parent is not None and parent.get_class().get_name() == rig_name:
                continue
            say("removed %s (%s), which the weather would not move" % (actor.get_actor_label(), name))
            actors.destroy_actor(actor)

    rig = one(rig_class, rig_name)
    # The rig's own default leaves its sun at the horizon, a black frame in the
    # editor; the weather points it wherever it is told once the game runs.
    for light in rig.get_components_by_class(unreal.DirectionalLightComponent):
        if "Sun" in light.get_name():
            light.set_world_rotation(SUN_ROTATION, False, False)


def remove_weather_rig():
    """Take every weather rig out of the level, with the actors attached to it."""
    rigs = [actor for name, group in by_class.items() if name.startswith(RIG_NAME) for actor in group]
    if not rigs:
        return
    rig_classes = {rig.get_class().get_name() for rig in rigs}
    for name, group in list(by_class.items()):
        for actor in list(group):
            parent = actor.get_attach_parent_actor()
            if name in rig_classes or (parent is not None and parent.get_class().get_name() in rig_classes):
                group.remove(actor)
                say("removed %s (%s), the weather sky the daylight replaces" % (actor.get_actor_label(), name))
                actors.destroy_actor(actor)
        if not group:
            del by_class[name]


def daylight_sky():
    remove_weather_rig()
    # The sky itself: an atmosphere for the sun to light, and fog for depth.
    one(unreal.SkyAtmosphere, "SkyAtmosphere")
    one(unreal.ExponentialHeightFog, "ExponentialHeightFog")

    # BaseMap's sun, turned into a physical one the atmosphere is calibrated for.
    sun = one(unreal.DirectionalLight, "DirectionalLight")
    light = sun.get_component_by_class(unreal.DirectionalLightComponent)
    light.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
    light.set_editor_property("intensity", SUN_LUX)
    light.set_editor_property("atmosphere_sun_light", True)
    light.set_editor_property("cast_shadows", True)
    sun.set_actor_rotation(SUN_ROTATION, False)

    # BaseMap's sky light, pointed at the sky it now has rather than at nothing.
    sky_light = one(unreal.SkyLight, "SkyLight")
    capture = sky_light.get_component_by_class(unreal.SkyLightComponent)
    capture.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
    capture.set_editor_property("intensity", 1.0)
    capture.set_editor_property("source_type", unreal.SkyLightSourceType.SLS_CAPTURED_SCENE)
    capture.set_editor_property("real_time_capture", True)

    # Exposure. The project turns auto exposure off, and a physical sun with a fixed
    # exposure is a white frame; this puts it back for the whole level, within the
    # range daylight needs.
    volume = one(unreal.PostProcessVolume, "PostProcessVolume")
    volume.set_editor_property("unbound", True)
    settings = volume.get_editor_property("settings")
    settings.set_editor_property("override_auto_exposure_method", True)
    settings.set_editor_property("auto_exposure_method", unreal.AutoExposureMethod.AEM_HISTOGRAM)
    settings.set_editor_property("override_auto_exposure_min_brightness", True)
    settings.set_editor_property("auto_exposure_min_brightness", 8.0)
    settings.set_editor_property("override_auto_exposure_max_brightness", True)
    settings.set_editor_property("auto_exposure_max_brightness", 16.0)
    settings.set_editor_property("override_auto_exposure_bias", True)
    settings.set_editor_property("auto_exposure_bias", 0.0)
    settings.set_editor_property("override_white_temp", True)
    settings.set_editor_property("white_temp", 6500.0)
    if ENVIRONMENT:
        scene_sky(light, sun, capture, settings)
    volume.set_editor_property("settings", settings)


def scene_sky(light, sun, capture, settings):
    """Has the daylight be as the scene's environment says: its sun, how strongly its sky
    lights, its fog and its exposure, and its picture all round if it has one."""
    with open(ENVIRONMENT, encoding="utf-8") as file:
        said = json.load(file)
    # A compass's azimuth, clockwise from north, of where the sun is; the light goes the
    # other way, and Unreal's yaw is clockwise from east.
    yaw = said["sun_azimuth_deg"] + 90.0
    pitch = -said["sun_elevation_deg"]
    sun.set_actor_rotation(unreal.Rotator(roll=0.0, pitch=pitch, yaw=yaw), False)
    lux = SUN_LUX * said["sun_strength"] / CLEAR_SUN if said["sun"] else 0.0
    light.set_editor_property("intensity", lux)
    light.set_editor_property("light_source_angle", said["sun_angle_deg"])
    light.set_light_color(unreal.LinearColor(*said["sun_color"], 1.0))
    capture.set_editor_property("intensity", said["ambient_strength"])
    settings.set_editor_property("auto_exposure_bias", said["exposure"])
    settings.set_editor_property("white_temp", said.get("white_balance_k", 6500.0))

    fog = one(unreal.ExponentialHeightFog, "ExponentialHeightFog")
    haze = fog.get_component_by_class(unreal.ExponentialHeightFogComponent)
    # Unreal lets through two to the power of a tenth of its density for each metre, less
    # than one; and the environment e to that of its own. No thinner higher up, either.
    haze.set_editor_property("fog_density", 10.0 * said["fog_density"] / math.log(2.0))
    haze.set_editor_property("fog_height_falloff", 0.001)
    haze.set_editor_property("fog_inscattering_luminance", unreal.LinearColor(*said["fog_color"], 1.0))
    if said.get("fog") == "volume":
        haze.set_editor_property("enable_volumetric_fog", True)
        ahead = said.get("fog_anisotropy", 0.5)
        haze.set_editor_property("volumetric_fog_scattering_distribution", ahead)
    for actor in (sun, fog):
        actor.set_editor_property("tags", [unreal.Name(DOME)])
    seen = sky_picture(said["skybox"], "T_Sky")
    lit = sky_picture(said.get("hdri"), "T_SkyLight")
    by = said["rotation_deg"]
    if lit is not None:
        by = said.get("hdri_rotation_deg", by)
    if seen is not None or lit is not None:
        capture.set_editor_property("real_time_capture", False)
        capture.set_editor_property("source_type", unreal.SkyLightSourceType.SLS_SPECIFIED_CUBEMAP)
        capture.set_editor_property("cubemap", lit or seen)
        capture.set_editor_property("source_cubemap_angle", by)
    if seen is not None:
        surround(said, seen)


def sky_picture(file, called):
    """A picture of a sky as a cube of Unreal's, or `None` if there is none."""
    if not file:
        return None
    path = os.path.join(os.path.dirname(ENVIRONMENT), file)
    folder = "/Game/%s/Static/Sky" % os.environ["ROADGEN_PACKAGE"]
    task = unreal.AssetImportTask()
    for name, value in {
        "filename": path,
        "destination_path": folder,
        "destination_name": called,
        "automated": True,
        "replace_existing": True,
        "save": True,
    }.items():
        task.set_editor_property(name, value)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    cube = unreal.EditorAssetLibrary.load_asset(folder + "/" + called)
    if not isinstance(cube, unreal.TextureCube):
        say("%s did not come in as a sky; the atmosphere stays" % path)
        return None
    return cube


def surround(said, cube):
    """The picture of a sky on a dome behind everything."""
    folder = "/Game/%s/Static/Sky" % os.environ["ROADGEN_PACKAGE"]
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    assets, library = unreal.EditorAssetLibrary, unreal.MaterialEditingLibrary
    if assets.does_asset_exist(folder + "/M_Sky"):
        material = assets.load_asset(folder + "/M_Sky")
        library.delete_all_material_expressions(material)
    else:
        material = tools.create_asset("M_Sky", folder, unreal.Material, unreal.MaterialFactoryNew())
    material.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    material.set_editor_property("two_sided", True)
    material.set_editor_property("is_sky", True)

    def node(cls, **settings):
        made = library.create_material_expression(material, cls)
        for name, value in settings.items():
            made.set_editor_property(name, value)
        return made

    # The way one looks, turned back by how far the sky is turned, is the place in it.
    looking = node(unreal.MaterialExpressionCameraVectorWS)
    away = node(unreal.MaterialExpressionMultiply, const_b=-1.0)
    library.connect_material_expressions(looking, "", away, "A")
    turned = node(unreal.MaterialExpressionRotateAboutAxis, period=360.0)
    axis = node(
        unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0.0, 0.0, 1.0, 1.0)
    )
    angle = node(unreal.MaterialExpressionConstant, r=-said["rotation_deg"])
    origin = node(
        unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(0.0, 0.0, 0.0, 1.0)
    )
    library.connect_material_expressions(axis, "", turned, "NormalizedRotationAxis")
    library.connect_material_expressions(angle, "", turned, "RotationAngle")
    library.connect_material_expressions(origin, "", turned, "PivotPoint")
    library.connect_material_expressions(away, "", turned, "Position")
    # What turns a point gives how far it moved, and not where to.
    where = node(unreal.MaterialExpressionAdd)
    library.connect_material_expressions(away, "", where, "A")
    library.connect_material_expressions(turned, "", where, "B")
    picture = node(unreal.MaterialExpressionTextureSample, texture=cube)
    library.connect_material_expressions(where, "", picture, "UVs")
    bright = node(unreal.MaterialExpressionMultiply, const_b=said["background_strength"])
    library.connect_material_expressions(picture, "RGB", bright, "A")
    library.connect_material_property(bright, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    library.recompile_material(material)
    assets.save_loaded_asset(material)

    dome = actors.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0, 0, 0))
    dome.set_actor_label(DOME, False)
    dome.set_editor_property("tags", [unreal.Name(DOME)])
    component = dome.get_component_by_class(unreal.StaticMeshComponent)
    component.set_static_mesh(assets.load_asset("/Engine/BasicShapes/Sphere"))
    # A metre across as it comes, and here ten kilometres.
    dome.set_actor_scale3d(unreal.Vector(10000.0, 10000.0, 10000.0))
    component.set_material(0, material)
    component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    component.set_editor_property("cast_shadow", False)


if SKY == "weather":
    weather_sky()
else:
    daylight_sky()
say("%s sky" % SKY)
say("saved %s" % unreal.EditorLoadingAndSavingUtils.save_current_level())
