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
#: What lights a level besides the rig, and which the weather does not move.
UNBOUND_LIGHTING = (
    "DirectionalLight",
    "SkyLight",
    "SkyAtmosphere",
    "ExponentialHeightFog",
    "VolumetricCloud",
    "PostProcessVolume",
)


def say(message):
    unreal.log_warning("roadgen-sky: %s" % message)


unreal.EditorLoadingAndSavingUtils.load_map(LEVEL)
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
by_class = {}
for actor in actors.get_all_level_actors():
    by_class.setdefault(actor.get_class().get_name(), []).append(actor)


def one(cls, name):
    """The level's actor of this class, made if there is none."""
    if name in by_class:
        return by_class[name][0]
    actor = actors.spawn_actor_from_class(cls, unreal.Vector(0, 0, 0), unreal.Rotator(0, 0, 0))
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
    volume.set_editor_property("settings", settings)


if SKY == "weather":
    weather_sky()
else:
    daylight_sky()
say("%s sky" % SKY)
say("saved %s" % unreal.EditorLoadingAndSavingUtils.save_current_level())
