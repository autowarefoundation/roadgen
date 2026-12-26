"""Runs inside Unreal's Python, not yours: `roadgen.carla_furniture()` hands it to
the editor with `-run=pythonscript`. It places one imported map's traffic lights
and signs in its level and saves it. Everything it reads comes in through the
environment; what it places comes from the package's `furniture.manifest`.
"""

import json
import math
import os

import unreal  # only exists inside the editor

LEVEL = os.environ["ROADGEN_LEVEL"]
PACKAGE = os.environ["ROADGEN_PACKAGE"]
MAP = os.environ["ROADGEN_MAP"]
MANIFEST = os.environ["ROADGEN_FURNITURE"]

#: CARLA's own traffic light material: the one with the `Emissive Color` and
#: `Emissive Intensity` parameters `ADigitalTwinsTrafficLight` drives, and a name
#: holding `TrafficLight`, which is how it finds them.
LAMP_PARENT = "/Game/Carla/Static/TrafficLight/00_GenericComponents/M_TrafficLights"
#: What each lamp's instance is set to. The light sorts its three by green: the
#: greenest is green, the least green is red, and the third is amber.
LAMP_COLOURS = {
    "red": (1.0, 0.05, 0.05),
    "amber": (1.0, 0.5, 0.0),
    "green": (0.1, 1.0, 0.3),
}
#: The actor tag everything placed here carries, so a second run can find the
#: first run's work and take it down before placing again.
TAG = "roadgen.furniture"
#: A tunnel lamp: a light of this many candelas, a white LED's colour, reaching as
#: far as the next lamp along. Movable, as nothing in CARLA's maps is baked, and
#: casting no shadow, which a row of them would pay for and not show.
LAMP_CANDELAS = 3000.0
LAMP_REACH = 25.0
LAMP_COLOUR = (255, 244, 229)


def say(message):
    unreal.log_warning("roadgen-furniture: %s" % message)


with open(MANIFEST) as handle:
    manifest = json.load(handle)

unreal.EditorLoadingAndSavingUtils.load_map(LEVEL)
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
assets = unreal.EditorAssetLibrary

# Take down what an earlier run placed.
removed = 0
for actor in actors.get_all_level_actors():
    if any(str(tag) == TAG for tag in actor.tags):
        actors.destroy_actor(actor)
        removed += 1
if removed:
    say("removed %d actors from an earlier run" % removed)


def to_unreal(position, heading):
    """roadgen's metres, right-handed and z up, to Unreal's centimetres, left-handed.

    The one flip: Unreal negates y, so a heading anticlockwise from east becomes a
    yaw clockwise from it.
    """
    x, y, z = position
    location = unreal.Vector(x * 100.0, -y * 100.0, z * 100.0)
    rotation = unreal.Rotator(roll=0.0, pitch=0.0, yaw=-math.degrees(heading))
    return location, rotation


def lamp_materials():
    """Three instances of CARLA's light material, one per lamp, made once and kept
    in the package beside the meshes they go on."""
    if not assets.does_asset_exist(LAMP_PARENT):
        say("no %s in this CARLA; the lamps keep their flat colours and will not switch" % LAMP_PARENT)
        return {}
    parent = assets.load_asset(LAMP_PARENT)
    folder = "/Game/%s/Static/TrafficLight/%s_Lamps" % (PACKAGE, MAP)
    library = unreal.MaterialEditingLibrary
    instances = {}
    for lamp, (red, green, blue) in LAMP_COLOURS.items():
        name = "MI_TrafficLight_%s" % lamp.capitalize()
        path = "%s/%s" % (folder, name)
        if assets.does_asset_exist(path):
            instance = assets.load_asset(path)
        else:
            instance = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
                name, folder, unreal.MaterialInstanceConstant, unreal.MaterialInstanceConstantFactoryNew()
            )
            if instance is None:
                say("could not create %s" % path)
                continue
            library.set_material_instance_parent(instance, parent)
        library.set_material_instance_vector_parameter_value(
            instance, "Emissive Color", unreal.LinearColor(red, green, blue, 1.0)
        )
        library.set_material_instance_scalar_parameter_value(instance, "Emissive Intensity", 0.0)
        library.update_material_instance(instance)
        assets.save_loaded_asset(instance)
        instances[lamp] = instance
    return instances


def picture(entry, channel, kind):
    """A picture of the package as a texture: `kind` is `color`, `normal` or `numbers`,
    which one file may be more than one of."""
    path = os.path.join(os.path.dirname(MANIFEST), entry[channel].split("#")[0])
    name = "T_%s_%s" % (os.path.splitext(os.path.basename(path))[0], kind)
    if name not in textures:
        task = unreal.AssetImportTask()
        for setting, value in {
            "filename": path,
            "destination_path": MATERIALS,
            "destination_name": name,
            "automated": True,
            "replace_existing": True,
            "save": False,
        }.items():
            task.set_editor_property(setting, value)
        unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
        texture = assets.load_asset("%s/%s" % (MATERIALS, name))
        if texture is None:
            say("could not import %s" % path)
        else:
            texture.set_editor_property("srgb", kind == "color")
            if kind == "normal":
                texture.set_editor_property(
                    "compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP
                )
                # glTF's normals have green up the picture, Unreal's down it.
                texture.set_editor_property("flip_green_channel", True)
            assets.save_loaded_asset(texture)
        textures[name] = texture
    return textures[name]


def make_material(entry):
    """One of the models' surfaces as a material of Unreal's own.

    FBX has a colour and a shininess for a surface and no more; the package says all
    that the model's file does, and this makes it of that: each number a constant, and
    each picture a sample multiplied by it, as glTF has them.
    """
    library = unreal.MaterialEditingLibrary
    path = "%s/%s" % (MATERIALS, entry["name"])
    if assets.does_asset_exist(path):
        material = assets.load_asset(path)
        library.delete_all_material_expressions(material)
    else:
        material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
            entry["name"], MATERIALS, unreal.Material, unreal.MaterialFactoryNew()
        )
    if material is None:
        say("could not create %s" % path)
        return None
    modes = {"opaque": "BLEND_OPAQUE", "mask": "BLEND_MASKED", "blend": "BLEND_TRANSLUCENT"}
    modes["add"] = "BLEND_ADDITIVE"
    blend = getattr(unreal.BlendMode, modes[entry["blend"]])
    material.set_editor_property("blend_mode", blend)
    material.set_editor_property("opacity_mask_clip_value", entry["cutoff"])
    if entry["blend"] in ("blend", "add"):
        # Lit as what it is on is, and not as smoke.
        material.set_editor_property(
            "translucency_lighting_mode",
            unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING,
        )
    material.set_editor_property("two_sided", entry["two_sided"])

    def node(cls, **settings):
        made = library.create_material_expression(material, cls)
        for name, value in settings.items():
            made.set_editor_property(name, value)
        return made

    def sample(channel, kind, sampler):
        texture = picture(entry, channel, kind) if channel in entry else None
        if texture is None:
            return None
        made = node(
            unreal.MaterialExpressionTextureSample,
            texture=texture,
            sampler_type=getattr(unreal.MaterialSamplerType, sampler),
        )
        if place is not None:
            library.connect_material_expressions(place, "", made, "UVs")
        return made

    def scaled(value, texture, output):
        """A number or a colour, times what a picture says; the node and its output."""
        if isinstance(value, list):
            color = unreal.LinearColor(value[0], value[1], value[2], 1.0)
            held = node(unreal.MaterialExpressionConstant3Vector, constant=color)
        else:
            held = node(unreal.MaterialExpressionConstant, r=value)
        if texture is None:
            return held
        product = node(unreal.MaterialExpressionMultiply)
        library.connect_material_expressions(texture, output, product, "A")
        library.connect_material_expressions(held, "", product, "B")
        return product

    place = None
    if entry["tiling"] != 1.0:
        tiling = {"u_tiling": entry["tiling"], "v_tiling": entry["tiling"]}
        place = node(unreal.MaterialExpressionTextureCoordinate, **tiling)

    def alone(channel):
        """The picture of one number by itself, and which of its colours it is in."""
        output = entry.get(channel, "").rpartition("#")[2].upper()
        held = sample(channel, "numbers", "SAMPLERTYPE_LINEAR_COLOR")
        return held, output if output in ("G", "B", "A") else "R"

    base = sample("base", "color", "SAMPLERTYPE_COLOR")
    surface = sample("surface", "numbers", "SAMPLERTYPE_LINEAR_COLOR")
    rough, metal = (surface, "G"), (surface, "B")
    if surface is None:
        rough, metal = alone("rough"), alone("metal")
    light = sample("light", "color", "SAMPLERTYPE_COLOR")
    normal = sample("normal", "normal", "SAMPLERTYPE_NORMAL")
    wanted = [
        ("MP_BASE_COLOR", entry["color"], base, "RGB"),
        ("MP_ROUGHNESS", entry["roughness"], *rough),
        ("MP_METALLIC", entry["metallic"], *metal),
    ]
    if any(entry["emission"]):
        wanted.append(("MP_EMISSIVE_COLOR", entry["emission"], light, "RGB"))
    if entry["blend"] == "mask":
        wanted.append(("MP_OPACITY_MASK", entry["opacity"], base, "A"))
    elif entry["blend"] in ("blend", "add"):
        wanted.append(("MP_OPACITY", entry["opacity"], base, "A"))
    for kind, value, texture, output in wanted:
        held = scaled(value, texture, output)
        if kind.startswith("MP_OPACITY") and "cover" in entry:
            cover, output = alone("cover")
            if cover is not None:
                product = node(unreal.MaterialExpressionMultiply)
                library.connect_material_expressions(held, "", product, "A")
                library.connect_material_expressions(cover, output, product, "B")
                held = product
        library.connect_material_property(held, "", getattr(unreal.MaterialProperty, kind))
    if normal is not None:
        library.connect_material_property(normal, "RGB", unreal.MaterialProperty.MP_NORMAL)
    library.recompile_material(material)
    assets.save_loaded_asset(material)
    return material


def dress(mesh, wanted, component=None):
    """Puts materials on the mesh's slots, found by the names the package gave them; or
    on those of one `component` that is of the mesh, and no other's."""
    changed = False
    for index, slot in enumerate(mesh.get_editor_property("static_materials")):
        for name in ("material_slot_name", "imported_material_slot_name"):
            material = wanted.get(str(slot.get_editor_property(name)))
            if material is not None:
                (component or mesh).set_material(index, material)
                changed = True
                break
    return changed


def name_lamp_slots(mesh, lamp_materials):
    """Calls the slots that wear a lamp `led_0`, `led_1` and so on.

    Two CARLAs find a light's lamps two ways. One looks for materials whose name holds
    `TrafficLight`, which the lamps' instances are called. The other drives only the slots
    named as the Traffic Light Tool names its lamps, `led_<i>`, and leaves a light whose
    mesh has none dark however its state changes. The slot's name is only what Unreal
    calls it; the name it was imported under stays, and is what `dress` finds it by again.
    """
    lamps = list(lamp_materials)
    slots = mesh.get_editor_property("static_materials")
    renamed = 0
    for index in range(len(slots)):
        # A struct read out of an Unreal array is a copy: changed, it goes back in.
        slot = slots[index]
        material = slot.get_editor_property("material_interface")
        if material is None or not any(material == lamp for lamp in lamps):
            continue
        slot.set_editor_property("material_slot_name", unreal.Name("led_%d" % renamed))
        slots[index] = slot
        renamed += 1
    if renamed:
        mesh.set_editor_property("static_materials", slots)
    return renamed


def put_levels(mesh, paths):
    """Has the mesh be drawn as others from farther off, at the distances Unreal works
    out. Its own is still what a LiDAR meets."""
    editor = unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem)
    for index, path in enumerate(paths, 1):
        level = assets.load_asset(path) if assets.does_asset_exist(path) else None
        if level is None:
            say("no mesh at %s" % path)
            return
        dress(level, paints)
        if editor.set_lod_from_static_mesh(mesh, index, level, 0, True) < 0:
            say("could not put %s on %s" % (path, mesh.get_name()))
            return


def collide_by_triangles(mesh):
    """A post collides as the shape it is, not as its convex hull.

    The importer's auto-generated collision is a convex hull, and the hull of a
    pole with a mast arm is a wedge filling the whole space under the arm — a
    wall across the lane for any vehicle to hit. CARLA's own importer sets
    complex-as-simple on a map's meshes for the same reason; a prop has to be
    told here.
    """
    try:
        body = mesh.get_editor_property("body_setup")
        body.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
        return True
    except Exception as error:  # noqa: BLE001 - whatever the editor raises
        say("could not set complex collision on %s (%s); removing its simple collision instead" % (mesh.get_name(), error))
        try:
            unreal.get_editor_subsystem(unreal.StaticMeshEditorSubsystem).remove_collisions(mesh)
            return True
        except Exception as fallback:  # noqa: BLE001
            say("could not remove collision from %s either (%s)" % (mesh.get_name(), fallback))
            return False


def collide_as_solids(mesh):
    """What drives runs into the solids that came with the mesh, and what is measured
    meets its triangles."""
    body = mesh.get_editor_property("body_setup")
    flag = unreal.CollisionTraceFlag.CTF_USE_SIMPLE_AND_COMPLEX
    body.set_editor_property("collision_trace_flag", flag)
    return True


def prepare(asset, slots, entry=None):
    """Loads a prop's mesh and readies it: what it collides as, what it is drawn as from
    farther off, and the materials of its slots. Returns the mesh or None."""
    entry = entry or {}
    mesh = assets.load_asset(asset) if assets.does_asset_exist(asset) else None
    if mesh is None:
        say("no mesh at %s" % asset)
        return None
    collide = collide_as_solids if entry.get("solids") else collide_by_triangles
    prepared = not entry.get("picture") and collide(mesh)
    prepared = dress(mesh, {**slots, **looks.get(entry.get("name"), {})}) or prepared
    if entry.get("levels"):
        put_levels(mesh, entry["levels"])
        prepared = True
    if prepared:
        assets.save_loaded_asset(mesh)
    return mesh


def add_component(actor, cls):
    """Adds a component of `cls` to a placed actor, the way the editor's own "Add
    Component" does it, and returns it. The first one added becomes the root."""
    subsystem = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    library = unreal.SubobjectDataBlueprintFunctionLibrary
    handles = subsystem.k2_gather_subobject_data_for_instance(actor)
    params = unreal.AddNewSubobjectParams(
        parent_handle=handles[0],
        new_class=cls,
        blueprint_context=None,
        skip_mark_blueprint_modified=False,
        conform_transform_to_parent=True,
    )
    handle, reason = subsystem.add_new_subobject(params)
    if not library.is_handle_valid(handle):
        raise RuntimeError("could not add %s to %s: %s" % (cls.get_name(), actor.get_actor_label(), reason))
    return library.get_object(library.get_data(handle))


def stand(mesh, label, position, heading, lift=0.0, about=(), picture=False, names=()):
    """Spawns an actor holding `mesh` with its foot at `position`, facing `heading`.

    Not a StaticMeshActor. CARLA's `ApplyLaneIdsFromMapLogic` rebuilds the actor it
    adopts by copying each mesh component's *relative* transform onto a new actor
    that already has the old one's location and rotation — right for a mesh that
    is a child of a scene root, and a double placement for a StaticMeshActor,
    whose mesh is its root and whose relative transform is therefore the world
    one. So the actor is a bare one with a scene root at `position` and the mesh
    a child of it at the origin.

    `lift` moves the *actor* down by that much and the mesh back up, leaving the
    geometry where it was: a post lifted a metre is outside the fifty centimetres
    CARLA searches around a signal, so the lamps beside it are what it finds.

    A `picture` is one laid on something, which is all there is to run into.

    `about` is what the actor is of the IR, `(kind, id)` of each, which it carries as tags:
    `roadgen.asset=…` and `roadgen.element=…`. `names` are more tags, by which CARLA may
    look the actor up.
    """
    location, rotation = to_unreal(position, heading)
    location.z -= lift * 100.0
    actor = actors.spawn_actor_from_class(unreal.Actor, location, rotation)
    if actor is None:
        say("could not spawn %s" % label)
        return None
    actor.set_actor_label(label, False)
    root = add_component(actor, unreal.SceneComponent)
    root.set_mobility(unreal.ComponentMobility.STATIC)
    actor.set_actor_location(location, False, False)
    actor.set_actor_rotation(rotation, False)
    component = add_component(actor, unreal.StaticMeshComponent)
    component.set_mobility(unreal.ComponentMobility.MOVABLE)
    component.set_static_mesh(mesh)
    component.set_relative_location(unreal.Vector(0.0, 0.0, lift * 100.0), False, False)
    component.set_relative_rotation(unreal.Rotator(0.0, 0.0, 0.0), False, False)
    component.set_mobility(unreal.ComponentMobility.STATIC)
    if picture:
        # On the road and not of it: nothing meets it, and it casts nothing.
        component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
        component.set_editor_property("cast_shadow", False)
    words = [TAG] + ["roadgen.%s=%s" % held for held in about] + list(names)
    actor.set_editor_property("tags", [unreal.Name(word) for word in words])
    return actor


def place(entry, kind, lamps):
    """Spawns one prop where its entry says, and returns the actor or None."""
    if not entry["asset"]:
        # Part of a model that stands as another entry's: several signs, one post.
        return None
    mesh = prepare(entry["asset"], paints, entry)
    if mesh is None:
        return None
    about = [("element", entry["object"])]
    if "model" in entry:
        about.append(("asset", entry["model"]))
    where = entry["position"], entry["heading"]
    # A light somebody modelled without lamps stands, and does not switch.
    if kind == "light" and "lamps_asset" in entry:
        lamp_mesh = prepare(entry["lamps_asset"], lamps)
        if lamp_mesh is None:
            return None
        named = name_lamp_slots(lamp_mesh, lamps.values())
        if named:
            # Changed through Python, the mesh is not marked as changed: saved anyway.
            assets.save_loaded_asset(lamp_mesh, False)
            say("called %d lamp slots of %s led_*" % (named, lamp_mesh.get_name()))
        # The map's logic names the light by the post's name, and a CARLA that looks for
        # the light by a tag of that name before its label, or by the label alone (an
        # editor's), takes the actor it finds for the light and drives its lamps. The tag
        # is on the lamps, which are the ones to drive: by the label it found the post.
        label = entry["name"] + "_Lamps"
        if stand(lamp_mesh, label, *where, about=about, names=[entry["name"]]) is None:
            return None
    return stand(mesh, entry["name"], *where, lift=1.0 if kind == "light" else 0.0, about=about)


def mark(entry):
    """Stands CARLA's own sign actor, in the sign's state, at the sign.

    `ATrafficLightManager::SpawnSignals` looks for an `ATrafficSignBase` within
    five metres of each signal whose state matches the signal's type, and hangs its
    sign component on the one it finds instead of spawning a blueprint. A bare one
    at the post is enough.
    """
    state = entry.get("carla_state")
    if not state:
        return False
    try:
        cls = unreal.TrafficSignBase
        value = getattr(unreal.TrafficSignState, state)
    except AttributeError as error:
        say("this CARLA has no %s; %s keeps the plate CARLA spawns beside it (%s)" % (state, entry["name"], error))
        return False
    location, rotation = to_unreal(entry["position"], entry["heading"])
    marker = actors.spawn_actor_from_class(cls, location, rotation)
    if marker is None:
        say("could not spawn a sign marker for %s" % entry["name"])
        return False
    marker.set_traffic_sign_state(value)
    marker.set_actor_label(entry["name"] + "_Marker", False)
    marker.set_editor_property("tags", [unreal.Name(TAG)])
    return True


#: Where the materials of the models' surfaces and their pictures are made.
MATERIALS = "/Game/%s/Static/Materials/%s" % (PACKAGE, MAP)
textures = {}
paints = {entry["name"]: make_material(entry) for entry in manifest.get("materials", [])}
paints = {name: material for name, material in paints.items() if material is not None}
#: What the meshes that are to look otherwise wear in their slots, by the mesh's name.
looks = {
    name: {slot: paints[paint] for slot, paint in slots.items() if paint in paints}
    for name, slots in manifest.get("looks", {}).items()
}
lamps = lamp_materials() if manifest.get("lights") else {}
lamps = {manifest["lamps"][lamp]: material for lamp, material in lamps.items()}
lights = 0
for entry in manifest.get("lights", []):
    if place(entry, "light", lamps) is not None:
        lights += 1
signs = 0
marked = 0
for entry in manifest.get("signs", []):
    actor = place(entry, "sign", lamps)
    if actor is not None or not entry["asset"]:
        signs += 1
        if mark(entry):
            marked += 1

# The town, when it came as props: its meshes are in the map's own coordinates,
# so each stands at the origin. Tagged Buildings by the folder it was imported to.
buildings = 0
for entry in manifest.get("buildings", []):
    mesh = prepare(entry["asset"], {}, entry)
    if mesh is not None and stand(mesh, entry["name"], [0.0, 0.0, 0.0], 0.0) is not None:
        buildings += 1

# The models put on the map, each already turned the way it stands.
models = 0
for entry in manifest.get("assets", []):
    mesh = prepare(entry["asset"], paints, entry)
    if entry.get("picture"):
        stand(mesh, entry["name"], entry["position"], 0.0, picture=True)
        continue
    # What is made where a model meets the ground is the model's.
    about = [("asset", entry["id"].split("join/", 1)[-1])]
    about += [("element", held) for held in entry.get("elements", [])]
    if mesh is None:
        continue
    if stand(mesh, entry["name"], entry["position"], 0.0, about=about) is not None:
        models += 1
if models:
    say("stood %d models" % models)

# The map's own surfaces that are to look otherwise. The importer named each mesh after the
# file and itself; and the material is put on what stands in the level, where CARLA's own
# is, which goes before the mesh's.
dressed = 0
for actor in actors.get_all_level_actors() if looks else ():
    for component in actor.get_components_by_class(unreal.StaticMeshComponent):
        mesh = component.get_editor_property("static_mesh")
        if mesh is None:
            continue
        name = mesh.get_name()
        its = looks.get(name) or looks.get(name[len(MAP) + 1 :])
        if not its:
            continue
        dressed += dress(mesh, its, component)
if looks:
    say("dressed %d meshes" % dressed)

# The lamps of the lit tunnels: lights, not meshes, hung under the ceiling.
hung = 0
for index, entry in enumerate(manifest.get("tunnel_lamps", [])):
    location, rotation = to_unreal(entry["position"], entry["heading"])
    actor = actors.spawn_actor_from_class(unreal.PointLight, location, rotation)
    if actor is None:
        say("could not hang tunnel lamp %d" % index)
        continue
    actor.set_actor_label("%s_TunnelLamp_%d" % (MAP, index), False)
    light = actor.get_component_by_class(unreal.PointLightComponent)
    light.set_mobility(unreal.ComponentMobility.MOVABLE)
    light.set_editor_property("intensity_units", unreal.LightUnits.CANDELAS)
    light.set_editor_property("intensity", LAMP_CANDELAS)
    light.set_editor_property("attenuation_radius", LAMP_REACH * 100.0)
    light.set_editor_property("light_color", unreal.Color(r=LAMP_COLOUR[0], g=LAMP_COLOUR[1], b=LAMP_COLOUR[2], a=255))
    light.set_editor_property("cast_shadows", False)
    actor.set_editor_property("tags", [unreal.Name(TAG)])
    hung += 1
if hung:
    say("hung %d tunnel lamps" % hung)

say("placed %d lights and %d signs (%d signs with a CARLA marker) and %d buildings" % (lights, signs, marked, buildings))
say("saved %s" % unreal.EditorLoadingAndSavingUtils.save_current_level())
