"""As much of Unreal's Python as the scripts that place a package use, to run them
without it: assets by their paths, meshes with slots, actors with components, and the
graph of a material as its nodes. It says what the scripts ask for, and nothing of what
Unreal would make of it."""

import types


class Thing:
    def __init__(self, name="", **settings):
        self.name, self.settings = name, dict(settings)

    def get_editor_property(self, name):
        return self.settings[name]

    def set_editor_property(self, name, value):
        self.settings[name] = value

    def get_name(self):
        return self.name


class Mesh(Thing):
    def __init__(self, name, slots):
        held = [
            Thing(material_slot_name=s, imported_material_slot_name=s, material_interface=None)
            for s in slots
        ]
        super().__init__(name, static_materials=held, body_setup=Thing())
        self.materials, self.levels = {}, {}

    def get_editor_property(self, name):
        # As Unreal gives an array of structs: copies, which change nothing until set back.
        if name == "static_materials":
            return [Thing(slot.name, **slot.settings) for slot in self.settings[name]]
        return super().get_editor_property(name)

    def set_material(self, index, material):
        slot = self.settings["static_materials"][index]
        self.materials[slot.settings["material_slot_name"]] = material
        slot.settings["material_interface"] = material


class Actor(Thing):
    def __init__(self, kind, location):
        super().__init__()
        self.kind, self.location, self.label, self.parts = kind, location, "", []
        self.tags = []

    def set_editor_property(self, name, value):
        super().set_editor_property(name, value)
        if name == "tags":
            self.tags = value

    def get_class(self):
        return Thing(self.kind.__name__)

    def get_component_by_class(self, cls):
        [found] = self.get_components_by_class(cls) or [None]
        if found is None:
            found = cls(cls, None)
            self.parts.append(found)
        return found

    def get_components_by_class(self, cls):
        return [part for part in self.parts if isinstance(part, cls)]

    def get_actor_label(self):
        return self.label

    def set_static_mesh(self, mesh):
        self.settings["static_mesh"] = mesh

    def set_material(self, index, material):
        self.settings.setdefault("materials", {})[index] = material

    def set_actor_label(self, label, _):
        self.label = label

    def set_actor_location(self, location, *_):
        self.location = location

    def __getattr__(self, name):
        if name.startswith("set_"):
            return lambda *held: self.settings.__setitem__(name[4:], held[0])
        raise AttributeError(name)


# The values of Unreal's enumerations that there are to use, each its own name here.
WORDS = {
    "BlendMode": "BLEND_OPAQUE BLEND_MASKED BLEND_TRANSLUCENT",
    "CollisionTraceFlag": "CTF_USE_COMPLEX_AS_SIMPLE CTF_USE_SIMPLE_AND_COMPLEX",
    "ComponentMobility": "STATIC MOVABLE",
    "MaterialProperty": "MP_BASE_COLOR MP_ROUGHNESS MP_METALLIC MP_EMISSIVE_COLOR MP_NORMAL"
    " MP_OPACITY MP_OPACITY_MASK",
    "MaterialSamplerType": "SAMPLERTYPE_COLOR SAMPLERTYPE_LINEAR_COLOR SAMPLERTYPE_NORMAL",
    "AutoExposureMethod": "AEM_HISTOGRAM",
    "CollisionEnabled": "NO_COLLISION",
    "MaterialShadingModel": "MSM_UNLIT",
    "SkyLightSourceType": "SLS_CAPTURED_SCENE SLS_SPECIFIED_CUBEMAP",
    "TextureCompressionSettings": "TC_NORMALMAP",
    "TranslucencyLightingMode": "TLM_SURFACE_PER_PIXEL_LIGHTING",
    "TrafficSignState": "STOP_SIGN YIELD_SIGN",
}


def editor(meshes):
    """The module, in an editor that has imported these meshes: `{path: slots}`."""
    unreal = types.ModuleType("unreal")
    held = {path: Mesh(path.rsplit("/", 1)[-1], slots) for path, slots in meshes.items()}
    actors, said = [], []
    unreal.held, unreal.actors, unreal.said = held, actors, said
    unreal.log_warning = said.append
    unreal.Vector = lambda x=0.0, y=0.0, z=0.0: types.SimpleNamespace(x=x, y=y, z=z)
    unreal.Rotator = lambda roll=0.0, pitch=0.0, yaw=0.0: (roll, pitch, yaw)
    unreal.LinearColor = lambda *rgba: rgba
    unreal.Name = str
    for name, words in WORDS.items():
        held_by = {word: word for word in words.split()}
        setattr(unreal, name, types.SimpleNamespace(**held_by))
    for name in "Material MaterialInstanceConstant Texture2D TrafficSignBase".split():
        setattr(unreal, name, type(name, (Thing,), {}))
    nodes = "Constant Constant3Vector Multiply Add TextureSample TextureCoordinate"
    for name in (nodes + " CameraVectorWS RotateAboutAxis").split():
        setattr(unreal, "MaterialExpression" + name, type(name, (Thing,), {}))
    unreal.TextureCube = type("TextureCube", (unreal.Texture2D,), {})
    unreal.Actor = type("Actor", (), {})
    unreal.StaticMeshActor = type("StaticMeshActor", (), {})
    for name in "SkyAtmosphere ExponentialHeightFog DirectionalLight SkyLight".split():
        setattr(unreal, name, type(name, (), {}))
        setattr(unreal, name + "Component", type(name + "Component", (Actor,), {}))
    unreal.PostProcessVolume = type("PostProcessVolume", (), {})
    unreal.SceneComponent = type("SceneComponent", (Actor,), {})
    unreal.StaticMeshComponent = type("StaticMeshComponent", (Actor,), {})
    unreal.MaterialFactoryNew = unreal.MaterialInstanceConstantFactoryNew = Thing
    unreal.AssetImportTask = Thing

    class Assets:
        does_asset_exist = staticmethod(lambda path: path in held)
        load_asset = staticmethod(lambda path: held.get(path))
        save_loaded_asset = staticmethod(lambda asset, only_if_is_dirty=True: True)

    class Tools:
        @staticmethod
        def create_asset(name, folder, cls, factory):
            made = held["%s/%s" % (folder, name)] = cls(name)
            made.wired = {}
            return made

        @staticmethod
        def import_asset_tasks(tasks):
            for task in tasks:
                about = task.settings
                path = "%s/%s" % (about["destination_path"], about["destination_name"])
                cls = unreal.TextureCube if about["filename"].endswith(".hdr") else unreal.Texture2D
                with open(about["filename"], "rb") as file:
                    held[path] = cls(about["destination_name"], data=file.read())

    class Library:
        @staticmethod
        def create_material_expression(material, cls):
            node = cls()
            node.wired = {}
            return node

        @staticmethod
        def connect_material_expressions(node, output, other, into):
            other.wired[into] = (node, output)

        @staticmethod
        def connect_material_property(node, output, name):
            Library.last[name] = (node, output)

        last = {}

        @staticmethod
        def recompile_material(material):
            material.wired, Library.last = Library.last, {}

        @staticmethod
        def delete_all_material_expressions(material):
            material.wired = {}

        @staticmethod
        def set_material_instance_parent(instance, parent):
            instance.parent = parent

        @staticmethod
        def set_material_instance_vector_parameter_value(instance, name, value):
            instance.settings[name] = value

        set_material_instance_scalar_parameter_value = set_material_instance_vector_parameter_value
        update_material_instance = staticmethod(lambda instance: None)

    class Actors:
        get_all_level_actors = staticmethod(lambda: list(actors))
        destroy_actor = staticmethod(actors.remove)

        @staticmethod
        def spawn_actor_from_class(cls, location, rotation=None):
            actors.append(Actor(cls, location))
            actors[-1].settings["settings"] = Thing()
            return actors[-1]

    class Meshes:
        @staticmethod
        def set_lod_from_static_mesh(mesh, index, source, level, reuse):
            mesh.levels[index] = source
            return index

    class Subobjects:
        k2_gather_subobject_data_for_instance = staticmethod(lambda actor: [actor])

        @staticmethod
        def add_new_subobject(params):
            part = params.new_class(params.new_class, None)
            params.parent_handle.parts.append(part)
            return part, ""

    unreal.EditorActorSubsystem, unreal.StaticMeshEditorSubsystem = Actors, Meshes
    unreal.SubobjectDataSubsystem = Subobjects
    unreal.get_editor_subsystem = unreal.get_engine_subsystem = lambda cls: cls
    unreal.AddNewSubobjectParams = lambda **held: types.SimpleNamespace(**held)
    unreal.SubobjectDataBlueprintFunctionLibrary = types.SimpleNamespace(
        is_handle_valid=lambda handle: True, get_data=lambda handle: handle, get_object=lambda d: d
    )
    unreal.EditorAssetLibrary, unreal.MaterialEditingLibrary = Assets, Library
    unreal.AssetToolsHelpers = types.SimpleNamespace(get_asset_tools=lambda: Tools)
    unreal.EditorLoadingAndSavingUtils = types.SimpleNamespace(
        load_map=lambda level: None, save_current_level=lambda: True
    )
    return unreal
