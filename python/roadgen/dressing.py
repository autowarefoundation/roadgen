"""A scene as CARLA's package has it: the map and its models, and what the scene wears and
stands under, which the map does not say.

    report = manager.export_carla("Import/")
    for notice in report["notices"]:
        print(notice["code"], notice["about"], notice["message"])

`Map.export_carla` writes the map. This gives it the manager's looks, as materials that the
package's script makes; its overlays, as thin meshes over what they are on; and its
environment, as a `sky.manifest` beside the map. What CARLA's side cannot have is in the
`notices` with the rest of what the package does not carry.
"""

import json
import os
import shutil

from .environment import Environment
from .frames import frame_of
from .scene import _GROUND, _PICTURES

__all__ = ["export"]

#: The settings of `Map.export_carla` that `Map.carla_notices` has too.
_ASKED = (
    "name package buildings use_carla_materials kerb_height verge_width ground_extent furniture"
).split()

# What Unreal reads a picture of a surface from, and one of a sky.
_FORMATS = (".png", ".jpg", ".jpeg", ".tga", ".exr", ".bmp")
_SKIES = (".hdr",)


def export(manager, directory, sky=None, **settings):
    """Writes the package into a folder. `settings` are `Map.export_carla`'s. Returns what
    that does, with the `notices`, and the path of the `sky` if it was written: with True,
    or if nothing is said and the environment is another than the one a manager starts with.
    Without it the level's sky is CARLA's weather, or what the script is asked for."""
    road_map, notices = manager.map, []

    def notice(code, about, message):
        said = {"code": code, "severity": "warning", "about": about, "message": message}
        notices.append(said)

    if manager.behind():
        notice(
            "scene-is-older",
            None,
            "the map was changed after the scene was last updated: the package has the map as "
            "it is, and what is open in Blender does not until `update()`",
        )
    told = {key: held for key, held in settings.items() if key in _ASKED}
    dressing = {
        **_looks(manager, told, notice),
        "overlays": _overlays(manager, notice),
    }
    if any(dressing.values()):
        settings["dressing"] = json.dumps(dressing)
    report = road_map.export_carla(os.fspath(directory), **settings)
    folder = os.path.dirname(report["fbx"])
    path = os.path.join(folder, "sky.manifest")
    if os.path.exists(path):
        os.remove(path)
    environment = manager.environment
    if sky is None:
        sky = environment.to_dict() != Environment.preset("clear").to_dict()
    if sky:
        _write_sky(environment, path, notice)
        report["sky"] = path
    report["notices"] = road_map.carla_notices(**told) + notices
    return report


def _look(look):
    """A look of the manager's as the package takes it."""
    out = {key: look[key] for key in ("color", "roughness", "metallic", "uv_scale") if key in look}
    out["images"] = {kind: held["file"] for kind, held in look["images"].items()}
    return out


def _looks(manager, told, notice):
    """The looks, and which slots of which meshes wear them."""
    from ._roadgen import mesh_materials

    known, wanted = mesh_materials(), manager.looks
    out = {"looks": {}, "slots": {}, "assets": {}}
    for target, look in wanted.items():
        for name, kind in _PICTURES.items():
            if name in look and not look[name].lower().endswith(_FORMATS):
                notice(
                    "picture-format",
                    target if "/" in target else None,
                    "the %s of %s is %s, which Unreal may not read"
                    % (kind, target, os.path.basename(look[name])),
                )
    if not wanted:
        return out
    named = {}
    for mesh in manager.map.meshes(name=told.get("name")):
        kind, elements = mesh.semantic_class, mesh.elements
        named.update({element: named.get(element, False) for element in elements})
        whole = [kind] if kind in wanted else []
        if len(elements) == 1:
            named[elements[0]] = True
            whole += [elements[0]] if elements[0] in wanted else []
        slots = {}
        for slot in mesh.materials:
            targets = [slot] * (slot in wanted) + whole
            if not targets:
                continue
            key = " + ".join(dict.fromkeys([slot, *targets]))
            if key not in out["looks"]:
                look = manager._material(known[slot])
                for target in targets:
                    look = manager._dressed(look, wanted[target])
                out["looks"][key] = _look(look)
            slots[slot] = key
        if slots:
            out["slots"][mesh.name] = slots
    for target in wanted:
        if target.startswith("asset/"):
            changed = manager._dressed({"images": {}}, wanted[target])
            out["assets"][target] = _look(changed)
        elif "/" in target and not named.get(target, False):
            notice(
                "look-of-a-part",
                target,
                "the look of %s is not carried: it is drawn in one mesh with other elements, "
                "and a slot is in one material" % target
                if target in named
                else "nothing of %s is drawn, so nothing wears its look" % target,
            )
    return out


def _overlays(manager, notice):
    out = []
    for name, held in manager.overlays.items():
        if "image" not in held and "emission_image" not in held:
            notice(
                "overlay-without-colour",
                None,
                "the overlay %s only changes how what is under it shines, which a surface "
                "laid over it cannot: it is not carried" % name,
            )
            continue
        look = _look(manager._dressed({"images": {}}, held))
        look["opacity"] = held["opacity"]
        if "image" not in held:
            # What gives light and has no colour of its own.
            look["color"] = [0.0, 0.0, 0.0]
        position = [*held["position"], None][:3]
        out.append(
            {
                "id": name,
                "look": look,
                "position": position,
                "axes": frame_of(held),
                "size": held["size"],
                "reach": held["reach"],
                "classes": held["classes"] or list(_GROUND),
                "elements": held["elements"],
            }
        )
    return out


def _write_sky(environment, path, notice):
    """The environment beside the map, its picture with it, for `carla_sky`."""
    told = {**environment.to_dict(), "sun_color": list(environment.sun_light())}
    for key, called in (("skybox", "sky"), ("hdri", "sky_light")):
        picture, told[key] = told.get(key), None
        if isinstance(picture, str) and picture.lower().endswith(_SKIES):
            folder = os.path.join(os.path.dirname(path), "Textures")
            os.makedirs(folder, exist_ok=True)
            name = called + os.path.splitext(picture)[1].lower()
            shutil.copyfile(picture, os.path.join(folder, name))
            told[key] = "Textures/" + name
        elif picture is not None:
            notice(
                "sky-format",
                None,
                "a picture of the sky is not carried: Unreal makes a sky of an `.hdr` all round, "
                "and not of a cube's faces, a `.blend` or another picture",
            )
    if environment.view_transform != "Standard" or environment.gamma != 1.0:
        notice(
            "view-not-carried",
            None,
            "the view transform and the gamma are Blender's: Unreal has its own tone curve",
        )
    if told["skybox"] is None:
        notice(
            "sky-drawn-by-unreal",
            None,
            "the sky is Unreal's own atmosphere, lit by the environment's sun: its colours "
            "and its clouds are not carried",
        )
    notice(
        "sky-not-the-weathers",
        None,
        "the level is given this sky and this sun instead of CARLA's weather rig, so "
        "`set_weather` moves neither: `carla_sky(weather=True)` puts the rig back",
    )
    with open(path, "w", encoding="utf-8") as file:
        json.dump(told, file, indent=1)
        file.write("\n")
