# A real place, rebuilt

How to have a map drawn by RoadGen, models made elsewhere, and one scene of both that is
fitted to what was measured, a small change at a time.

The roads, their markings, kerbs and land are RoadGen's, generated from the map as ever.
What is one of a kind — a building, a sign, a light's head — is a 3D file from outside:
modelled by hand, by a script, by an AI agent, or reconstructed. This is the join of the
two, and what an agent needs to go round the loop of *look, change, look again*.

```
                    ┌──────────────── Map (Rust): the one source of truth ───────────────┐
 a log, a scan ───▶ │ roads · lanes · rules · ground · assets by ID · looks · sky        │
   roadgen.fitting  └───┬──────────────────┬─────────────────────────────┬───────────────┘
                        │ meshes, by ID,   │ joins                       │ exporters
                        │ digest and tile  │ (integration)               ▼
                        ▼                  ▼                      Lanelet2, OpenDRIVE,
                    SceneManager: tiles, detail, patches          CARLA, point cloud, …
                        │ SceneState ── ScenePatch
                        ▼
                    roadgen.blender: objects, renders, .blend ───▶ roadgen.evaluate
```

`python examples/digital_twin.py out/` does all of it once, on a place it makes up.

| Module | What it is | Needs |
| --- | --- | --- |
| `roadgen.Map` | the map, its meshes, assets, joins and edits | nothing |
| `roadgen.modeling` | small models from Python, as `.glb` | nothing |
| `roadgen.frames` | transforms, cameras, Unreal's axes | nothing |
| `roadgen.environment` | the sky, the sun, the air | nothing |
| `roadgen.lens` | what a real camera's lens does to a picture, there and back | numpy |
| `roadgen.scene` | the scene as data, and what is different in it | nothing (numpy for `arrays`) |
| `roadgen.detail` | what of it is loaded, and how plain | nothing |
| `roadgen.renders` | pictures that are not made twice | numpy |
| `roadgen.blender` | that scene in Blender, and rendered | the `bpy` package, or a `blender` |
| `roadgen.evaluate`, `roadgen.fitting` | numbers from observations, and back | numpy |
| `roadgen.mending` | lights, stop lines and crossings put where a log saw them | numpy |
| `roadgen.sighting` | where on the map things are that were found in pictures | numpy |
| `roadgen.observations`, `roadgen.evaluation` | what a log saw, and a map against all of it | numpy, Pillow for files |
| `roadgen.appearance` | photographs, laid on the scene | numpy, Pillow |
| `roadgen.project` | all of it as a folder | nothing |

## Three ways to have a thing drawn

| | said by | drawn |
| --- | --- | --- |
| Procedural | nothing | by RoadGen |
| Explicit | an asset for an element, `mode="replace"` | by the asset, and not by RoadGen as well |
| Hybrid | `mode="add"`, or an asset for a `component` | by both |

```python
brief = m.brief("object/trafficsign/main_0/end/stop")      # its size, place and class
m.add_asset("stop", "assets/stop.glb", elements=["object/trafficsign/main_0/end/stop"])
m.add_asset("head", "assets/head.glb", elements=[light], component="head")
m.add_asset("house", "assets/house.glb", position=(10, 20, 0), semantic_class="building")
```

A light has a `pole`, an `arm`, a `head` and its `lamps`; a sign a `pole` and a `plate`.
One asset can be for several elements, and several for one. Whatever draws it, the light is
the map's: its lanes, its rule and its stop line are what they were, and the exports that
know no shapes are the same to the byte. The file stays where it is, known by its digest;
the map has its path and its pose. `.glb`, `.gltf` and `.obj` are read by the core;
`blender.convert` makes a `.glb` of what Blender reads, FBX and USD among it.

A model may be several files: a `.gltf` has its buffers and pictures beside it, an `.obj` an
`.mtl` that names pictures of its own. `roadgen.model_files(file)` lists them and says which
are missing. The digest is of all of them, so a picture painted again is another model: the
map says so until `update_asset(id, file=…)` takes it as it is now, and the scene then draws
that asset again. A map from before, with the digest of the one file, is still read.

`version`, `method`, `source` and `observations` say where a model came from, and are kept
with the map; nothing is worked out from them, and how sure anyone is of it is
`set_evidence`'s to say. `m.asset_model(id)` has the model's files, materials, triangles and
bounds.

Roads, land and markings cannot be replaced: they are what everything else is measured from.

## Where a model meets the ground

`attachment=roadgen.Attachment(mode)` says what is done about the gap:

| `mode` | |
| --- | --- |
| `snap_to_surface` | it is moved up or down onto the ground |
| `extend_to_surface` | it stays, and its foot is carried on down |
| `foundation` | it stays, on a block that reaches the ground all round |
| `blend_surface` | it stays, and the ground comes up to it by an apron |
| `project_to_surface` | it is bent to lie on the ground |
| `trim_to_surface` | it stays, and what of it is under the ground is cut off |
| `fill_gap` | it stays, and its open edges, up to `width` over the ground, are carried down |
| `stitch_boundary` | its open edges are joined to the target's, up to `width` away |
| `transition` | a solid is made from its outline here to that of a named place |
| `mark` | nothing: the place has a name others can be joined to |

An apron's rim is made of the ground's own vertices, so there is no crack, and the ground
under it is taken away. The pose that was stated stays in the map: the join is worked out
from it and the ground as they are, so moving either makes it again. A join is a mesh of its
own, `join/asset/…`, with its asset's class and elements. Nothing is united with Booleans,
and no road's geometry is ever changed by one.

### At several places, and to other things

`attachment` takes a list, one for each place, and every one has its own mode, target and
tolerance. A gantry whose beam was measured stays there while each leg finds its own ground:

```python
m.update_asset("gantry", attachment=[
    roadgen.Attachment("extend_to_surface", name="left", anchor=(0, -6, 0)),
    roadgen.Attachment("extend_to_surface", name="right", anchor=(0, 6, 0), target="sidewalk"),
    roadgen.Attachment("mark", name="hung", anchor=(0.2, 0, 6.0)),
])
m.update_asset("sign", attachment=roadgen.Attachment(
    "snap_to_surface", target="asset/gantry#hung", anchor=(-0.05, 0, 0.5)))
```

`target` is a kind of surface — `ground`, `terrain`, `road`, `sidewalk`, `curb`, `building`,
`structure`, `any` — or an ID: of an element, a mesh of the scene, an asset, or a named place
of one, `asset/x#name`. Of surfaces over one another the nearest in height to the anchor is
taken; an ID says which. An asset stands after those it is joined to, and moves when they do.
Two that are joined to each other are refused.

`toward` is the direction the target is in, along the asset's own axes, where that is not
down: `(-1, 0, 0)` for a sign with its back to a wall. Every mode but `stitch_boundary`, which looks all round, works that way.

What moves an asset is done first, then what cuts it, then what fills. It is moved once: a
second attachment that snaps is only held against where it then stands. An asset moves and
does not turn.

### Whether it came out

`m.contacts()` says how each asset stands, and in `anchors` how each attachment came out:
`gap` before, `left` after, and `outcome`, `met`, `unmet`, `no_target` or `no_surface`.
`m.inspect_joins()` measures the meshes as they are drawn and lists what is wrong, each with
its `value`, the `limit` it is past, its `position` and what it is `with`:

| `kind` | `value` |
| --- | --- |
| `missing_target`, `missing_surface` | none: nothing has that ID, or none of it is there |
| `unmet` | metres an attachment is off, past its tolerance |
| `floating`, `gap` | metres under the whole of a foot, or under some of it |
| `penetration` | metres a foot is in the ground |
| `boundary_discontinuity` | metres from the edge of a join to anything |
| `normal_discontinuity` | degrees an apron or a stitched strip turns at its edge |
| `z_fighting` | square metres that lie in a generated face |
| `road_intrusion` | metres over a carriageway, when that is less than `clearance` |
| `overlap` | metres of thickness of what two assets that are not joined have in common |

`evaluate.scene(m)` has them under `assets`, as `faults`.

## Changing the map

```python
m.update_road(road.id, elevation=[(0, 5.0), (40, 5.6), (100, 5.2)], superelevation=[(0, 0.02)])
m.update_lane("lane/main/0", width=[(0, 3.5), (60, 4.2), (100, 3.5)])
m.set_marking_style("lane/main/0", "left", width=0.12, dash=(6, 9), phase=2.0)
m.set_ground_points(points, breaklines=[ridge])
m.update_object(light, setback=0.8); m.remove_road("road/old")
m.add_traffic_light_seen("n1", left, right, 0.4, [road.lane(0)])  # where a camera has it
m.update_object("object/trafficlight/n1", position=(12.0, 3.1, 5.2))
m.issues()                                     # what is wrong with it now, if anything
```

IDs stay. Each edit builds the map again from what it was told and validates it, so
nothing half-changed is ever exported: a lane made wider than the one it runs into is an
error until that is put right too. `element_digests()` compares two moments.

A map read from a file of another format, or from its IR, can be given other assets, looks
and skies. Its roads cannot be edited: such a file has the result, and not what it was asked
to be. `m.construction()` is that — every curve, height, bank, width, junction, rule and
place, as JSON — and `roadgen.read_construction(text)` is the same map again, to go on
editing. A map of Project PLATEAU's city model is an exception: its roads were worked out in
reading it, so they were asked for, and it is edited and kept as a map that was built here. After each
edit its land is brought to the roads and they are given their bridges again; the land as it
was surveyed cannot be changed. `m.roads()`, `m.road(id)` and `m.junction(id)` are what `connect` and the rest
take, for a map whose script is not the one that is running. A `Project` does all this.

`m.snapshot()` and `m.restore(state)` go back to a moment in the same process, with what was
generated by then. They cost next to nothing: what has not changed is shared.

### Only what an edit reaches

`m.fix_ground()` holds the land's grid still. Without it the grid begins at the edge of the
map, and an edit there shifts every point of it.

With it the land is also built in blocks, twelve cells across, cut along lines that never
move. What is in a block is worked out from the roads, breaklines, measured points and
heights that come to it, and the block is kept under a digest of those: an edit makes again
the blocks whose digest is another, however far from it they are, and takes the others as
they were. The land as the IR states it, its validation, the land as it is drawn and the
tiles it is cut into are all kept so.

The roads go by a graph of what each was made from: itself, its lanes and how their lines are
painted, what is worn into it, and for a movement through a junction the roads at its ends,
which say whether it is on a bridge. What is not in the IR as it was is looked up in the
graph, and the roads that depend on it are made again and no others; so are those
through a junction whose middle has moved, since they are turned to or from it. An edit thus
reaches as far as what depends on it does, and not a number of tiles. Whatever else is drawn
is kept by a digest of what it was made from, and a `SceneManager` is told of the meshes that
are different and of no others (`m.meshes_since`).

Where two blocks meet both have the same nodes, worked out from the same lines. The
map after any number of edits is, to the last bit, the map that is told the same from the
start: `tests/python/test_incremental.py` says so of every kind of edit.

`m.timings()` is what the last generation did: `seconds` by stage, and in `kept` how many
`parts` there are of each thing and how many were `made`; `land` is a part of `places`. What is kept is the last
generation's and is shared with its snapshots.

Some land is built whole all the same, in the drawing, in the IR or in both: where
`fix_ground` was not asked for, where ground is dug, heaped or levelled or a river runs, and where a corridor, a
bridge or a tunnel is on the map. It comes out right, and takes as long as it did.

## A picture on a mesh, and no new mesh

```python
m.set_look("road", image="asphalt.png", uv_scale=4.0)       # in place of
m.set_look("lane/main/0", color=(0.05, 0.05, 0.06), roughness=0.4)
m.set_overlay("stain", "oil.png", position=(75, -2), size=(4, 2), heading=0.3)  # on top
```

A look is what a material, a class, an element or an asset is surfaced with. An overlay is
a picture with an alpha, laid on whatever ground is under it, across lanes and tiles:
dirt, a patch, a tyre mark, a crop of a photograph taken straight down. Neither changes a
triangle, and both are `UPDATE_TEXTURE`. They are the map's, as its roads are: Blender
draws them, CARLA's package has them, and they are in the map's own files.
`manager.set_look` and `manager.set_overlay` are the same by another way.

A picture is kept as an asset's file is, by where it is in `asset_root` if it is in there and
by its whole path if not: set `asset_root` first, and a map and its folder can be moved.

Both take a `normal_image`, `roughness_image`, `metallic_image`, `emission_image` and
`opacity_image` beside the `image`. An overlay with a `normal` is laid on what faces that
way, a wall, and not on the ground.

## What the photographs of a drive show

```python
from roadgen.appearance import Observation

look = project.appearance                      # or Appearance(manager, folder)
look.add_ground("crossing", position=(40, 0, 0), size=(20, 20), pixel=0.02)
look.add_wall("shop", position=(30, 10, 3), size=(8, 6), normal=(0, -1, 0))
look.add_asset("asset/kiosk", pixels=1024)     # in the model's own UVs
for camera, file, mask in log:                 # `roadgen.frames.Camera`, with its lens
    look.observe(Observation(camera, file, mask=mask))
look.balance()                                 # one exposure, one white
look.apply()                                   # overlays and looks of the scene
look.report()["crossing"]["channels"]          # {"color": {"observed": 0.83, ...}}
```

A canvas is a picture whose every texel is a point of a mesh. A photograph is projected on
it through the scene, so what is behind a wall is not painted with the wall. Nor is what a
`mask` leaves out, the classes in `exclude` of a `labels` picture, or what a measured
`depth` has something in front of. The best six views of each texel are kept, by how square
on, how near and how far from the picture's edge they are, times the `quality` given:

- They are put together by their `median`, which a car that nobody masked in one of five
  photographs does not change, or by `mean` or `best`: `Appearance(how=)`. `blend` takes the
  fine detail of the best view that agrees with the median, on the mean colour of all that do over half a
  metre round: as sharp as one photograph where poses are a little off, and with no line where
  the next one begins.
- Drives on other days are added to the same canvas. An observation of a name again is in
  place of the first, and `forget(name)` takes it out.
- `balance()` compares photographs where they show the same, and finds what each one's
  light is to be multiplied by. Shadows it does not know of.
- `follow()`, after an edit of the map, lets go of the texels that moved and of no others,
  and says which observations to give again.
- `apply()` writes the pictures of the canvases that changed.

Texels nobody saw are transparent, and the map's own surface is seen there; an asset has
what its model had. `Canvas.states` tells observed from completed from neither.

What takes a model of its own is a function from outside:

```python
def without_cars(observation):                 # before it is laid on
    observation.mask = segment(observation.picture("color"))
    return observation

def inpaint(canvas, maps, states):             # after they are put together
    return {"color": fill(maps["color"], states["color"] == 1), "roughness": ...}

look.prepare.append(without_cars)
look.complete.append(inpaint)
```

What was observed stays as it was observed, whatever `complete` returns, and the rest is
marked as completed. Other channels than colour come from there, or as `images=` of an
observation: `normal` in the camera's frame, `roughness`, `metallic`, `emission`, `opacity`.

## A scene that is kept, and what is different in it

```python
from roadgen import blender
scene = blender.import_map(m, tile_size=100.0)
scene.set_camera("front", intrinsics=K, extrinsics=camera_to_map, size=(1920, 1080))
scene.render("before/")
m.update_asset("house", position=(12, 20, 0))
patch = scene.update()                         # ScenePatch(UPDATE_TRANSFORM=1)
scene.render("after/", cameras=scene.manager.affected_cameras(patch, cameras))
```

A `SceneState` has every object by ID, with the digest of its mesh. A `ScenePatch` is what
is different between two, from one `revision` to another:

`CREATE_OBJECT` `DELETE_OBJECT` `UPDATE_TRANSFORM` `UPDATE_MESH` `REPLACE_ASSET`
`UPDATE_MATERIAL` `UPDATE_TEXTURE` `UPDATE_SEMANTICS` `UPDATE_ENVIRONMENT`

The change is found by comparing results and not by guessing them from the edit: a mesh
whose digest is the same is the same, whatever was edited. `manager.dependencies()` is the
graph of what is made from what, to ask beforehand. An object somebody deleted comes back;
one somebody added is never touched. Every object has its elements, asset, class, instance
number, tile and how it was made as custom properties.

Meshes go to Blender as arrays, or through files named by their digest: never as text.
Assets of one file share one mesh.

### A Blender that stays open

```python
project = Project.open("place/")
session = project.open_blender_session()       # goes on from scene.blend, if there is one
baseline = project.checkpoint()
with project.transaction():
    project.map.update_road("road/a", elevation=heights)
    project.map.update_asset("sign", position=(12, 4, 0))
patch = project.update()
session.apply(patch)
session.render(cameras=project.affected_cameras(patch), quality="preview")
...                                            # and then project.commit(blend=True), or
project.restore(baseline)
session.apply(project.update())
```

The session is a `blender.Scene` in this process when it has `bpy`. Otherwise, or with
`worker=True`, it is a `blender.Worker`: a Blender beside this process with the same `apply`,
`update`, `render` and `save`, which is sent only what is different and is started once.

What can be counted on, in either:

- A patch is applied whole or not at all. When something fails half way — a model that cannot
  be read, no memory — the error is raised and the objects, their meshes, materials, places
  and collections, and the sky, are the ones there were. The next `update` tries again.
- A patch twice is a patch once. One that a later patch has overtaken is refused with
  `StalePatch`, though it be from the very revision the scene is at. When one was missed, the
  next brings the scene to where it leads, by comparing.
- An object keeps its instance number, and has it again if it is removed and comes back: see
  [the numbers in the masks](#the-numbers-in-the-masks).
- The `.blend`, whoever saves it, has the revision, the numbers and what every object is, and
  `blender.open_scene` or another session goes on from there without making it again.
- A worker's Blender that stops is an error in the call it was in. The next call starts
  another with the same scene. What was not saved of somebody's own in it is lost.

Blender's data is for its main thread, and anything else is refused; a `Worker` can be used
from any one thread.

### Tiles

`tile_size` cuts the generated meshes into squares by the triangles' centres: every
triangle is in one tile, and along a border the vertices, their normals and their texture
coordinates are those of the surface before it was cut, on both sides: no light breaks there.
Each mesh has its vertices about a point of its own, so single precision is enough far
from the origin.

`region=(west, south, east, north)` loads part of a map, and comes to what the whole of it
would have there. With tiles, no more land is generated than that needs, and than the ground
needs under the assets that are joined there. That
is so where the ground is fixed (`fix_ground`) and no bridge or tunnel is on the map; the land
is otherwise one triangulation, which is made whole and only cut there. The roads are always
made everywhere, since the ground is as high as they say, which takes a small part of the
time: of a town of 176 km of road, 400 m each way came in 0.34 s and all of it in 1.9 s,
without Blender. An asset that is joined to a road, a lane or an object by its ID has all of it generated.

### What a camera needs of it

A `roadgen.detail.Detail` leaves out of a scene what its cameras do not see, and draws what
is far with fewer triangles:

```python
from roadgen.detail import Detail

manager.detail = Detail(reach=400.0, memory=4e9)
scene.set_camera("front", camera=camera)
scene.update()                     # tiles are loaded and let go as the camera moves

with scene.whole():                # all of it, as it is, to measure or compare
    scene.render("evaluation/")
```

- With `reach`, a tile is loaded if a camera has it in view within that many metres, or if it
  is within `around` metres of one. Without, everything is.
- Things are `original`, `middle`, `low` or `proxy` by their distance, `distances`, for a
  focal length of 1000 pixels. `level="original"` has everything as it is, and any other
  word everything at that one.
- `keep` are the classes that are always as they are, beyond `reach` too where they are in
  view: roads, markings, pavements, kerbs, lights and signs, unless it is told others.
- `triangles` and `memory` are what there is room for. The farthest is brought down first,
  then pictures are halved, then the farthest is left out; `manager.levels.report` says what
  came of it, and `over` if it is still too much. `texture_size` limits pictures from the
  start, but not those of lights, signs and markings. The memory is an estimate: 48 bytes a
  vertex, 100 a triangle, 4 a texel, and a mesh or picture many have once.

An asset's levels are made when they are first wanted, by collapsing edges, and are kept in the
manager's `cache` until they are more than `Detail(cache=…)` bytes. A glTF's materials go with
them whole. A model whose parts are not joined to one another, a tree's leaves, is its box at
`proxy`. Yours are used instead where there are any:
`m.add_asset(…, levels={"middle": "house-1.glb", "low": "house-2.glb"})`. Of generated meshes,
land, buildings and trees have a `middle` and a `low` level, whose open edges are the
original's, so that tiles at two levels meet.

The scene is what is thinned out, and never the map: `manager.whole()` is all of it, and is what
a project saves and compares. `session.apply(project.update())` goes by the project's cameras,
and `scene.update()` by the scene's. An object that is let go and comes back has the number it had.
`Mesh.simplified(share, error)` is there for other uses, and `detail.SpatialIndex` finds what is
near a point or in a region.

On 20 000 assets of five models along 80 km of road, choosing takes 0.05 s with a `reach` of
300 m and 0.2 s for all of it, once the levels are made. Making the three for a model of
490 000 triangles takes 4 s.

### How long it takes

On four cores of a 2.1 GHz Xeon with no graphics card, Blender 5.3.1, an optimised build,
tiles of 100 m, the ground fixed. Each edit is timed from the call to Blender having it; the
first number is to find what is different, the second to change it in Blender:

| | 2.5 km of road, 1000 assets, 1775 objects | 17.6 km, 1000 assets, 5018 objects |
| --- | --- | --- |
| built: meshes, then the scene | 0.02 s + 1.4 s | 0.10 s + 4.2 s |
| nothing changed | 0.2 + 3 ms | 0.2 + 7 ms |
| one asset moved | 30 + 5 ms | 57 + 17 ms |
| one asset swapped | 27 + 40 ms | 60 + 134 ms |
| the sky | 31 + 16 ms | 63 + 45 ms |
| one look | 36 + 6 ms | 197 + 17 ms |
| one lane wider | 75 + 95 ms | 184 + 298 ms |
| one road higher | 75 + 125 ms | 199 + 272 ms |
| one road more | 111 + 48 ms | 186 + 84 ms |
| back to before that | 45 + 67 ms | 83 + 203 ms |
| a hill | 66 + 50 ms | 169 + 118 ms |
| one model lower, with its joint | 42 + 14 ms | 76 + 43 ms |
| all but 200 m round a camera left out | 13 + 790 ms | 58 + 15 877 ms |
| that camera moved on | 14 + 133 ms | 54 + 197 ms |
| a hundred edits in a row: an asset, the first and the last | 40, 46 ms | 86, 86 ms |
| a checkpoint; back to it | 134 ms; 1 ms | 285 ms; 3 ms |
| rendered, 640 × 400: colours; masks | 4.1 s; 0.7 s | 4.4 s; 1.8 s |
| most memory | 472 MB | 976 MB |

Another run may be a third faster or slower: the machine is shared.

With a `Worker`, in an earlier run when the machine was quicker, the scene of 5018 objects was
there after 4.0 s with its Blender started, where it took 3.0 s without, and an edit took about
10 ms more. A mesh that is changed is made beside the old one, which goes when the whole patch is
through: about 2.5 ms for each in a scene of that size, which is most of what a wider lane takes,
and is what having it all back costs.

Without a window Blender 5.3 removes things one by one, each time looking through a list that is
as long as the scene is large. Leaving 3500 of 5000 objects out at once took it 16 s, where
building the whole scene took 4 s: a scene of which only a part is to be there is best imported
with its `detail`. What goes and comes as a camera moves on, 236 objects, took 0.2 s.

What an edit makes again does not grow with the map, and what goes to Blender does not:

| one road higher | 2.5 km | 17.6 km | 176 km, without Blender |
| --- | --- | --- | --- |
| blocks of the IR's land made, of all | 8 of 100 | 7 of 324 | 8 of 2209 |
| blocks of the drawn land | 10 of 100 | 8 of 324 | 8 of 2209 |
| tiles of the land looked at, its light being shared with those beside it | 52 of 121 | 50 of 441 | 48 of 3136 |
| roads made, movements through junctions among them | 19 of 60 | 13 of 516 | 13 of 5640 |
| meshes of roads and objects | 16 of 205 | 15 of 1621 | 14 of 17161 |
| bytes of mesh that are new | 405 kB | 385 kB | 403 kB |
| to find what is different, without Blender | 88 ms | 114 ms | 1010 ms |

The last line does grow, by about 6 ms a kilometre of road: every element of the IR is still
built from what the map was told, validated and compared with what it was. That is what there
is left to do again whatever was edited. Before the roads went by a graph it was 70, 149 and
1330 ms on the same machine: on a small map there is nothing to gain by it.

`python examples/benchmark_scene.py --blocks 2 6 --assets 1000 --render` measures it, each part of
an edit by itself, a hundred edits in a row, tiles that come and go with a camera, and a checkpoint;
`--against` an earlier `--out` says what changed. `--worker` measures the same in a process of
its own, and `--no-blender` the map's side alone, for `--blocks 20` and more. The file of `--out`
has the stages too.

## The sky

`m.set_environment("overcast")`, or `scene.set_environment` to see it at once, or `clear`, `sunset`, `sunrise`, `night`, needs no
file. `skybox=` takes an `.hdr`, an `.exr`, a panorama, six faces of a cube, or a `.blend`
whose world it is. What a camera sees (`background_strength`) and what lights the scene
(`ambient_strength`) are apart. A photograph's sky has its own sun, so it is given no other
unless one is asked for. `Environment.at(time, latitude, longitude)` puts the sun where it
was, and `environment.with_sun_at(…)` does that to one that is there already. Each of these is
changed by itself, and none makes a mesh again:

| What | Setting |
| --- | --- |
| the background | `skybox`, `rotation_deg`, `background_strength`; or `zenith`, `horizon`, `ground`, `cloudiness` |
| the light round it | `hdri`, `hdri_rotation_deg`, `ambient_strength`: the background's own unless given |
| the sun | `sun_azimuth_deg`, `sun_elevation_deg`, `sun_strength`, `sun_color`, `sun_temperature_k`, `sun_angle_deg` |
| the time | `with_sun_at(when, latitude, longitude)` |
| the weather | `with_weather("cloudy")`, `overcast`, `rain`, `fog`: of a clear sky of any hour |
| the fog | `fog_density`, `fog_color`, `fog` |
| the picture | `exposure`, `white_balance_k`, `view_transform`, `gamma` |

`fog="depth"` is put over the finished picture by how far everything is: quick, and with no light
in it. `fog="volume"` is a box of air, `fog_height` high, that Blender follows the light through:
the sun fades and glows in it. It wants some 10 times the samples. Either lets through
`exp(-fog_density * metres)`. The weather is light and air: no rain falls, and a wet road is a
look of its material or an overlay. The sky has no shape: depth is infinite there, its class is `sky`, and changing it is
one operation.

## Frames

| Frame | Axes, units | From the map |
| --- | --- | --- |
| the map's own | x east, y north, z up, right-handed, m | — |
| WGS84 | degrees, m | `m.to_wgs84`, `m.from_wgs84` |
| Autoware's `map` | as `projection` says, m | `m.to_autoware`, `m.from_autoware` |
| `base_link`, a sensor | the log's | `Transform`, one after another with `*` |
| a camera | x right, y down, z forward | `Camera.pose` is camera-to-map |
| Blender | the map's | the same numbers |
| Unreal, CARLA | y south, left-handed, cm | `frames.to_unreal` |

`Camera.along(poses, mount)` is a camera at each of a log's poses, with its time.

### Lenses

A camera is a pinhole unless its `model` is `brown_conrady` or `fisheye` (equidistant), with
the `distortion` in OpenCV's numbers and order. What it sees is compared in either of two ways:

```python
from roadgen import lens
from roadgen.frames import Camera

front = Camera("front", 1920, 1080, fx=1100, cx=955, cy=546, pose=camera_to_map,
               model="brown_conrady", distortion=(-0.31, 0.12, 0.0004, -0.0002, -0.02))

scene.render("as_taken/", [front])                          # the lens is in the render

straight = lens.undistorted(front)                          # or it is taken out of the photograph
photograph = lens.remap(photograph, front, straight, "rgb")
labels = lens.remap(labels, front, straight, "semantic")    # the nearest: no class is made up
scene.render("straight/", [straight])
```

`project.evaluate` and `Appearance` do the second for themselves when they are given a
photograph through a lens. What a lens does not see, or bends back over what is there already, is
no part of the picture: black, 0 in each mask, and `lens.covers` says where.

A picture through a lens is put together from pinhole renders, one where the view is less than
120° across and otherwise the sides of a cube, so it takes longer than a flat one. All its passes
are of the same rays. A depth or a number is that of the nearest of pixels half as wide, never a
mixture; so an edge is right to a quarter of a pixel or so.

## Rendering

`scene.render(out, passes=…)` writes `rgb`, `depth`, `normal`, `semantic`, `instance` and
`element`, the last being which IR element each pixel is of. On request there are `albedo` and
`roughness`, which have no light in them, `material` and `asset`, numbered as `renders.json` says,
`position` on the map, `object_position` within the object, and `flow` to the next of the
cameras: where the point is in that one's picture, in pixels from here. The flow is the camera's
movement alone, since nothing in the scene moves, and says nothing of what hides what. The masks are one exact sample
a pixel, with no blending at an edge. `blender.bev_camera` looks straight down.
`quality="preview"` is quick and `"final"` is not; `scale`, `region` and `cameras` do less of
it. Cycles on the processor is the default and is what is tested; `gpu=True` asks for a
graphics card, and `engine="eevee"` needs one.

Blender is not needed to be in the same process: `blender.render(folder, cameras, out)`
starts one for a scene that was written with `state.write(folder)`.

### The numbers in the masks

`manager.numbers` has a number for every object and every IR element there ever was. A project
keeps it in `ids.json`, with each object's class and elements, whenever it is saved or rendered.
So a mask of last week, of another process, or of a scene that was drawn anew can be compared
with today's: what is new gets a number nobody had, what is gone keeps its own, and restoring a
checkpoint changes none. The classes have the same numbers everywhere, `semantic_classes()`.

A pixel whose element is not known is 0, never a guess. That is so for a model of several
elements, until it is said which part is which:

```python
town.add_asset("gantry", "gantry.glb", elements=[left, right], position=(50, 0, 0),
               parts={"material:Left sign": left, "node:Right sign": right})
```

A part is a material or a node of the file by its name, with all that is under the node; a
surface in a material that is a part is the material's before it is a node's. It is so in the
masks, in the meshes of `asset_meshes` and in the levels a `Detail` makes. A name that is not in
the file is an error, and so is one that Blender could take for another.

Two processes that add things to one
project at the same time may give one number to two of them; let one do it, and save.

### Not rendering what is the same

A session of a project keeps its pictures in `cache/renders/`; to any other, give one:

```python
from roadgen.renders import RenderCache

scene.cache = RenderCache("cache/renders", size=4e9)
scene.render("a/", mode="fast")          # while something is being fitted
scene.render("b/", mode="conservative")  # to compare with what there was
scene.render("c/")                       # all of it: for a last comparison
```

A picture is known by the revision of the scene, the environment, what a `Detail` asks for, the
camera with its pose and size, the engine, every setting, the pass, and the versions of Blender
and of the code that draws; and all but `rgb` whatever the environment is, since what a pixel is of
is so in any light. The same again is taken from the cache, in every mode and by any process, with its
instance and element numbers made those of the scene that takes it.

After a change, `mode` says what else is not made again:

| `mode` | Kept | Made |
| --- | --- | --- |
| `full` | nothing | every picture that is not of this very scene |
| `conservative` | what light from the change does not get to: it is well outside the view and its shadow is, and nothing in view mirrors | the others, wholly |
| `fast` | what does not have the change or its shadow in view | of the others, the part of the picture where the change is |

`renders.json` says of each pass how it was had — `drawn`, `cached`, `kept` or `patched` — and
which `revision` it was rendered from. Only the first two are what rendering would give. In the
others the masks and depths are right and the light is as good as: a kept picture differs from a
new one in a pixel here and there, and a patched one has none of the light that the change sends
beyond its own part. A patched one is not put into the cache, and what is changed next is held
against the last that was whole.

`affected_cameras(patch, …, mode=…)` says it without rendering. It goes by boxes: that something
hides the change is not looked for, nor how smooth the surfaces of a model file are, since only
materials that roadgen knows of say so. Nothing is kept from, or for, a scene that may be another than was drawn: one with something in
it that is not roadgen's, one that is or was open in a Blender with a window, or one from a
`.blend` that another version drew. `session.resync()` draws it anew, and then it is. What a
script of yours does to roadgen's objects behind its back is not noticed: render with
`cache=False`.

With a camera at each of 16 crossroads, 200 assets and one of them moved (four cores, five
passes at 320 by 200), `fast` keeps 12 views and takes 5 s, `conservative` keeps 9 and takes
10 s, and the same again, in any mode, takes 0.03 s.

## Fitting, and saying how good it is

`roadgen.fitting` turns observations into what the setters take — `road_heights`,
`reference_points`, `lane_width`, `ground_points` — and refuses what contradicts the map: a
lane's inner edge is where the reference line has it, and a width cannot move it. Nothing
there is needed; every parameter can be read, changed and measured from outside, by any
optimiser.

`roadgen.evaluate` measures and changes nothing:

| | |
| --- | --- |
| `cloud`, `elevation`, `boundaries`, `poses` | against a scan or a survey |
| `scene` | cracks, doubled faces, bad triangles, what floats |
| `images`, `masks`, `markings` | against a photograph: PSNR, SSIM, LPIPS if installed, IoU, pixels |
| `hd_map` | OpenDRIVE and Lanelet2 read back from their files, against each other and the scene |

`evaluate.report(path, …)` writes them as JSON. `hd_map` also has the lanes' widths, how far
they are tilted from the road that is drawn, and where each file has every stop line,
crosswalk, sign and light. A better number is not a reason to have a
lane that is not there: look at `hd_map` after every fit.

### From a log

`Observations` is where the results of a log go in, whatever the log is. RoadGen reads none
and detects nothing: a script decodes it, runs what finds things in it, and gives poses,
points, lines, signs and pictures.

```python
seen = Observations(project.map)
seen.pose(t, base_link_to_map, frame="autoware", source="ndt", origin="estimated")
seen.cloud(points, frame="vehicle", time=t, mount=lidar_to_base_link, source="top lidar")
seen.boundary(line, lane="lane/main/0", side="left", origin="estimated", confidence=0.8)
seen.sign((41.2, -5.1, 2.4), code="274-50", origin="estimated")
seen.image(camera, "0001.png", labels="0001_seg.png", classes={"road": 1, "sidewalk": 2})
seen.save(project.path("observations"))
```

There are also `elevation`, `stop_line`, `crosswalk`, `light`, `object`, `marking`, and
`reading` for what an instrument said. Each has its `source`, `time`, `confidence`, the
`element` it is of if that is known, and its `origin`:

| `origin` | | held against a map |
| --- | --- | --- |
| `measured` | by a sensor | yes |
| `estimated` | worked out from what was measured | yes |
| `generated` | made up by a model | only with `origins=(..., "generated")`, and said if left out |

What is given is in a `frame`: `map`, `autoware`, `wgs84`, `unreal`, `vehicle` with the time
and the sensor's `mount`, or any other by its `Transform`. What is kept is in the map's, and
says what it came in. Between two poses more than a second apart nothing is placed.

### What stands at the road, from what was detected

A map that has no lights, stop lines or crossings, or has them elsewhere, is given them from
the detections of a log:

```python
from roadgen.mending import mend

seen.light(Transform.from_rpy(place, yaw=the_way_it_looks), time=t, source="camera")
seen.stop_line([a, b], time=t, source="camera")
seen.crosswalk(outline, time=t, source="camera")

with project.transaction():
    report = mend(project.map, seen)
```

Detections are brought together first. A thing is what was seen at `sightings` moments, three
if nothing is said, and from a `share` of the places it was in view from; two that are seen
at one moment are two things. The nearest of the map within `reach` is what it is, and is
moved if it is off by more than `tolerance`, with the model that stands for it. What the map
has not is added: a stop line for the lanes it is across, and a light for the lanes it looks
at, by the rules that a survey is read by. `Map.lanes_across` and `Map.lanes_facing` are those
by themselves, and `Map.set_traffic_lights` says what a lane is under.

Each of `report["changes"]` says what was done and on how many sightings: `added`, `moved`,
`kept`, `left` with the reason, or `unseen` for what the vehicle had before it again and again
and saw nothing of. That is told and never taken away, for something may have been in the
way. `report["shift"]` is there when everything is off the same way: then it is as likely the
log that is off, and the poses are to be looked at before the map is.

Give the way a light looks if the detector knows it. If not, it is worked out from where it was
seen from and where not, for one that looks straight at a lane, and is now and then wrong
where the lights of a junction are seen from the side. A light as low as those for people on
foot is left out. Signs are not mended. A crossing that is of a road is only moved along it.

Tried on two places of 250 m as PLATEAU has them, a third of the things taken away and a third
moved by 1 to 3 m, with made-up detections of those same things (0.1 m and more of noise, 3 in
10 missed, false ones between), eight drives of each kind. Of what was seen three times or
more this many are within 0.6 m of where they were, and how many there are too many:

| | the way it looks is told | not told | not told, and 4 in 10 things hidden from each pass |
| --- | --- | --- | --- |
| Lights | 172 of 172, 1 | 168 of 172, 4 | 150 of 169, 14 |
| Stop lines | 231 of 231, 0 | 231 of 231, 1 | 207 of 207, 0 |
| Crossings | 162 of 165, 0 | 164 of 165, 0 | 147 of 148, 0 |

The lights and stop lines that are where they were are all for the lanes they were for. No
real log has been tried.

### From boxes in pictures

What looks at a picture, a detector or a large model that is asked for the corners of what it
sees, says where in it a light is, and not how far off. `roadgen.sighting` has the place from the boxes of many pictures, and what is painted from the road of the map:

```python
from roadgen.sighting import lights, on_the_road

[camera] = front.along([(t, seen.ego(t))], mount=camera_on_the_vehicle)
for light in lights([(camera, (left, top, right, bottom), confidence), ...]):
    ...                                   # position, size, error, boxes: the indices of its own
[points] = on_the_road(Surface(project.map.meshes(classes=("road",))), [(camera, pixels)])
```

Which boxes are of one light is worked out from whether their ways meet, one of each picture.
A light that is known no better than to half a metre, for the vehicle did not come near or
came straight at it, is not told.

### Round and round, from rosbags

```python
from roadgen.mending import improve

for step in improve(project, seen, held_out):
    step["kind"], step["kept"], step["why"], step["before"], step["after"]
```

`improve` mends one kind of thing at a time by what some drives saw, holds the map against
what others did, and commits it or takes it back. It is kept if the held out observations of
that kind are nearer to the map than they were, in metres, and nothing that can be said of
the map by itself is worse; `worse` has the problems that are new. What every drive has wrong
in the same way, a camera that is mounted otherwise than is said or a road at the wrong
height, the held out ones have wrong too, and they do not show it.

`python examples/rosbag_loop.py out/` does it from rosbag2 files that it makes up, with
Autoware's topics for the pose, `/tf_static` and the cameras; `--map project/ BAG BAG ...` is
for your own. RoadGen itself reads no bag: the example does, with the `rosbags` package, and
is there to be changed. What a vehicle records is enough: its pictures, the cameras, where they
are on it and its pose. The boxes and the corners on the road are of whatever is given the
pictures afterwards, and are put in a bag beside them. That is not part of RoadGen. It has to
be given the whole picture, for what the map has not is what is looked for.

Tried on two places as PLATEAU has them, a third of the things taken away and a third moved by
1 to 3 m, with three made-up bags, one of them held out: every lane near them driven once in each, the
pose off by 0.1 m, the boxes by a pixel and what is on the road by two, 3 in 10 missed. Four
times each, how many are within 0.6 m of where they were:

| | before | after | too many |
| --- | --- | --- | --- |
| Lights | 15 of 56 | 52 of 56 | 2 |
| Stop lines | 25 of 88 | 88 of 88 | 0 |
| Crossings, where the map has the terrain | 8 of 32 | 20 of 32 | 0 |
| Crossings, where it has not | 7 of 20 | 10 of 20 | 12 |

All 24 edits were kept, the last row's too: with no terrain the roads there are a metre above
the crossings, and every drive has them wrong alike. Boxes off by 20 pixels and not by one
still gave 5 of 8 lights, with 3 too many, and all of 12 stop lines, in two goes at the first
place. Nothing was in the way of anything, which
on a road it is. No real bag has been tried.

### All of it at once

```python
evaluation = project.evaluate(observations=seen, renders=session.render())
evaluation.worst("point_to_plane", by="element")      # which road, asset or tile is to be put right
evaluation.compare(baseline)                          # each number before and after
if evaluation.is_improved():                          # than the checkpoint the project is at
    project.commit()
```

Every number is a finding: its `metric`, `value` and `unit`, which way is `better`, what it is
`of` — an element, an asset, a tile, a class, a camera, or all of it — how the errors are
spread, and the observations it comes from. `METRICS` lists them:

| | |
| --- | --- |
| Scan | `point_to_surface`, `point_to_plane`, `point_to_point`, `chamfer`, `surface_normal`, `unexplained_points` |
| Survey and detections | `elevation`, `lane_boundary`, `stop_line`, `crosswalk`, `object_position`, `object_angle`, `unmatched_observations` |
| Where was driven | `wrong_way`, `off_lane`, `missing_connections` |
| Pictures | `psnr`, `ssim`, `lpips`, `color_difference`, `depth`, `semantic_iou`, `instance_iou`, `marking_alignment`, `texture_coverage` |
| The map by itself | `hd_map_problems`, `map_issues`, `cracks`, `ground_gap` |

A sign or a line that does not say what it is of is taken for the nearest of its kind within
`reach`. An asset or a sign that is off has a `move`, the metres that would put it right.
What could not be compared is in `warnings`, and what is wrong in `errors`, each with a
`code`: a photograph with no render, a render from another scene or from another place, a sign
the map does not have.

The poses by themselves say whether the map has lanes where the vehicle drove, that go its
way and are joined. `wrong_way` is the share of what was driven that was against a lane,
`off_lane` the share that was in none, and `missing_connections` how many pairs of lanes it
went from one to the other of that the map does not join, in `missing`: `from`, `to`, the
`position` and the `times`. At a junction a vehicle is over several lanes at once, so the
drive is explained as a whole, and what is told is what no account of it could do without;
`roadgen.driven` is that by itself. The way a vehicle faces is needed: what it did not drive
forward is left out, with a warning. It says nothing of ways nobody took, and nor does a map
that has fewer lanes come out better, for then more was driven in none. To turn a lane of a
road that goes one way, give `update_road` its `lanes` with the other `direction` and its
ends moved by the width, for traffic keeps to its side of the reference line.
`connect_lanes` joins the two lanes that are `missing`. In a junction whose ways lie over
each other one more may add to its `cracks`, so an edit of what is joined is judged by the
`metrics` that it is about.

`is_improved` is that something is better by a hundredth or more and nothing is worse, among
all the numbers or the `metrics` that are given. A number that is gone counts as worse, and
so does an observation that the map no longer has anything for: a map is no better for not
having what was seen. It compares with what was evaluated of the
checkpoint in this process; or, if nothing was, with that checkpoint's map against the same
observations, which has no pictures. LPIPS is there if the package is and it is asked for.
Whether Lanelet2's or OpenDRIVE's own validators would pass the files is not asked: these are
RoadGen's checks.

`python examples/from_log.py out/` goes round it with a drive that is made up, and
`--blender` has it judge pictures too. No real log has been tried.

## Keeping it

`Project(folder, manager, cameras).save(scripts=[__file__])` writes the map, what it was
asked to be and looks like, the scene's settings, the cameras, the models, the scripts and a line
of history. `Project.open(folder)` has the same scene again, to the same revision, with or
without `cache/`, and its roads are edited as they were before. `export()`, `render()` and
`evaluate()` write beside them.

The IR, `map.roadgen.pb`, is what the map is, and `construction.json` is what it is made from.
They are written together, each with its digest. When the two are not of one map any more —
somebody changed one of them — the IR is read, as a map that cannot be edited, and a warning
says why; the two are never mixed. A project of an older RoadGen has no construction, and is
opened the same way. When a newer RoadGen makes something else of a construction than what was
saved, a warning says how many elements are different.

### All of it, or none

```python
with project.transaction():
    project.map.update_lane("lane/a/0", width=3.7)      # by itself an error: a runs into b
    project.map.update_lane("lane/b/0", width=3.7)
    project.manager.set_look("road", roughness=0.7)
```

The map is validated once, at the end, and may be anything until then. An error, there or
anywhere inside, puts back the map, the scene's settings and the cameras. `begin`, `commit`
and `rollback` can be called on it instead of `with`.

### Trying something

```python
project = Project.open("place/")
baseline = project.checkpoint("as surveyed")
...                                                      # edit, render, evaluate
project.diff(baseline)                                   # which elements, which objects
project.commit("wider lanes")                            # better: saved, and a checkpoint
project.restore(baseline)                                # worse: as it was
```

A checkpoint has everything a scene is made from: what the map was asked to be, the looks,
overlays and sky, the cameras, and the models and pictures as they were, so that a file
overwritten since is put back. It has the evaluations and scripts of then too, to `read`.
What two of them share is in `checkpoints/objects/` once. The meshes are not in it: they come
out the same when the map is generated again, and the last two of a process are kept
generated. On a town of 7760 objects, 1000 of them assets, the first checkpoint took 0.6 s and
1.4 MB, one after an edit 0.35 s and 0.4 MB, going back in the same process 40 ms, and opening
the folder in another 15 ms, and 2.3 s until its scene was generated.

A checkpoint is named by a digest of what it holds, and any of them can be gone back to, in
any order and from another process, and gone on from. `project.checkpoints` is all of them,
each with its `parent`; `project.head` is the one it is at, and
`project.prune(keep=[...])` forgets the rest. `restore` checks every
file it needs before it touches anything. It loses what was not kept: `checkpoint` first.

`python examples/edit_loop.py out/` goes round that loop with numbers and no Blender. `python
examples/blender_session.py out/` does with one that stays open, against pictures.

## The same map in Blender and in CARLA

Every mesh is made of the IR, by one generator, and the IR has all that says how: the
kerbs' height, the lines' width, how far the land goes on, whether the town and the lights
are there. So it has what they look like: the looks, the overlays and the sky.

```python
m.set_surface(kerb_height=0.12, ground_extent=80)
m.set_scene(furniture=False)
m.set_look("road", roughness=0.4)
m.set_environment("sunset")
manager.update()            # Blender's scene has it
m.export_carla("Import/")   # and so has CARLA's package
```

There is no other place to say it. An export that is asked for another `kerb_height`,
`verge_width`, `ground_extent` or `furniture` than the map's, or for `buildings="omitted"`
of a map that has them drawn, is refused with an error that names the call to make.
`export_proto`, `construction` and a `Project` keep it with the map, so that one that is
read again is drawn as it was. A map that is made anew says nothing of the one before:
`other.set_scene(like=m)` has it drawn the same.

`tests/python/test_same_map.py` reads the package's FBX back, stands every prop where the
manifest has it, and holds it against the scene's meshes and against what a Blender has
open: the same triangles, to two thousandths of a millimetre for what is in the level's own
file.

What is not the same by itself:

- **What is not in the map.** Something moved by hand in Blender's window is not; change the
  map instead. A scene may leave out what is far off (`region`, `detail`), where the package
  has everything.
- **A scene that is behind.** The package is of the map as it is; what is open in Blender is of
  the last `update()`. The manager's `export_carla` has the notice `scene-is-older` then.
- **How it is shaded.** The surfaces, the pictures and the sun are the same, and the two
  renderers are not. CARLA puts its own materials on the roads that have no look unless
  `use_carla_materials=False`, an overlay is a thin mesh there, a drawn sky is Unreal's own
  atmosphere, and it has a tone curve of its own.
- **What Unreal does on import**, which has not been tried.

## Into CARLA

`export_carla` writes the map's package with the models on it, and the package's script puts
them in the level. A model is there as its file has it:

- **What it is made of.** The script makes a material of Unreal's own of each of a model's:
  colour, roughness, metal, light, opacity and normals, with their pictures. FBX itself has a
  colour and a shininess and no more.
- **What is run into.** A `collision` model made of convex solids, up to 255 corners each, is
  what vehicles run into. Any other, and a model without one, collides as it is drawn. A LiDAR
  meets what is drawn in every case, since CARLA traces its rays against the triangles.
- **From farther off.** The files an asset has as its `levels` are the mesh's levels of
  detail; with `export_carla(levels=True)` those are made for the models that have none.
- **What it is.** The class is the folder it is imported to, which is what CARLA segments by.
  Each actor has the asset and its elements as tags, `roadgen.asset=asset/kiosk` and
  `roadgen.element=object/12`, for `actor.tags` in Unreal.
- **Lights.** A traffic light that a model replaces is still the signal's: the materials whose
  names hold `lamp` and a colour are the lamps CARLA switches, and the lanes, the group and
  the timing are the map's as before.

What the map looks like goes with it:

- **Looks** are materials the script makes and puts on the slots of the meshes in the level,
  over CARLA's own. A class's, a material's, an asset's, and an element's that is drawn in a
  mesh of its own; one that shares its mesh with others is in the notices.
- **Overlays** are thin meshes: the triangles that the picture is on, cut to its outline, 4 mm
  over them and in a translucent material. Vehicles and rays do not meet them, and nothing
  that drives over one is painted. One without a colour or a light of its own is not carried.
- **The environment**, with `sky=True` or when it is not the "clear" one a map starts
  with, is a `sky.manifest` that `carla_sky` reads: the sun's place, strength
  and colour, the sky's light, the fog, the exposure, and an `.hdr` as the sky and its light.
  CARLA's weather then moves none of it. A drawn sky is Unreal's atmosphere instead.

`carla_notices()` lists what of a map the package does not carry, as `code`, `severity`, the
asset or element it is `about`, and `message`; `carla_warnings()` is the messages alone. The
report of `export_carla` has them as `notices`. With the folder `fetch_textures`
filled as its `textures`, which `manager.export_carla` hands on, a look
that changes only some of a surface keeps the pictures of the rest.

**None of this has been run in Unreal or CARLA.** The files are tested as files, and the
script against a stand-in for Unreal's Python that records what it is asked for.

## Installing

`pip install roadgen numpy bpy` is all of it, on a Python that `bpy` has a wheel for. With
no screen, Blender still loads the libraries it would draw one with; on a bare Ubuntu, or in
a container of it, those are

```bash
apt-get install -y libgl1 libegl1 libsm6 libxi6 libxfixes3 libxkbcommon0 libxrender1 libxxf86vm1
```

which is what CI does before it runs the example. The map, its exports, `roadgen.scene` and
`roadgen.evaluate` need none of that. No log format is known to any of it: decode yours, and
give points, pictures and poses.

## What it does not do

- What a user undoes in Blender's window is not followed by a session: `resync`.
- An edit makes only the land it reaches again if the ground is fixed and there is no pit, heap,
  river, corridor, bridge or tunnel on the map; the whole of it otherwise. Every element of
  the IR is built again after any edit but an asset's.
- `manager.dependencies()` is to be asked beforehand, and has more in it than an edit makes
  again. What is made again goes by the graph the generator keeps of the roads, and for the
  rest by the digests of what each thing is made from. Crossings, lights, signs, water,
  structures and barriers are all made at every edit and then compared.
- `inspect_joins` finds two assets in one another by lines straight up, forty each way over
  where their boxes meet: a part thinner than there is between those can be missed, and a
  model that is open, whose surface closes nothing in, stands in nothing. `floating`, `gap` and `penetration` are of the ground: of what is joined sideways or to
  another asset, `unmet` and `boundary_discontinuity` tell.
- `building` and `structure` as targets mean the generated ones. One an asset replaces is
  joined to by its ID or the asset's.
- What is cut off along the ground is taken to be straight between the corners of each of the
  asset's triangles, and an apron does not climb a kerb: `boundary_discontinuity` says so.
- A project copies the files that a `.glb`, `.gltf`, `.obj` or `.mtl` names. A `.blend`, FBX
  or USD is no model of a map's until `blender.convert` has made a `.glb` of it. A file named
  by its full path is renamed in the copy, but not in a `.glb`: there is a warning.
- A map with the digest of an `.obj` or `.gltf` alone, from before the digest was of all of
  a model's files, does not say that a picture changed until the asset's `file` is given again.
- A coarser level that is made has one set of texture coordinates and is one object, without
  the model's own nodes. What joins an asset to the ground is the original's at every level.
- The `memory` of a `Detail` is not read from a GPU: it is what the caller says there is, and
  what is counted against it is an estimate.
- A model that is bent to the ground or replaces one `component` has no solids and no levels
  in CARLA's package, and `carla_notices` says so. How far off each level is drawn from there
  is what Unreal works out, and not a `Detail`'s distances.
- The poses of photographs are taken as they are, and so are the numbers of their lenses: nothing
  is registered to the map, so a pose that is 5 cm off paints 5 cm off. No real drive was
  tried; the tests photograph scenes whose colours are known.
- A canvas is up to 8192 texels on a side. The upright sides of a kerb under a canvas on
  the ground have the colours of its edge. An asset's UVs have to be unwrapped, each part
  in a place of its own. Shadows and glare stay in the colour unless `prepare` takes them
  out.
- How strong the sun, the fog and the exposure of an environment are in Unreal is worked out
  and not measured there. An overlay on a model that was put on the map is not in CARLA's
  package: it is on what the map generates.
- Fog is worked out from the depth after rendering unless it is `fog="volume"`, and then dims
  nothing's light.
- Nothing of the package was run in Unreal with models on the map: its files are tested, and
  its script against a stand-in for Unreal's Python.
