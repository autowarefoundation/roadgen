"""`python -m roadgen <command> …` — the package's commands.

    python -m roadgen textures Import/Town01                    # fetch a package's textures
    python -m roadgen textures Import/Town01 --grow             # or grow them, offline
    python -m roadgen sky /opt/carla Town01Package Town01       # give an imported map a sky
    python -m roadgen furniture /opt/carla Town01Package Town01 # stand its lights and signs
    python -m roadgen water /opt/carla Town01Package Town01     # dress its water
    python -m roadgen pack-level /opt/carla Town01Package Town01 Town01Pack
                                                                # put its level in a content pack

The first four are what the script `export_carla()` writes beside a package runs. Commands
live here rather than in the modules that do the work, so that those stay modules
the package can import eagerly.
"""

import sys


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    commands = {
        "furniture": _furniture,
        "pack-level": _pack_level,
        "sky": _sky,
        "textures": _textures,
        "water": _water,
    }
    if not argv or argv[0] not in commands:
        print("usage: python -m roadgen {%s} …" % "|".join(sorted(commands)), file=sys.stderr)
        return 2
    return commands[argv[0]](argv[1:])


def _sky(argv):
    from .sky import main

    return main(argv)


def _furniture(argv):
    from .furniture import main

    return main(argv)


def _pack_level(argv):
    from .pack_level import main

    return main(argv)


def _water(argv):
    from .water import main

    return main(argv)


def _textures(argv):
    import argparse
    import functools

    from .textures import TextureError, fetch_textures, grow_textures

    parser = argparse.ArgumentParser(
        prog="python -m roadgen textures",
        description="Download the Poly Haven textures a written CARLA package asks for, or grow stand-ins for them.",
    )
    parser.add_argument("package", help="the map's folder inside the package, the one with the .fbx")
    parser.add_argument("--resolution", help="1k, 2k or 4k, overriding the manifest")
    parser.add_argument("--overwrite", action="store_true", help="replace files that are already there")
    parser.add_argument("--grow", action="store_true", help="grow them with Matsynth instead, without the network")
    parser.add_argument("--seed", type=int, help="which surfaces to grow; the same seed grows the same ones")
    args = parser.parse_args(argv)
    if args.seed is not None and not args.grow:
        parser.error("--seed is for --grow")
    if args.grow:
        fill, done = functools.partial(grow_textures, seed=args.seed or 0), "grown"
    else:
        fill, done = fetch_textures, "fetched"
    try:
        written = fill(
            args.package,
            overwrite=args.overwrite,
            resolution=args.resolution,
            on_progress=lambda path, index, total: print("%d/%d %s" % (index + 1, total, path)),
        )
    except TextureError as error:
        print(error, file=sys.stderr)
        return 1
    print("%d textures %s into %s" % (len(written), done, args.package))
    return 0


if __name__ == "__main__":
    sys.exit(main())
