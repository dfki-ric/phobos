#!/usr/bin/python3
# coding=utf-8

# -------------------------------------------------------------------------------
# This file is part of Phobos, a Blender Add-On to edit robot models.
# Copyright (C) 2020 University of Bremen & DFKI GmbH Robotics Innovation Center
#
# You should have received a copy of the 3-Clause BSD License in the LICENSE file.
# If not, see <https://opensource.org/licenses/BSD-3-Clause>.
# -------------------------------------------------------------------------------

"""
Handles different import attempts to cope with Blender's *Reload script* functionality.
"""
import sys
import subprocess

BPY_AVAILABLE = False
try:
    import bpy
    BPY_AVAILABLE = True
except ImportError:
    pass

# Phobos information
version = '2.1.0 "Perilled Pangolin"'
repository = 'https://github.com/dfki-ric/phobos'

bl_info = {
    "name": "Phobos",
    "description": "A toolbox to enable editing of robot models in Blender.",
    "author": "Kai von Szadkowski, Henning Wiedemann, Malte Langosz, Simon Reichel, Julius Martensen, et. al.",
    "version": (2, 0, 0),
    "blender": (3, 3),
    "location": "Phobos adds a custom tool panel.",
    "warning": "",
    "wiki_url": "https://github.com/dfki-ric/phobos/wiki",
    "support": "COMMUNITY",
    "tracker_url": "https://github.com/dfki-ric/phobos/issues",
    "category": "Development",
}

requirements = {
    "yaml": "pyyaml",
    "numpy": "numpy",
    "scipy": "scipy",
    "pkg_resources": "setuptools",
    "collada": "pycollada",
    "pydot": "pydot"
}

optional_requirements = {
    "lxml": "lxml",
    "networkx": "networkx",  # optional for blender
    "trimesh": "trimesh",  # optional for blender
    "PIL": "Pillow"  # optional for blender
}

extra_requirements = {
    "pybullet": "pybullet",  # optional for blender
    "open3d": "open3d",  # optional for blender
    "python-fcl": "python-fcl",  # optional for blender
}

installation_finished_message = "All Phobos requirements have been installed.\nPlease restart Blender to activate the Phobos add-on!"


def install_requirement(package_name, upgrade_pip=False, lib=None, ensure_pip=True):
    if lib is None and BPY_AVAILABLE:
        lib = bpy.utils.user_resource("SCRIPTS", path="modules")
    if ensure_pip:
        # Ensure pip is installed
        try:
            subprocess.check_call([sys.executable, "-m", "ensurepip", "--user"])
        except subprocess.CalledProcessError:
            print("WARNING: We couldn't do ensurepip, we try to continue anyways")
            pass
    # Update pip (not mandatory)
    if upgrade_pip:
        print("  Upgrading pip...")
        subprocess.check_call([sys.executable, "-m", "pip", "install", "--upgrade", "pip"])
    # Install package
    print("  Installing package", package_name)
    if lib is None:
        subprocess.check_call([sys.executable, "-m", "pip", "install", "--upgrade", package_name])
    else:
        subprocess.check_call([sys.executable, "-m", "pip", "install", "--upgrade", f"--target={str(lib)}", package_name])


def check_requirements(optional=False, extra=False, force=False, upgrade_pip=False, lib=None, install=True):
    import importlib
    import importlib.util
    import importlib.machinery
    print("Checking requirements:")
    # Only an explicit install may touch pip: the import-time check (install=False)
    # must not modify Blender's Python.
    if install:
        try:
            subprocess.check_call([sys.executable, "-m", "ensurepip", "--user"])
        except subprocess.CalledProcessError:
            print("WARNING: We couldn't do ensurepip, we try to continue anyways")
    reqs = [requirements]
    if optional:
        reqs += [optional_requirements]
    if extra:
        reqs += [extra_requirements]
    if upgrade_pip:
        print("  Upgrading pip...")
        subprocess.check_call([sys.executable, "-m", "pip", "install", "--upgrade", "pip"])
    for r in reqs:
        for import_name, req_name in r.items():
            print("  Checking", import_name)
            try:
                try:
                    if importlib.util.find_spec(import_name) is None:
                        if install:
                            install_requirement(req_name, upgrade_pip=False, lib=lib, ensure_pip=False)
                        else:
                            raise ImportError("Uninstalled requirement:"+ req_name)
                except AttributeError:  # when using importlib before v3.4
                    loader = importlib.find_loader(import_name)
                    if not issubclass(type(loader), importlib.machinery.SourceFileLoader):
                        if install:
                            install_requirement(req_name, upgrade_pip=False, lib=lib, ensure_pip=False)
                        else:
                            raise ImportError("Uninstalled requirement:"+ req_name)
            except subprocess.CalledProcessError as e:
                if import_name in list(optional_requirements.keys()) + list(extra_requirements.keys()):
                    print(f"Couldn't install optional requirement {import_name} ({req_name})")
                else:
                    raise e
    importlib.invalidate_caches()


def register():
    """This function registers all modules to blender.

    :return: Nothing

    Args:

    Returns:

    """
    try:
        from . import defs
        from . import io
        from . import core
        from . import geometry
        from . import utils
        from . import ci
        # from . import scripts

        # Recursively import all submodules
        from . import blender

        def import_submodules(package, recursive=True, verbose=False):
            """Import all submodules of a module, recursively, including subpackages.
                If a module is already imported it is reloaded instead.
                Recursion can be turned off.
                The imported modules are returned as dictionary.

            Args:
            package(str | module): package (name or actual module)
            recursive(bool, optional): recursion active (Default value = True)
            verbose(bool, optional): import feedback active (Default value = False)

            Returns:

            """
            import sys
            import pkgutil
            import importlib

            modules = sys.modules

            # when using string import initial module first
            if isinstance(package, str):
                package = importlib.import_module(package)

            results = {}
            # iterate over all modules in package path
            for loader, name, is_pkg in pkgutil.walk_packages(package.__path__):
                full_name = package.__name__ + '.' + name

                # reload already imported modules
                if full_name in modules.keys():
                    if verbose:
                        print("RELOAD: ", full_name)
                    results[full_name] = importlib.reload(modules[full_name])
                # otherwise import them
                else:
                    if verbose:
                        print("IMPORT: ", full_name)
                    results[full_name] = importlib.import_module(full_name)

                # recursion on submodules
                if recursive and is_pkg:
                    results.update(import_submodules(full_name))
            return results

        print("Importing phobos")
        import_submodules(blender, verbose=True)

        # bpy.utils.register_module(__name__)
        blender.operators.selection.register()
        blender.operators.io.register()
        blender.operators.editing.register()
        blender.operators.generic.register()
        blender.operators.naming.register()
        blender.operators.poses.register()
        blender.phobosgui.register()
    except ImportError:
        def draw(self, context):
            self.layout.label(text=installation_finished_message)
        if not bpy.app.background:
            bpy.context.window_manager.popup_menu(draw, title="Phobos: Please restart Blender")  # , icon=icon)
        raise ImportWarning(installation_finished_message)


def unregister():
    """This function unregisters all modules in Blender."""
    print("\n" + "-" * 100)
    print("Unregistering Phobos...")
    # [TODO v2.1.0] delete all imported modules to resolve reregistration conflicts
    from . import blender
    blender.phobosgui.unregister()


if not "blender" in sys.executable.lower() and not BPY_AVAILABLE:
    try:
        # in newer version this deprecates in favor of importlib.resources
        from importlib.metadata import version, PackageNotFoundError
    except ImportError:
        try:
            from importlib_metadata import version, PackageNotFoundError
        except ImportError:
            from pkg_resources import get_distribution, DistributionNotFound as PackageNotFoundError
            def version(package_name):
                return get_distribution("phobos").version
    try:
        __version__ = version("phobos")
    except PackageNotFoundError:
        __version__ = ".".join([str(x) for x in bl_info["version"]])
    del version, PackageNotFoundError

if BPY_AVAILABLE:
    try:
        from . import defs
        from . import io
        from . import core
        from . import geometry
        from . import utils
        from . import ci
        from . import scripts
        check_requirements(optional=True, upgrade_pip=False, extra=False, install=False)
    except ImportError as e:
        # this is the first installation in blender so we check the requirements
        check_requirements(optional=True, upgrade_pip=True, extra=False, install=True)

        print('\033[92m'+'\033[1m'+"Phobos:"+ installation_finished_message+'\033[0m')
else:
        from . import defs
        from . import io
        from . import core
        from . import geometry
        from . import utils
        from . import ci
        from . import scripts

del sys
