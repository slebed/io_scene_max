# SPDX-FileCopyrightText: 2023-2026 Sebastian Schrand
#
# SPDX-License-Identifier: GPL-2.0-or-later


__author__ = "Sebastian Sille <nrgsille@gmail.com>"
__version__ = "1.9.45"
__date__ = "18 Nov 2023"


import bpy
import json
import math
import os
import tempfile
from pathlib import Path
from bpy_extras.io_utils import (
    ImportHelper,
    orientation_helper,
    axis_conversion,
    poll_file_object_drop,
)
from bpy.props import (
    BoolProperty,
    EnumProperty,
    FloatProperty,
    StringProperty,
    CollectionProperty,
)

if "bpy" in locals():
    import importlib
    if "import_max" in locals():
        importlib.reload(import_max)


_IMPORT_OPTIONS = ("scale_objects", "axis_forward", "axis_up", "use_image_search",
                   "object_filter", "use_collection", "use_apply_matrix",
                   "candidate_environment_path", "apply_scene_settings", "use_candidate_environment",
                   "smooth_unknown", "smoothing_angle")


def _settings_file():
    # Stable across add-on upgrades and Blender extension repository names.
    return Path(bpy.utils.user_resource('CONFIG')) / "io_scene_max_recovery_settings.json"


def _remember_import(operator):
    values = {key: getattr(operator, key) for key in _IMPORT_OPTIONS}
    values["object_filter"] = sorted(values["object_filter"])
    folder = operator.directory if operator.files else os.path.dirname(operator.filepath)
    if folder:
        values["directory"] = os.path.abspath(bpy.path.abspath(folder))
    path = _settings_file()
    path.parent.mkdir(exist_ok=True, parents=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf8", dir=path.parent,
                                         delete=False) as stream:
            temporary = stream.name
            json.dump(values, stream)
        os.replace(temporary, path)
    finally:
        if temporary and os.path.exists(temporary):
            os.unlink(temporary)


def _restore_import(operator):
    try:
        values = json.loads(_settings_file().read_text(encoding="utf8"))
    except (OSError, ValueError):
        values = {}
    if not isinstance(values, dict):
        values = {}
    prefs = get_preferences()
    if prefs:
        values.setdefault("apply_scene_settings", prefs.default_apply_scene_settings)
        values.setdefault("use_candidate_environment", prefs.default_use_candidate_environment)
    for key in _IMPORT_OPTIONS:
        if key in values and not operator.properties.is_property_set(key, ghost=False):
            try:
                setattr(operator, key, set(values[key]) if key == "object_filter" else values[key])
            except (TypeError, ValueError):
                continue
    directory = values.get("directory")
    if (isinstance(directory, str) and os.path.isdir(directory)
            and not operator.properties.is_property_set("filepath", ghost=False)
            and not operator.properties.is_property_set("directory", ghost=False)):
        operator.directory = directory
        return directory
    return None


@orientation_helper(axis_forward='Y', axis_up='Z')
class ImportMaxRecovery(bpy.types.Operator, ImportHelper):
    """Import Autodesk MAX"""
    bl_idname = "import_scene.max_recovery"
    bl_label = "Import MAX (.max)"
    bl_options = {'PRESET', 'UNDO'}

    filename_ext = ".max"
    filter_glob: StringProperty(default="*.max", options={'HIDDEN'})
    files: CollectionProperty(type=bpy.types.OperatorFileListElement, options={'HIDDEN', 'SKIP_SAVE'})
    directory: StringProperty(subtype='DIR_PATH')

    scale_objects: FloatProperty(
        name="Scale",
        description="Scale factor for all objects",
        min=0.0, max=10000.0,
        soft_min=0.0, soft_max=10000.0,
        default=1.0,
    )
    use_image_search: BoolProperty(
        name="Image Search",
        description="Search subdirectories for any associated images "
        "(Warning, may be slow)",
        default=True,
    )
    object_filter: EnumProperty(
        name="Object Filter", options={'ENUM_FLAG'},
        items=(('MATERIAL', "Material".rjust(12), "", 'MATERIAL_DATA', 0x1),
               ('UV', "UV Maps".rjust(11), "", 'UV_DATA', 0x2),
               ('PRIMITIVE', "Primitive".rjust(13), "", 'CUBE', 0x4),
               ('EMPTY', "Empty".rjust(11), "", 'EMPTY_AXIS', 0x8),
               ('ARMATURE', "Armature".rjust(11), "", 'ARMATURE_DATA', 0x10),
               ('CAMERA', "Cameras".rjust(11), "", 'CAMERA_DATA', 0x20),
               ('LIGHT', "Lights".rjust(11), "", 'LIGHT_DATA', 0x40),
               ),
        description="Object types to import",
        default={'MATERIAL', 'UV', 'EMPTY', 'PRIMITIVE', 'ARMATURE', 'CAMERA', 'LIGHT'},
    )
    use_collection: BoolProperty(
        name="Collection",
        description="Create a new collection",
        default=False,
    )
    use_apply_matrix: BoolProperty(
        name="Apply Matrix",
        description="Use matrix to transform the objects",
        default=True,
    )
    smooth_unknown: BoolProperty(
        name="Smooth by angle when source groups unavailable",
        description="Keep original MAX smoothing groups; add adjustable smoothing only on meshes without them",
        default=True,
    )
    smoothing_angle: FloatProperty(
        name="Fallback smoothing angle", subtype='ANGLE', min=0.0, max=math.pi,
        default=math.radians(30),
    )
    apply_scene_settings: BoolProperty(
        name="Apply scene/render/world settings",
        description="Apply recovered render settings and World/environment lighting to the "
                    "current Blender scene. Recovered source values are always stored as scene "
                    "metadata; enabling this also changes scene.render and the active World.",
        default=False,
    )

    use_candidate_environment: BoolProperty(
        name="Try candidate environment image",
        description="Use the identified environment bitmap as an approximate spherical World; "
                    "its original enable state, projection, rotation and exposure are unverified. "
                    "Requires Apply scene/render/world settings",
        default=False,
    )
    candidate_environment_path: StringProperty(
        name="Environment image override",
        description="Optional image to use instead of the source-file candidate",
        subtype='FILE_PATH', default='',
    )

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False

        import_include(layout, self)
        import_transform(layout, self)
        layout.prop(self, "smooth_unknown")
        if self.smooth_unknown: layout.prop(self, "smoothing_angle")
        layout.prop(self, "apply_scene_settings")
        layout.prop(self, "use_candidate_environment")
        if self.use_candidate_environment:
            layout.prop(self, "candidate_environment_path")

    def execute(self, context):
        from . import import_max
        keywords = self.as_keywords(ignore=("axis_forward", "axis_up", "filter_glob"))
        global_matrix = axis_conversion(from_forward=self.axis_forward, from_up=self.axis_up,).to_4x4()
        keywords["global_matrix"] = global_matrix

        result = import_max.load(self, context, **keywords)
        if 'FINISHED' in result:
            try:
                _remember_import(self)
            except OSError as error:
                self.report({'WARNING'}, f"Imported scene, but could not save import settings ({error})")
        return result

    def invoke(self, context, event):
        directory = _restore_import(self)
        if directory:
            self.filepath = os.path.join(directory, "")
            context.window_manager.fileselect_add(self)
            return {'RUNNING_MODAL'}
        return self.invoke_popup(context)


def import_include(layout, operator):
    header, body = layout.panel("MAX_recovery_import_include", default_closed=False)
    header.label(text="Include")
    if body:
        layrow = layout.row(align=True)
        layrow.prop(operator, "use_image_search")
        layrow.label(text="", icon='OUTLINER_OB_IMAGE' if operator.use_image_search else 'IMAGE_DATA')
        layout.column().prop(operator, "object_filter")
        layrow = layout.row(align=True)
        layrow.prop(operator, "use_collection")
        layrow.label(text="", icon='OUTLINER_COLLECTION' if operator.use_collection else 'GROUP')


def import_transform(layout, operator):
    header, body = layout.panel("MAX_recovery_import_transform", default_closed=False)
    header.label(text="Transform")
    if body:
        layout.prop(operator, "scale_objects")
        layrow = layout.row(align=True)
        layrow.prop(operator, "use_apply_matrix")
        layrow.label(text="", icon='VIEW_ORTHO' if operator.use_apply_matrix else 'MESH_GRID')
        layout.prop(operator, "axis_forward")
        layout.prop(operator, "axis_up")


class IO_FH_max(bpy.types.FileHandler):
    bl_idname = "IO_FH_max"
    bl_label = "3DS MAX"
    bl_import_operator = "import_scene.max_recovery"
    bl_export_operator = "export_scene.max"
    bl_file_extensions = ".max"

    @classmethod
    def poll_drop(cls, context):
        return poll_file_object_drop(context)


class MAX_OT_apply_candidate_materials(bpy.types.Operator):
    """Apply an inferred Edit Poly assignment; verify the result visually"""
    bl_idname = "object.max_apply_candidate_materials"
    bl_label = "Apply Inferred MAX Materials"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and obj.mode == 'OBJECT'
                    and obj.data.attributes.get('max_candidate_material_id')
                    and 'max_candidate_base_material_id' in obj)

    def execute(self, context):
        obj = context.active_object
        attr = obj.data.attributes.get('max_candidate_material_id')
        if not attr or attr.domain != 'FACE' or len(attr.data) != len(obj.data.polygons):
            self.report({'ERROR'}, 'Candidate data does not match this mesh')
            return {'CANCELLED'}
        base = obj['max_candidate_base_material_id']
        ids = [v.value if v.value >= 0 else base for v in attr.data]
        if not ids or min(ids) < 0 or max(ids) >= len(obj.data.materials):
            self.report({'ERROR'}, 'A candidate material slot is missing')
            return {'CANCELLED'}
        if obj.data.users > 1:
            obj.data = obj.data.copy()
        obj.data.polygons.foreach_set('material_index', ids)
        obj.data.update()
        obj['max_candidate_applied'] = True
        error = obj.get('max_candidate_input_bounds_error', 0.0)
        if error > 1e-4:
            self.report({'WARNING'}, 'Inferred mapping applied; source bounds differ by %.4g units' % error)
        else:
            self.report({'WARNING'}, 'Inferred mapping applied; verify against a reference')
        return {'FINISHED'}


def max_recovery_object_menu(self, context):
    if MAX_OT_apply_candidate_materials.poll(context):
        self.layout.operator(MAX_OT_apply_candidate_materials.bl_idname)


def menu_func(self, context):
    self.layout.operator(ImportMaxRecovery.bl_idname, text="Autodesk MAX Recovery (.max)")


# ---------------------------------------------------------------------------
# Persistent add-on preferences.
#
# Identity and property names are part of the add-on's public contract:
# Blender stores add-on preferences under the package name ("io_scene_max_recovery")
# and keeps them across add-on updates/reinstalls. NEVER rename a property
# without adding an entry to _PREF_MIGRATIONS below.
#
# Migration mechanism: keep any retired property defined on the class (hidden,
# deprecated) for at least one release and map old->new in _PREF_MIGRATIONS.
# migrate_preferences() copies the retired value to the canonical property the
# first time it runs after an upgrade; the alias can then be removed in a
# later version. Empty until the first rename actually happens.
_PREF_MIGRATIONS = {
    # 'retired_property_name': 'canonical_property_name',
}


class MaxRecoveryPreferences(bpy.types.AddonPreferences):
    bl_idname = __name__

    # Canonical, stable property names (v28+). Do not rename.
    default_apply_scene_settings: BoolProperty(
        name="Apply scene settings by default",
        description="Pre-check 'Apply scene/render/world settings' in the import dialog. "
                    "The recovered values are always stored as scene metadata regardless.",
        default=False,
    )

    default_use_candidate_environment: BoolProperty(
        name="Try candidate environment by default",
        description="Pre-check the experimental environment option; scene settings must also be enabled",
        default=False,
    )

    def draw(self, context):
        layout = self.layout
        layout.prop(self, "default_apply_scene_settings")
        layout.prop(self, "default_use_candidate_environment")


def get_preferences(addon_name=None):
    """Return this add-on's preferences, or None if not registered.

    ``addon_name`` defaults to this module's package name (the identity Blender
    stores preferences under). Passing an explicit name makes the lookup testable
    and resilient to the module being imported under an alias.
    """
    name = addon_name or __name__
    try:
        return bpy.context.preferences.addons[name].preferences
    except (KeyError, AttributeError, TypeError):
        return None


def migrate_preferences(prefs=None, migrations=None):
    """Apply ``migrations`` (old->new) copies onto ``prefs``. Safe to call repeatedly.

    ``prefs`` defaults to this add-on's live preferences and ``migrations`` to
    ``_PREF_MIGRATIONS``; both can be overridden for testing. A retired property is
    only migrated while it still exists on the class (see the policy note above), so
    a missing/None old value is simply skipped.
    """
    if prefs is None:
        prefs = get_preferences()
    if prefs is None:
        return
    for old_name, new_name in (migrations or _PREF_MIGRATIONS).items():
        try:
            old_val = getattr(prefs, old_name, None)
            if old_val is not None:
                setattr(prefs, new_name, old_val)
        except (AttributeError, TypeError):
            pass


def register():
    from . import knot_operator
    bpy.utils.register_class(knot_operator.MAX_OT_add_torus_knot)
    bpy.types.VIEW3D_MT_mesh_add.append(knot_operator.menu_add)
    bpy.utils.register_class(MaxRecoveryPreferences)
    migrate_preferences()
    bpy.utils.register_class(ImportMaxRecovery)
    bpy.utils.register_class(MAX_OT_apply_candidate_materials)
    bpy.types.VIEW3D_MT_object_context_menu.append(max_recovery_object_menu)
    bpy.types.TOPBAR_MT_file_import.append(menu_func)


def unregister():
    from . import knot_operator
    bpy.types.VIEW3D_MT_mesh_add.remove(knot_operator.menu_add)
    bpy.utils.unregister_class(knot_operator.MAX_OT_add_torus_knot)
    bpy.types.TOPBAR_MT_file_import.remove(menu_func)
    bpy.types.VIEW3D_MT_object_context_menu.remove(max_recovery_object_menu)
    bpy.utils.unregister_class(MAX_OT_apply_candidate_materials)
    bpy.utils.unregister_class(ImportMaxRecovery)
    bpy.utils.unregister_class(MaxRecoveryPreferences)


if __name__ == "__main__":
    register()
