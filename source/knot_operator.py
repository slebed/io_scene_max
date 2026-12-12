# SPDX-License-Identifier: GPL-3.0-or-later

"""Add a Torus Knot with the static parameters understood by the MAX importer."""
import bpy
from bpy.props import FloatProperty, IntProperty, EnumProperty, BoolProperty
from bpy_extras.object_utils import AddObjectHelper, object_data_add
from .torus_knot import mesh_geometry


class MAX_OT_add_torus_knot(bpy.types.Operator, AddObjectHelper):
    bl_idname = "mesh.max_torus_knot_add"
    bl_label = "MAX Torus Knot"
    bl_options = {'REGISTER', 'UNDO'}

    base_curve: EnumProperty(name="Base Curve", items=(('0','Knot',''),('1','Circle','')),default='0')
    radius: FloatProperty(name="Base Radius",default=1.0,min=.0001,soft_max=100)
    tube_radius: FloatProperty(name="Cross Section Radius",default=.25,min=.0001,soft_max=100)
    segments: IntProperty(name="Segments",default=120,min=4,max=2000)
    sides: IntProperty(name="Sides",default=12,min=3,max=200)
    p: FloatProperty(name="P",default=2,min=-50,max=50)
    q: FloatProperty(name="Q",default=3,min=-50,max=50)
    warp_count: FloatProperty(name="Warp Count",default=0,min=0,soft_max=20)
    warp_height: FloatProperty(name="Warp Height",default=0,soft_min=-1,soft_max=2)
    eccentricity: FloatProperty(name="Eccentricity",default=1,min=.01,soft_max=3)
    twist: FloatProperty(name="Twist",default=0,soft_min=-20,soft_max=20)
    lumps: FloatProperty(name="Lumps",default=0,min=0,soft_max=20)
    lump_height: FloatProperty(name="Lump Height",default=0,soft_min=-.95,soft_max=2)
    lump_offset: FloatProperty(name="Lump Offset",subtype='ANGLE',default=0)
    smoothing: EnumProperty(name="Smooth",items=(('0','None',''),('1','Sides',''),('2','All','')),default='2')
    generate_uv: BoolProperty(name="Generate UV",default=True)
    u_tile: FloatProperty(name="U Tile",default=1)
    v_tile: FloatProperty(name="V Tile",default=1)
    u_offset: FloatProperty(name="U Offset",default=0)
    v_offset: FloatProperty(name="V Offset",default=0)

    def draw(self, context):
        layout=self.layout
        layout.use_property_split=True
        for key in ("base_curve","radius","segments"):
            layout.prop(self,key)
        for key in (("p","q") if self.base_curve=='0' else ("warp_count","warp_height")):
            layout.prop(self,key)
        for key in ("tube_radius","sides","eccentricity","twist","lumps","lump_height","lump_offset","smoothing","generate_uv"):
            layout.prop(self,key)
        if self.generate_uv:
            for key in ("u_tile","v_tile","u_offset","v_offset"):layout.prop(self,key)
        for key in ("align","location","rotation"):layout.prop(self,key)

    def execute(self, context):
        values=(self.radius,self.tube_radius,self.lump_offset,self.twist,self.segments,self.sides,int(self.smoothing),
                self.p,self.q,self.eccentricity,self.lumps,self.lump_height,int(self.base_curve),int(self.generate_uv),
                self.u_tile,self.v_tile,self.u_offset,self.v_offset,self.warp_height,self.warp_count)
        try:
            verts,faces,uvs=mesh_geometry(dict(enumerate(values)))
        except (ValueError,OverflowError) as error:
            self.report({'ERROR'},str(error))
            return {'CANCELLED'}
        mesh=bpy.data.meshes.new("MAX Torus Knot")
        mesh.from_pydata(verts,[],faces)
        mesh.update()
        from .torus_knot import configure_surface
        configure_surface(mesh,dict(enumerate(values)),uvs,self.generate_uv)
        object_data_add(context,mesh,operator=self)
        return {'FINISHED'}


def menu_add(self, context):
    self.layout.operator(MAX_OT_add_torus_knot.bl_idname,icon='MESH_TORUS')
