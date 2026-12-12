# SPDX-FileCopyrightText: 2023-2026 Sebastian Schrand
#                         2017-2022 Jens M. Plonka
#                         2005-2018 Philippe Lagadec
#
# SPDX-License-Identifier: GPL-2.0-or-later

# Import is based on using information from `olefile` IO source-code
# and the FreeCAD Autodesk 3DS Max importer ImportMAX.
#
# `olefile` (formerly OleFileIO_PL) is copyright Philippe Lagadec.
# (https://www.decalage.info)
#
# ImportMAX is copyright Jens M. Plonka.
# (https://www.github.com/jmplonka/Importer3D)

import io
import os
import re
import sys
import bpy
import math
import zlib
import array
import struct
import mathutils
from pathlib import Path
from bpy_extras.image_utils import load_image
from bpy_extras.node_shader_utils import PrincipledBSDFWrapper


###################
# DATA STRUCTURES #
###################

MAGIC = b'\xD0\xCF\x11\xE0\xA1\xB1\x1A\xE1'

MIN_FILE_SIZE = 1536
UNKNOWN_SIZE = 0x7FFFFFFF
MAXFILE_SIZE = 0x7FFFFFFFFFFFFFFF
MAXREGSECT = 0xFFFFFFFA  # (-6) maximum SECT
DIFSECT = 0xFFFFFFFC  # (-4) denotes a DIFAT sector in a FAT
FATSECT = 0xFFFFFFFD  # (-3) denotes a FAT sector in a FAT
ENDOFCHAIN = 0xFFFFFFFE  # (-2) end of a virtual stream chain
FREESECT = 0xFFFFFFFF  # (-1) unallocated sector
MAX_STREAM = 2  # element is a stream object
ROOT_STORE = 5  # element is a root storage

TYP_REFS = {0x9, 0x1040, 0x2034, 0x2035}
TYP_SHORT = {0x103, 0x105, 0x99C, 0x2500, 0x3005}
TYP_LINK = {0x1020, 0x1030, 0x1050, 0x1080, 0x3002, 0x4003}
TYP_NAME = {0x340, 0x456, 0x962, 0x10A0, 0x1010, 0x1230, 0x4001}
TYP_ARRAY = {0x102, 0x96A, 0x96B, 0x96C, 0x9ED, 0x2501, 0x2503, 0x2504, 0x2505, 0x2511}
UNPACK_BOX_DATA = struct.Struct('<HIHHBff').unpack_from  # Index, int, 2short, byte, 2float
INVALID_NAME = re.compile('^[0-9].*')

FLOAT_POINT = 0x71F11549498702E7  # Float Wire
MATRIX_POS = 0xFFEE238A118F7E02  # Position XYZ
MATRIX_ROT = 0x3A90416731381913  # Rotation Wire
MATRIX_SCL = 0xFEEE238B118F7C01  # Scale XYZ
BIPED_OBJ = 0x0000000000009125  # Biped Object
BIPED_ANIM = 0x78C6B2A6B147369  # Biped SubAnim
EDIT_MESH = 0x00000000E44F10B3  # Editable Mesh
EDIT_POLY = 0x192F60981BF8338D  # Editable Poly
POLY_MESH = 0x000000005D21369A  # PolyMeshObject
LAYER_MTL = 0x8425554E65486584  # CoronaLayeredMtl
COPHY_MTL = 0x871517206912AB89  # CoronaPhysicalMtl
SURF_MTL = 0x62F74B4C7E73161F  # Standard Surface
SKIN_MTL = 0x44CFDE95bEC41C73  # CoronaSkinMtl
HAIR_MTL = 0xCA41F54622C05DD6  # CoronaHairMtl
RAYT_MTL = 0x329B106E27190FF4  # RaytraceMtl
PHYS_MTL = 0xDEADC0013D6B1CEC  # PhysicalMtl
CORO_MTL = 0x448931DD70BE6506  # CoronaMtl
ARCH_MTL = 0x4A16365470B05735  # ArchMtl
VRAY_MTL = 0x7034695C37BF3F2F  # VRayMtl
VTWO_MTL = 0x11731B4B6066686A  # VRay2SidedMtl
SHEL_MTL = 0x0000000046EE536A  # Shellac
BOOLEAN = 0x1BBAC5F7BC209AF  # Boolean
DUMMY = 0x0000000000876234  # Dummy
PLANE = 0x77566F65081F1DFC  # Plane
CONE = 0x00000000A86C23DD  # Cone

# Opt-in recovery policy: allow empty Edit Poly conversions to be accepted when the
# saved modifier input bounds disagree and no adjacent-modifier check exists. Off by
# default. When enabled, accepted results must still pass structural checks, are
# flagged unverified, and are reported as unresolved rather than recovered. See
# recovery_empty_edit_poly.
MAX_RECOVERY_ALLOW_STALE_EDIT_POLY_BOUNDS = False

SKIPPABLE = {
    0x0000000000001002: 'Camera',
    0x0000000000001011: 'Omni',
    0x0000000000001013: 'Free Direct',
    0x0000000000001020: 'Camera Target',
    0x0000000000001040: 'Line',
    0x0000000000001065: 'Rectangle',
    0x0000000000001097: 'Ellipse',
    0x0000000000001999: 'Circle',
    0x0000000000002013: 'Point',
    0x05622B0D69011E82: 'Compass',
    0x12A822FB76A11646: 'CV Surface',
    0x1EB3430074F93B07: 'Particle View',
    0x2ECCA84028BF6E8D: 'Bone',
    0x3BDB0E0C628140F6: 'VRayPlane',
    0x4E9B599047DB14EF: 'Slider',
    0x522E47057BF61478: 'Sky',
    0x5FD602DF3C5575A1: 'VRayLight',
}

CONFIG = []
CLS_DATA = []
DLL_DIR_LIST = []
CLS_DIR3_LIST = []
VID_PST_QUE = []
SCENE_LIST = []
# Recovered scene-level information collected during a read: environment
# (skylight-like sources), camera notes, render-config findings. Values are
# stored as scene metadata and, when the user opts in, applied to the Blender
# scene. Structure is documented in recovery_finalize_scene.
RECOVERY_SCENE_INFO = {'environment': [], 'cameras': [], 'lights': [], 'render_config': None,
                       'render_config_note': ''}

object_list = []
parent_dict = {}
matrix_dict = {}


def get_valid_name(name):
    if (INVALID_NAME.match(name)):
        return "_%s" % (name.encode('utf8'))
    return "%s" % (name.encode('utf8'))


def i8(data):
    return data if data.__class__ is int else data[0]


def i16(data, offset=0):
    return struct.unpack("<H", data[offset:offset + 2])[0]


def i32(data, offset=0):
    return struct.unpack("<I", data[offset:offset + 4])[0]


def get_byte(data, offset=0):
    size = offset + 1
    value = struct.unpack('<B', data[offset:size])[0]
    return value, size


def get_short(data, offset=0):
    size = offset + 2
    value = struct.unpack('<H', data[offset:size])[0]
    return value, size


def get_long(data, offset=0):
    size = offset + 4
    value = struct.unpack('<I', data[offset:size])[0]
    return value, size


def get_float(data, offset=0):
    size = offset + 4
    value = struct.unpack('<f', data[offset:size])[0]
    return value, size


def get_bytes(data, offset=0, count=1):
    size = offset + count
    values = struct.unpack('<' + 'B' * count, data[offset:size])
    return values, size


def get_shorts(data, offset=0, count=1):
    size = offset + count * 2
    values = struct.unpack('<' + 'H' * count, data[offset:size])
    return values, size


def get_longs(data, offset=0, count=1):
    size = offset + count * 4
    values = struct.unpack('<' + 'I' * count, data[offset:size])
    return values, size


def get_floats(data, offset=0, count=1):
    size = offset + count * 4
    values = struct.unpack('<' + 'f' * count, data[offset:size])
    return values, size


def _clsid(clsid):
    """Converts a CLSID to a readable string."""
    assert len(clsid) == 16
    if not clsid.strip(b"\0"):
        return ""
    return (("%08X-%04X-%04X-%02X%02X-" + "%02X" * 6) %
            ((i32(clsid, 0), i16(clsid, 4), i16(clsid, 6)) +
            tuple(map(i8, clsid[8:16]))))


###############
# DATA IMPORT #
###############

def is_maxfile(filename):
    """Test if file is a MAX OLE2 container."""
    if hasattr(filename, 'read'):
        header = filename.read(len(MAGIC))
        filename.seek(0)
    elif isinstance(filename, bytes) and len(filename) >= MIN_FILE_SIZE:
        header = filename[:len(MAGIC)]
    else:
        with open(filename, 'rb') as fp:
            header = fp.read(len(MAGIC))
    if header == MAGIC:
        return True
    else:
        return False


class MaxStream(io.BytesIO):
    """Returns an instance of the BytesIO class as read-only file object."""
    def __init__(self, fp, sect, size, offset, sectorsize, fat, filesize):
        if size == UNKNOWN_SIZE:
            size = len(fat) * sectorsize
        nb_sectors = (size + (sectorsize - 1)) // sectorsize

        data = []
        for i in range(nb_sectors):
            try:
                fp.seek(offset + sectorsize * sect)
            except:
                break
            sector_data = fp.read(sectorsize)
            data.append(sector_data)
            try:
                sect = fat[sect] & FREESECT
            except IndexError:
                break
        data = b"".join(data)
        if len(data) >= size:
            data = data[:size]
            self.size = size
        else:
            self.size = len(data)
        io.BytesIO.__init__(self, data)


class MaxFileDirEntry:
    """Directory Entry for a stream or storage."""
    STRUCT_DIRENTRY = '<64sHBBIII16sIQQIII'
    DIRENTRY_SIZE = 128
    assert struct.calcsize(STRUCT_DIRENTRY) == DIRENTRY_SIZE

    def __init__(self, entry, sid, maxfile):
        self.sid = sid
        self.maxfile = maxfile
        self.kids = []
        self.kids_dict = {}
        self.used = False
        (
            self.name_raw,
            self.namelength,
            self.entry_type,
            self.color,
            self.sid_left,
            self.sid_right,
            self.sid_child,
            clsid,
            self.dwUserFlags,
            self.createTime,
            self.modifyTime,
            self.isectStart,
            self.sizeLow,
            self.sizeHigh
        ) = struct.unpack(MaxFileDirEntry.STRUCT_DIRENTRY, entry)

        if self.namelength > 64:
            self.namelength = 64
        self.name_utf16 = self.name_raw[:(self.namelength - 2)]
        self.name = maxfile._decode_utf16_str(self.name_utf16)
        # print('DirEntry SID=%d: %s' % (self.sid, repr(self.name)))
        if maxfile.sectorsize == 512:
            self.size = self.sizeLow
        else:
            self.size = self.sizeLow + (int(self.sizeHigh) << 32)
        self.clsid = _clsid(clsid)
        self.is_minifat = False
        if self.entry_type in (ROOT_STORE, MAX_STREAM) and self.size > 0:
            if self.size < maxfile.minisectorcutoff \
                    and self.entry_type == MAX_STREAM:  # only streams can be in MiniFAT
                self.is_minifat = True
            else:
                self.is_minifat = False
            maxfile._check_duplicate_stream(self.isectStart, self.is_minifat)
        self.sect_chain = None

    def build_sect_chain(self, maxfile):
        if self.sect_chain:
            return
        if self.entry_type not in (ROOT_STORE, MAX_STREAM) or self.size == 0:
            return
        self.sect_chain = list()
        if self.is_minifat and not maxfile.minifat:
            maxfile.loadminifat()
        next_sect = self.isectStart
        while next_sect != ENDOFCHAIN:
            self.sect_chain.append(next_sect)
            if self.is_minifat:
                next_sect = maxfile.minifat[next_sect]
            else:
                next_sect = maxfile.fat[next_sect]

    def build_storage_tree(self):
        if self.sid_child != FREESECT:
            self.append_kids(self.sid_child)
            self.kids.sort()

    def append_kids(self, child_sid):
        if child_sid == FREESECT:
            return
        else:
            child = self.maxfile._load_direntry(child_sid)
            if child.used:
                return
            child.used = True
            self.append_kids(child.sid_left)
            name_lower = child.name.lower()
            self.kids.append(child)
            self.kids_dict[name_lower] = child
            self.append_kids(child.sid_right)
            child.build_storage_tree()

    def __eq__(self, other):
        return self.name == other.name

    def __lt__(self, other):
        return self.name < other.name

    def __ne__(self, other):
        return not self.__eq__(other)

    def __le__(self, other):
        return self.__eq__(other) or self.__lt__(other)


class ImportMaxFile:
    """Representing an interface for importing .max files."""
    def __init__(self, filename=None):
        self._filesize = None
        self.byte_order = None
        self.directory_fp = None
        self.direntries = None
        self.dll_version = None
        self.fat = None
        self.first_difat_sector = None
        self.first_dir_sector = None
        self.first_mini_fat_sector = None
        self.fp = None
        self.header_clsid = None
        self.header_signature = None
        self.mini_sector_shift = None
        self.mini_sector_size = None
        self.mini_stream_cutoff_size = None
        self.minifat = None
        self.minifatsect = None
        self.minisectorcutoff = None
        self.minisectorsize = None
        self.ministream = None
        self.minor_version = None
        self.nb_sect = None
        self.num_difat_sectors = None
        self.num_dir_sectors = None
        self.num_fat_sectors = None
        self.num_mini_fat_sectors = None
        self.reserved1 = None
        self.reserved2 = None
        self.root = None
        self.sector_shift = None
        self.sector_size = None
        self.transaction_signature_number = None
        if filename:
            self.open(filename)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def _decode_utf16_str(self, utf16_str, errors='replace'):
        unicode_str = utf16_str.decode('UTF-16LE', errors)
        return unicode_str

    def open(self, filename):
        if hasattr(filename, 'read'):
            self.fp = filename
        elif isinstance(filename, bytes) and len(filename) >= MIN_FILE_SIZE:
            self.fp = io.BytesIO(filename)
        else:
            self.fp = open(filename, 'rb')
        filesize = 0
        self.fp.seek(0, os.SEEK_END)
        try:
            filesize = self.fp.tell()
        finally:
            self.fp.seek(0)
        self._filesize = filesize
        self._used_streams_fat = []
        self._used_streams_minifat = []
        header = self.fp.read(512)
        fmt_header = '<8s16sHHHHHHLLLLLLLLLL'
        header_size = struct.calcsize(fmt_header)
        header1 = header[:header_size]
        (
            self.header_signature,
            self.header_clsid,
            self.minor_version,
            self.dll_version,
            self.byte_order,
            self.sector_shift,
            self.mini_sector_shift,
            self.reserved1,
            self.reserved2,
            self.num_dir_sectors,
            self.num_fat_sectors,
            self.first_dir_sector,
            self.transaction_signature_number,
            self.mini_stream_cutoff_size,
            self.first_mini_fat_sector,
            self.num_mini_fat_sectors,
            self.first_difat_sector,
            self.num_difat_sectors
        ) = struct.unpack(fmt_header, header1)

        self.sector_size = 2**self.sector_shift
        self.mini_sector_size = 2**self.mini_sector_shift
        if self.mini_stream_cutoff_size != 0x1000:
            self.mini_stream_cutoff_size = 0x1000
        self.nb_sect = ((filesize + self.sector_size - 1) // self.sector_size) - 1

        # file clsid
        self.header_clsid = _clsid(header[8:24])
        self.sectorsize = self.sector_size  # i16(header, 30)
        self.minisectorsize = self.mini_sector_size   # i16(header, 32)
        self.minisectorcutoff = self.mini_stream_cutoff_size  # i32(header, 56)
        self._check_duplicate_stream(self.first_dir_sector)
        if self.num_mini_fat_sectors:
            self._check_duplicate_stream(self.first_mini_fat_sector)
        if self.num_difat_sectors:
            self._check_duplicate_stream(self.first_difat_sector)

        # Load file allocation tables
        self.loadfat(header)
        self.loaddirectory(self.first_dir_sector)
        self.minifatsect = self.first_mini_fat_sector

    def close(self):
        self.fp.close()

    def _check_duplicate_stream(self, first_sect, minifat=False):
        if minifat:
            used_streams = self._used_streams_minifat
        else:
            if first_sect in (DIFSECT, FATSECT, ENDOFCHAIN, FREESECT):
                return
            used_streams = self._used_streams_fat
        if first_sect in used_streams:
            pass
        else:
            used_streams.append(first_sect)

    def sector_array(self, sect):
        ary = array.array('I', sect)
        if sys.byteorder == 'big':
            ary.byteswap()
        return ary

    def loadfat_sect(self, sect):
        if isinstance(sect, array.array):
            fat1 = sect
        else:
            fat1 = self.sector_array(sect)
        isect = None
        for isect in fat1:
            isect = isect & FREESECT
            if isect == ENDOFCHAIN or isect == FREESECT:
                break
            sector = self.getsect(isect)
            nextfat = self.sector_array(sector)
            self.fat = self.fat + nextfat
        return isect

    def loadfat(self, header):
        sect = header[76:512]
        self.fat = array.array('I')
        self.loadfat_sect(sect)
        if self.num_difat_sectors != 0:
            nb_difat_sectors = (self.sectorsize // 4) - 1
            nb_difat = (self.num_fat_sectors - 109 + nb_difat_sectors - 1) // nb_difat_sectors
            isect_difat = self.first_difat_sector
            for i in range(nb_difat):
                sector_difat = self.getsect(isect_difat)
                difat = self.sector_array(sector_difat)
                self.loadfat_sect(difat[:nb_difat_sectors])
                isect_difat = difat[nb_difat_sectors]
        if len(self.fat) > self.nb_sect:
            self.fat = self.fat[:self.nb_sect]

    def loadminifat(self):
        stream_size = self.num_mini_fat_sectors * self.sector_size
        nb_minisectors = (self.root.size + self.mini_sector_size - 1) // self.mini_sector_size
        used_size = nb_minisectors * 4
        sect = self._open(self.minifatsect, stream_size, force_FAT=True).read()
        self.minifat = self.sector_array(sect)
        self.minifat = self.minifat[:nb_minisectors]

    def getsect(self, sect):
        try:
            self.fp.seek(self.sectorsize * (sect + 1))
        except:
            print('IndexError: Sector index out of range')
        sector = self.fp.read(self.sectorsize)
        return sector

    def loaddirectory(self, sect):
        self.directory_fp = self._open(sect, force_FAT=True)
        max_entries = self.directory_fp.size // 128
        self.direntries = [None] * max_entries
        root_entry = self._load_direntry(0)
        self.root = self.direntries[0]
        self.root.build_storage_tree()

    def _load_direntry(self, sid):
        if self.direntries[sid] is not None:
            return self.direntries[sid]
        self.directory_fp.seek(sid * 128)
        entry = self.directory_fp.read(128)
        self.direntries[sid] = MaxFileDirEntry(entry, sid, self)
        return self.direntries[sid]

    def _open(self, start, size=UNKNOWN_SIZE, force_FAT=False):
        if size < self.minisectorcutoff and not force_FAT:
            if not self.ministream:
                self.loadminifat()
                size_ministream = self.root.size
                self.ministream = self._open(self.root.isectStart,
                                             size_ministream, force_FAT=True)
            return MaxStream(fp=self.ministream, sect=start, size=size,
                             offset=0, sectorsize=self.minisectorsize,
                             fat=self.minifat, filesize=self.ministream.size)
        else:
            return MaxStream(fp=self.fp, sect=start, size=size,
                             offset=self.sectorsize, sectorsize=self.sectorsize,
                             fat=self.fat, filesize=self._filesize)

    def _find(self, filename):
        if isinstance(filename, str):
            filename = filename.split('/')
        node = self.root
        for name in filename:
            for kid in node.kids:
                if kid.name.lower() == name.lower():
                    break
            node = kid
        return node.sid

    def openstream(self, filename):
        sid = self._find(filename)
        entry = self.direntries[sid]
        return self._open(entry.isectStart, entry.size)


###################
# DATA PROCESSING #
###################

class MaxChunk(object):
    """Representing a chunk of a .max file."""
    __slots__ = "superid", "types", "level", "number", "size", "data"

    def __init__(self, superid, types, level, number, size, data=None):
        self.superid = superid
        self.types = types
        self.data = data
        self.number = 0
        self.level = 0
        self.size = 0
        
    def __str__(self):
        return "%s[%4x]%04X:%s" % ("" * self.level, self.number, self.types, self.data)


class ByteArrayChunk(MaxChunk):
    """A byte array of a .max chunk."""
    def __init__(self, superid, types, level, number, size, data):
        MaxChunk.__init__(self, superid, types, level, number, size, data)
        self.superid = superid
        self.children = []

    def get_first(self, types):
        return None

    def set(self, data, fmt, start, end):
        try:
            self.data = struct.unpack(fmt, data[start:end])
        except Exception as exc:
            self.data = data
            # print('\tStructError: %s' % exc)

    def set_string(self, data):
        try:
            self.data = data.decode('UTF-16LE')
        except:
            self.data = data.decode('UTF-8', 'replace')
        finally:
            self.data = data.decode('UTF-16LE', 'ignore')

    def set_meta_data(self, data):
        metadict = {}
        try:
            mdatazip = list(zip(*[iter(data.split(b'\x00\x00\x00'))]*2))
            metadata = list(filter(lambda tpl: b'' not in tpl, mdatazip))
            for mdata in metadata:
                header = mdata[0]
                imgkey = header[-1]
                mtitle = b''.join(mdata[1].split(b'\x00')).decode('UTF-8', 'ignore')
                if (len(header) > ROOT_STORE):
                    size = len(header[:-ROOT_STORE])
                    head = struct.unpack('<' + 'IH' * int(size / 6), header[:size])
                    meta = get_longs(header, size, len(header[size:]) // 4)[0]
                    print("  metadata: %s '%s'...%s" % (hex(head[-1]), imgkey, mtitle))
                    metakey = meta[0]
                    metadict[metakey] = [(head[0], head[1])]
                elif metadict and metakey:
                    metadict[metakey].insert(-imgkey, (imgkey, mtitle))
                    print("  imgpath: %s -> '%s: %s'" % (hex(metakey), imgkey, mtitle))
        except:
            self.data = data
            # print('\tStructError: %s' % exc)
        finally:
            self.data = metadict

    def set_data(self, data):
        if (self.types in TYP_NAME):
            self.set_string(data)
        elif (self.types in TYP_LINK):
            self.set(data, '<I', 0, len(data))
        elif (self.types in TYP_REFS):
            self.set(data, '<' + 'I' * int(len(data) / 4), 0, len(data))
        elif (self.types in TYP_SHORT):
            self.set(data, '<' + 'H' * int(len(data) / 2), 0, len(data))
        elif (self.types in TYP_ARRAY):
            self.set(data, '<' + 'f' * int(len(data) / 4), 0, len(data))
        elif (self.types == 0x2510):
            self.set(data, '<' + 'f' * int(len(data) / 4 - 1) + 'I', 0, len(data))
        else:
            self.data = data


class ClassIDChunk(ByteArrayChunk):
    """The class ID subchunk of a .max chunk."""
    def __init__(self, superid, types, level, number, size, data):
        MaxChunk.__init__(self, superid, types, level, number, size, data)
        self.superid = 0x5
        self.dll = None

    def set_data(self, data):
        if (self.types == 0x2042):
            self.set_string(data)  # ClsName
        elif (self.types == 0x2060):
            self.set(data, '<IQI', 0, 16)  # DllIndex, ID, SuperID
        else:
            self.data = ":".join("%02x" % (c) for c in data)


class DirectoryChunk(ByteArrayChunk):
    """The directory chunk of a .max file."""
    def __init__(self, superid, types, level, number, size, data):
        MaxChunk.__init__(self, superid, types, level, number, size, data)
        self.superid = 0x4

    def set_data(self, data):
        if (self.types in (0x2037, 0x2039)):
            self.set_string(data)


class ContainerChunk(MaxChunk):
    """A container chunk in a .max file wich includes byte arrays."""
    def __init__(self, superid, types, level, number, size, data, primReader=ByteArrayChunk):
        MaxChunk.__init__(self, superid, types, level, number, size, data)
        self.primReader = primReader
        self.superid = superid

    def __str__(self):
        return "%s[%4x]%04X" % ("" * self.level, self.number, self.types)

    def get_first(self, types):
        for child in self.children:
            if (child.types == types):
                return child
        return None

    def set_data(self, data):
        reader = ChunkReader()
        self.children = reader.get_chunks(self.superid, data, self.level + 1, ContainerChunk, self.primReader)


class SceneChunk(ContainerChunk):
    """The scene chunk of a .max file wich includes the relevant data for blender."""
    def __init__(self, superid, types, data, number, level, size, primReader=ByteArrayChunk):
        MaxChunk.__init__(self, superid, types, data, number, level, size)
        self.primReader = primReader
        self.superid = 0x2

    def __str__(self):
        return "%s[%4x]%s" % ("" * self.level, self.number, get_cls_name(self))

    def set_data(self, data):
        # print('Scene', "%s %s" % (hex(self.types), self))
        reader = ChunkReader()
        self.children = reader.get_chunks(self.superid, data, self.level + 1, SceneChunk, ByteArrayChunk)


class ChunkReader(object):
    """The chunk reader class for decoding the byte arrays."""
    def __init__(self, name=None):
        self.name = name

    def get_chunks(self, superid, data, level, conReader, primReader):
        chunks = []
        offset = 0
        if (len(data) > ROOT_STORE and level == 0):
            root, step = get_short(data, 0)
            long, step = get_long(data, step)
            print("  reading '%s'..." % self.name, len(data))
            if (root == 0x8B1F):
                long, step = get_long(data, step)
                if (long in (0xB000000, 0xA040000, 0x8000001E)):
                    data = zlib.decompress(data, zlib.MAX_WBITS | 32)
            elif (superid in (0xA, 0xB)):
                chunk = primReader(superid, root, level, 1, len(data), data)
                chunk.set_meta_data(data)
                return [chunk]
        while offset < len(data):
            offset, chunk = self.get_next_chunk(superid, data, offset, level,
                                                len(chunks), conReader, primReader)
            chunks.append(chunk)
        return chunks

    def get_next_chunk(self, superid, data, offset, level, number, conReader, primReader):
        header = 6
        typ, siz = struct.unpack("<Hi", data[offset:offset + header])
        chunksize = siz & UNKNOWN_SIZE
        if (siz == 0):
            siz, = struct.unpack("<q", data[offset + header:offset + header + 8])
            header += 8
            chunksize = siz & MAXFILE_SIZE
        if (siz < 0):
            chunk = conReader(superid, typ, level, number, chunksize, data, primReader)
        else:
            chunk = primReader(superid, typ, level, number, chunksize, data)
        chunkdata = data[offset + header:offset + chunksize]
        chunk.set_data(chunkdata)
        return offset + chunksize, chunk


class Mesh3d(object):
    """Class representing a editable poly mesh object."""
    def __init__(self):
        self.verts = []
        self.faces = []
        self.polys = []
        self.cords = []
        self.uvids = []
        self.maps = []
        self.mats = []
        self.smoothing = []
        self.points = None
        self.tris = None

    def __str__(self):
        coordsize = [len(crds) // 3 for crds in self.cords]
        return "[%d-%s][%d][%d-%s]" % (len(self.verts) // 3,
                                       '/'.join("%d" % c for c in coordsize),
                                       len(self.polys) // 2, len(self.faces),
                                       '/'.join("%d" % len(u) for u in self.uvids))

    def set(self, indices):
        for point in indices:
            ply = point.points
            key = point.group
            self.mats.append(key)
            self.smoothing.append(point.flag3 if point.flags & 0x10 else 0)
            self.faces.append(ply)


class Point3d(object):
    """Class representing a three dimensional vector plus pointflag."""
    def __init__(self):
        self.points = None
        self.flags = 0
        self.group = 0
        self.flag1 = 0
        self.flag2 = 0
        self.flag3 = 0
        self.fbits = []

    def __str__(self):
        return "[%s]:'%X'%x,%x,%x[%s]" % ('/'.join("%d" % p for p in self.points),
                                         self.group, self.flag1, self.flag2, self.flag3,
                                         ','.join("%x" % f for f in self.fbits))


class Material(object):
    """Representing a material chunk of a scene chunk."""
    def __init__(self):
        self.data = {}

    def set(self, name, value):
        self.data[name] = value

    def get(self, name, default=None):
        value = None
        if (name in self.data):
            value = self.data[name]
        if (value is None):
            return default
        return value


def get_node(index):
    if isinstance(index, tuple):
        index = index[0]
    global SCENE_LIST
    if (index < len(SCENE_LIST[0].children)):
        return SCENE_LIST[0].children[index]
    return None


def get_node_parent(node):
    parent = None
    if (node):
        chunk = node.get_first(0x0960)
        if (chunk and len(chunk.data) > 3):
            idx, offset = get_long(chunk.data, 0)
            parent = get_node(idx)
    return parent


def get_node_name(node):
    if (node):
        name = node.get_first(0x0962)
        if (name):
            return name.data
    return node.__class__.__name__


def get_class(chunk):
    global CLS_DIR3_LIST
    if chunk and (chunk.types < len(CLS_DIR3_LIST)):
        return CLS_DIR3_LIST[chunk.types]
    return None


def get_dll(chunk):
    global DLL_DIR_LIST
    dll = chunk.get_first(0x2060)
    if (dll):
        idx = dll.data[0]
        if (idx < len(DLL_DIR_LIST)):
            return DLL_DIR_LIST[idx]
    return None


def get_metadata(index):
    global META_DATA
    pathdata = META_DATA[0].data if META_DATA else None
    if pathdata:
        pathname = pathdata.get(index)
        if pathname is None:
            for key, uid in pathdata.items():
                if index in uid[2]:
                    return uid[0][1]
        else:
            return pathname[0][1]
    return pathdata


def get_guid(chunk):
    clid = get_class(chunk)
    if (clid):
        guid = clid.get_first(0x2060)
        if guid is not None:
            return guid.data[1]
    return chunk.types if chunk else 0


def get_super_id(chunk):
    clid = get_class(chunk)
    if (clid):
        suid = clid.get_first(0x2060)
        if suid is not None:
            return suid.data[2]
    return 0x0


def get_cls_name(chunk):
    clid = get_class(chunk)
    if (clid and clid.get_first(0x2042)):
        cls_name = clid.get_first(0x2042).data
        try:
            return "'%s'" % (cls_name)
        except:
            return "'%r'" % (cls_name)
    return u"%04X" % (chunk.types)


def get_references(chunk):
    references = []
    if chunk is None:
        return references
    refs = chunk.get_first(0x2034)
    if (refs):
        references = [get_node(idx) for idx in refs.data]
    return references


def get_reference(chunk):
    references = {}
    refs = chunk.get_first(0x2035)
    if (refs):
        offset = 1
        while offset < len(refs.data):
            key = refs.data[offset]
            offset += 1
            idx = refs.data[offset]
            offset += 1
            references[key] = get_node(idx)
    return references


def read_chunks(maxfile, name, conReader=ContainerChunk, primReader=ByteArrayChunk, superId=None):
    with maxfile.openstream(name) as file:
        scene = file.read()
        reader = ChunkReader(name)
        return reader.get_chunks(superId, scene, 0, conReader, primReader)


def read_class_data(maxfile, filename):
    global CLS_DATA
    CLS_DATA = read_chunks(maxfile, 'ClassData', superId=6)


def read_class_directory(maxfile, filename):
    global CLS_DIR3_LIST
    try:
        CLS_DIR3_LIST = read_chunks(maxfile, 'ClassDirectory3', ContainerChunk, ClassIDChunk)
    except:
        CLS_DIR3_LIST = read_chunks(maxfile, 'ClassDirectory', ContainerChunk, ClassIDChunk)
    for clsdir in CLS_DIR3_LIST:
        clsdir.dll = get_dll(clsdir)


def read_config(maxfile, filename):
    global CONFIG
    CONFIG = read_chunks(maxfile, 'Config', superId=7)


def recovery_document_summary_render_data(maxfile):
    """Read the OLE DocumentSummaryInformation heading/data vectors safely.

    Max stores File Properties > Render Data as a group within property IDs
    12 (heading pairs) and 13 (document parts). It is saved-file metadata,
    and may be stale; it is not a live Max evaluation.
    """
    try:
        with maxfile.openstream('\x05DocumentSummaryInformation') as stream:
            data = stream.read()
        if len(data) < 48 or data[:2] != b'\xfe\xff': return None
        sections = struct.unpack_from('<I', data, 24)[0]
        if not 1 <= sections <= 16 or len(data) < 28 + sections * 20: return None
        # FMTID_DocSummaryInformation, in OLE GUID byte order.
        expected = bytes.fromhex('02d5cdd59c2e1b10939708002b2cf9ae')
        section_pos = None
        for i in range(sections):
            start = 28 + i * 20
            if data[start:start + 16] == expected:
                section_pos = struct.unpack_from('<I', data, start + 16)[0]
                break
        if section_pos is None or section_pos + 8 > len(data): return None
        size, count = struct.unpack_from('<II', data, section_pos)
        if size < 8 or section_pos + size > len(data) or count > 4096 or 8 + count*8 > size: return None
        sec = data[section_pos:section_pos + size]
        props = {}
        for i in range(count):
            key, offset = struct.unpack_from('<II', sec, 8+i*8)
            if offset + 8 <= len(sec) and key in (12, 13): props[key] = offset
        def read_vec(offset, variant):
            if offset is None: return None
            typ, number = struct.unpack_from('<II', sec, offset)
            if typ != (0x100c if variant else 0x101e) or number > 100000: return None
            at = offset + 8
            values = []
            for _ in range(number):
                kind = 0x1e
                if variant:
                    if at + 4 > len(sec): return None
                    kind = struct.unpack_from('<I', sec, at)[0]; at += 4
                if kind == 3:
                    if at + 4 > len(sec): return None
                    values.append(struct.unpack_from('<i', sec, at)[0]); at += 4
                elif kind == 0x1e:
                    if at + 4 > len(sec): return None
                    n = struct.unpack_from('<I', sec, at)[0]; at += 4
                    if n < 1 or n > 1048576 or at + n > len(sec): return None
                    raw = sec[at:at+n]
                    if not raw.endswith(b'\x00'): return None
                    values.append(raw.rstrip(b'\x00').decode('utf-8', errors='replace'))
                    at += (n + 3) & ~3
                    if at > len(sec): return None
                else: return None
            return values
        headings = read_vec(props.get(12), True)
        parts = read_vec(props.get(13), False)
        if not headings or parts is None or len(headings) % 2: return None
        cursor = 0
        for i in range(0, len(headings), 2):
            label, number = headings[i:i+2]
            if not isinstance(label, str) or not isinstance(number, int) or number < 0 or cursor + number > len(parts): return None
            group = parts[cursor:cursor+number]; cursor += number
            if label == 'Render Data':
                result = {}
                for item in group:
                    key, sep, value = item.partition('=')
                    if sep and key not in result: result[key] = value
                return result
    except (OSError, ValueError, TypeError, IndexError, struct.error):
        return None
    return None


def read_render_config(maxfile, filename):
    """Inspect the sections that would hold render configuration and record what was
    found, so the limitation is reported honestly rather than assumed.

    This importer does NOT extract render values (resolution, pixel aspect, frame
    range, frame rate, output renderer); there is no Blender-equivalent transfer for
    them yet. It only records structural facts about the source sections (whether
    SaveConfigData / Config are present and how many chunks they hold) so the note
    reflects the actual file instead of a hardcoded claim.
    """
    # SaveConfigData is a raw chunk stream, not superId-1 scene data.
    # Preserve bounded records without guessing their undocumented meanings.
    records = []
    try:
        with maxfile.openstream('SaveConfigData') as stream:
            raw = stream.read()
        pos = 0
        while pos < len(raw):
            if len(raw) - pos < 6:
                raise ValueError('truncated chunk header')
            chunk_id, size = struct.unpack_from('<HI', raw, pos)
            if size < 6 or pos + size > len(raw):
                raise ValueError('invalid chunk size')
            records.append({'id': hex(chunk_id), 'data_hex': raw[pos+6:pos+size].hex()})
            pos += size
        save_desc = 'holds %d raw record(s)' % len(records) if records else 'is empty'
        RECOVERY_SCENE_INFO['save_config_records'] = records
    except (OSError, ValueError, struct.error, KeyError) as exc:
        save_desc = 'could not be decoded (%s)' % type(exc).__name__
        RECOVERY_SCENE_INFO['save_config_records'] = None
    cfg = CONFIG
    cfg_desc = 'holds %d chunk(s)' % len(cfg) if cfg else 'is empty'
    RECOVERY_SCENE_INFO['render_config'] = {'document_summary': recovery_document_summary_render_data(maxfile)}
    RECOVERY_SCENE_INFO['render_config_note'] = (
        'DocumentSummaryInformation contains saved Render Data metadata when present; pixel aspect and frame range may require further validation. '
        'SaveConfigData %s; raw records are preserved without assuming their meanings. '
        'Config %s. Render settings may be stored elsewhere.' % (save_desc, cfg_desc))



def read_directory(maxfile, filename):
    global DLL_DIR_LIST
    DLL_DIR_LIST = read_chunks(maxfile, 'DllDirectory', ContainerChunk, DirectoryChunk)


def read_video_postqueue(maxfile, filename):
    global VID_PST_QUE
    VID_PST_QUE = read_chunks(maxfile, 'VideoPostQueue', superId=8)


def calc_point(data):
    points = []
    long, offset = get_long(data, 0)
    while (offset < len(data)):
        val, offset = get_long(data, offset)
        flt, offset = get_floats(data, offset, 3)
        points.extend(flt)
    return points


def calc_point_float(data):
    points = []
    long, offset = get_long(data, 0)
    while (offset < len(data)):
        flt, offset = get_floats(data, offset, 3)
        points.extend(flt)
    return points


def calc_point_3d(chunk):
    data = chunk.data
    count, offset = get_long(data, 0)
    pointlist = []
    while (offset < len(data)):
        pt = Point3d()
        long, offset = get_long(data, offset)
        pt.points, offset = get_longs(data, offset, long)
        pt.flags, offset = get_short(data, offset)
        if ((pt.flags & 0x01) != 0):
            (pt.flag1, pt.flag2), offset = get_shorts(data, offset, 2)
        if pt.flags & 0x02: offset += 4*((long+31)//32)
        if pt.flags & 0x04: offset += 4*((long+31)//32)
        if ((pt.flags & 0x08) != 0):
            pt.group, offset = get_short(data, offset)
        if ((pt.flags & 0x10) != 0):
            pt.flag3, offset = get_long(data, offset)
        if ((pt.flags & 0x20) != 0):
            pt.fbits, offset = get_longs(data, offset, 2 * (long - 3))
        if (len(pt.points) > 0):
            pointlist.append(pt)
    return pointlist


def get_point(floatval, default=0.0):
    uid = get_guid(floatval)
    if (uid == 0x2007):  # Bezier-Float
        flv = floatval.get_first(0x7127)
        if (flv):
            try:
                return flv.get_first(0x2501).data[0]
            except:
                print("SyntaxError: %s - assuming 0.0!\n" % (floatval))
        return default
    if (uid == FLOAT_POINT):  # Float Wire
        flv = get_references(floatval)[0]
        return get_point(flv)
    else:
        return default


def get_point_3d(chunk, default=0.0):
    floats = []
    if (chunk):
        refs = get_references(chunk)
        for fl in refs:
            flt = get_point(fl, default)
            if (fl is not None):
                floats.append(flt)
    return floats


def get_point_array(values):
    verts = []
    if len(values) >= 4:
        count, offset = get_long(values, 0)
        while (count > 0):
            floats, offset = get_floats(values, offset, 3)
            verts.extend(floats)
            count -= 1
    return verts


def get_mesh_polys(data):
    count, offset = get_long(data, 0)
    polygons = []
    mats = []
    while count > 0:
        poly, offset = get_longs(data, offset, 3)
        edge, offset = get_long(data, offset)
        (flag, mat), offset = get_shorts(data, offset, 2)
        polygons.append(poly)
        mats.append(mat)
        count -= 1
    return polygons, mats


def get_face_chunks(chunk):
    faceflags = get_long(chunk.data)
    facechunk = chunk.get_first(0x0110)
    matlchunk = chunk.get_first(0x0130)
    size, step = get_long(facechunk.data)
    face, step = get_longs(facechunk.data, step, size)
    matid = get_short(matlchunk.data)[0] if matlchunk else 0
    return face, matid


def get_poly_data(chunk):
    offset = 0
    polylist = []
    data = chunk.data
    while (offset < len(data)):
        count, offset = get_long(data, offset)
        points, offset = get_longs(data, offset, count)
        polylist.append(points)
    return polylist


def get_poly_loops(chunk):
    looplist = []
    data = chunk.data
    counts, offset = get_long(data)
    while (offset < len(data)):
        count, offset = get_long(data, offset)
        point, offset = get_longs(data, offset, 2)
        (lp, sp), offset = get_longs(data, offset, 2)
        flags, offset = get_long(data, offset)
        loops = (*point, lp) if sp == FREESECT else point + (lp, sp)
        looplist.append(loops)
    return looplist


def get_uvw_coords(chunk):
    offset = 0
    uvindex = []
    data = chunk.data
    while (offset < len(data)):
        idx, offset = get_long(data, offset)
        uvindex.append(idx)
    cnt = uvindex.pop(0)
    facelist = list(zip(*[iter(uvindex)]*3))
    uvindex.clear()
    return facelist


def get_tri_data(chunk):
    vindex = []
    data = chunk.data
    head, offset = get_long(data)
    while (offset < head):
        idx, offset = get_long(data, offset)
        vindex.append(idx)
    triangles = list(zip(*[iter(vindex)]*3))
    return triangles


def get_property(properties, idx):
    for child in properties.children:
        if len(child.data) > 5 and not isinstance(child.data, tuple):
            if (get_short(child.data, 0)[0] == idx):
                return child
    return None


def get_bitmap(chunk):
    if (chunk is not None):
        pathstring = matlib = None
        parameters = get_references(chunk)
        if (len(parameters) >= 2) and parameters[1]:
            custom = parameters[1].get_first(0x3)
            if (custom is not None):
                pathchunk = custom.get_first(0x1230)
                pathlink = custom.get_first(0x1260)
                if (pathchunk and pathchunk.data):
                    pathstring = pathchunk.data
                elif (pathlink and pathlink.children):
                    matlib = pathlink.children[0]
            else:
                references = get_references(parameters[1])
                for reference in references:
                    if reference is not None:
                        for ref in reference.children:
                            imglink = ref.get_first(0x1260)
                            if imglink and imglink.children:
                                matlib = imglink.children[0]
                if matlib is None:
                    for block in parameters[1].children:
                        if (block.children and get_guid(block) == 0x3333):
                            matlib = block.children[0]
        if (matlib and matlib.data):
            idsize = len(matlib.data[:-4])
            metaidx = get_longs(matlib.data, idsize, len(matlib.data[idsize:]) // 4)[0]
            pathstring = get_metadata(metaidx[0])
        return pathstring
    return None


def get_texmap(chunk):
    texpath = None
    parameters = get_references(chunk)
    attributes = get_references(parameters[0])
    properties = get_references(attributes[1])
    for prop in properties:
        propname = next(
            (pc.data.decode("UTF-16", "ignore") for pc in prop.children if pc.types == 1), None)
        if propname == "filename":
            view = next(
                (ck.children[3] for ck in prop.children if ck.types == 3), None)
            if view:
                uid = get_long(view.children[0].data, 0)[0] 
                texpath = get_metadata(uid)
    return texpath


def get_material_name(reference):
    mtlname = ""
    name_chunk = reference.get_first(0x100)
    if name_chunk:
        # Material base containers may expose an already decoded UTF-16 name.
        name = name_chunk.get_first(0x4001) if hasattr(name_chunk, 'get_first') else None
        if name and isinstance(name.data, str):
            return name.data
        split_data = name_chunk.data.split(b'@')
        if len(split_data) >= 2:
            splitname = b''.join(split_data[1].split(b'\x00'))
            mtlname = splitname.decode("UTF-8", "ignore")
    return mtlname


def get_rgb(colors, idx):
    prop = get_property(colors, idx)
    if (prop is not None):
        siz = len(prop.data) - 16
        rgb, offset = get_floats(prop.data, siz, 3)
        return (rgb[0], rgb[1], rgb[2])
    return None


def get_color(colors, idx):
    prop = get_property(colors, idx)
    if (prop is not None):
        siz = len(prop.data) - 12
        col, offset = get_floats(prop.data, siz, 3)
        return (col[0], col[1], col[2])
    return None


def get_value(value, idx):
    prop = get_property(value, idx)
    if (prop is not None):
        siz = len(prop.data) - 4
        val, offset = get_float(prop.data, siz)
        return val
    return None


def get_parameter(values, fmt):
    if (fmt == 0x1):
        siz = len(values.data) - 12
        para, offset = get_floats(values.data, siz, 3)
    else:
        siz = len(values.data) - 4
        para, offset = get_float(values.data, siz)
    return para


def get_standard_material(refs):
    material = None
    try:
        if (len(refs) > 2):
            texmap = refs[1]
            colors = refs[2]
            material = Material()
            parameter = get_references(colors)[0]
            bitmap = get_bitmap(get_reference(texmap).get(3))
            glossmap = get_bitmap(get_reference(texmap).get(7))
            transmap = get_bitmap(get_reference(texmap).get(13))
            normalmap = get_bitmap(get_reference(texmap).get(17))
            material.set('ambient', get_color(parameter, 0x00))
            material.set('diffuse', get_color(parameter, 0x01))
            material.set('specular', get_color(parameter, 0x02))
            material.set('shinines', get_value(parameter, 0x0B))
            material.set('emissive', get_color(parameter, 0x08))
            parablock = refs[4]  # ParameterBlock2
            material.set('glossines', get_value(parablock, 0x02))
            material.set('metallic', get_value(parablock, 0x05))
            material.set('refraction', get_value(parablock, 0x06))
            material.set('opacity', get_value(parablock, 0x01))
            if (bitmap is not None):
                material.set('bitmap', Path(bitmap).name)
            if (glossmap is not None):
                material.set('glossmap', Path(glossmap).name)
            if (transmap is not None):
                material.set('transmap', Path(transmap).name)
            if (normalmap is not None):
                material.set('normalmap', Path(normalmap).name)
    except Exception as exc:
        print("\t'StandardMtl' Error:", exc)
    return material


def get_standard_surface(arnold):
    material = None
    try:
        if (len(arnold) >= 2):
            shader = arnold[1]
            material = Material()
            shadertree = get_references(shader)
            for shade in shadertree:
                socket_name = next(
                    (sk.data.decode("UTF-16", "ignore") for sk in shade.children if sk.types == 1), None)
                if socket_name == "base_color":
                    socket_color = next(
                        (get_parameter(sk, 1) for sk in shade.children if sk.types == 3), (0.0, 0.0, 0.0))
                    material.set('diffuse', socket_color)
                elif socket_name == "specular_color":
                    socket_color = next(
                        (get_parameter(sk, 1) for sk in shade.children if sk.types == 3), (0.0, 0.0, 0.0))
                    material.set("specular", socket_color)
                elif socket_name == "emission_color":
                    socket_color = next(
                        (get_parameter(sk, 1) for sk in shade.children if sk.types == 3), (0.0, 0.0, 0.0))
                    material.set("emissive", socket_color)
                elif socket_name == "diffuse_roughness":
                    socket_value = next(
                        (get_parameter(sk, 2) for sk in shade.children if sk.types == 3), 0.0)
                    material.set("shinines", socket_value)
                elif socket_name == "specular":
                    socket_color = next(
                        (get_parameter(sk, 2) for sk in shade.children if sk.types == 3), 0.0)
                    material.set("glossines", socket_color)
                elif socket_name == "metalness":
                    socket_color = next(
                        (get_parameter(sk, 2) for sk in shade.children if sk.types == 3), 0.0)
                    material.set("metallic", socket_color)
                elif socket_name == "opacity":
                    socket_color = next(
                        (get_parameter(sk, 2) for sk in shade.children if sk.types == 3), 0.0)
                    material.set("opacity", socket_color)
                elif socket_name == "specular_IOR":
                    socket_color = next(
                        (get_parameter(sk, 2) for sk in shade.children if sk.types == 3), 1.45)
                    material.set("refraction", socket_color)
                elif socket_name == "base_color.shader":
                    mtldata = get_references(shade)
                    if mtldata:
                        bitmap = get_texmap(mtldata[0])
                        if bitmap:
                            material.set('bitmap', Path(bitmap).name)
                elif socket_name == "specular_color.shader":
                    mtldata = get_references(shade)
                    if mtldata:
                        specmap = get_texmap(mtldata[0])
                        if specmap:
                            material.set('glossmap', Path(specmap).name)
                elif socket_name == "diffuse_roughness.shader":
                    mtldata = get_references(shade)
                    if mtldata:
                        shinmap = get_texmap(mtldata[0])
                        if shinmap:
                            material.set('shinmap', Path(shinmap).name)
                elif socket_name == "opacity.shader":
                    mtldata = get_references(shade)
                    if mtldata:
                        opacmap = get_texmap(mtldata[0])
                        if opacmap:
                            material.set('transmap', Path(opacmap).name)
                elif socket_name == "normal.shader":
                    mtldata = get_references(shade)
                    if mtldata:
                        normalmap = get_texmap(mtldata[0])
                        if normalmap:
                            material.set('normalmap', Path(normalmap).name)
    except Exception as exc:
        print("\t'StandardSurface' Error:", exc)
    return material


def get_physical_material(phys):
    """Translate audited Physical Material literals, keeping metalness separate
    from transmission and alpha. Transmission is not alpha cutout."""
    if not phys or not phys[0]:return None
    colors=phys[0];material=Material();params={}
    for c in colors.children:
        raw=c.data
        if c.types!=0x100e or not isinstance(raw,bytes) or len(raw) not in (19,31):continue
        key,kind=struct.unpack_from('<HI',raw)
        if len(raw)==31 and kind==0x17:
            value=struct.unpack_from('<4f',raw,15)
            if all(math.isfinite(v) for v in value):params[key]=value
        elif len(raw)==19 and kind in (0,1,4):
            value=struct.unpack_from('<f' if kind==0 else '<i',raw,15)[0]
            if math.isfinite(value):params[key]=value
    def unit(key,default):
        v=params.get(key,default)
        return min(1.,max(0.,v)) if isinstance(v,(int,float)) else default
    def color(key,default):
        v=params.get(key,default)
        return tuple(min(1.,max(0.,x)) for x in v[:3]) if isinstance(v,tuple) else default
    weight=unit(1,1.);metal=unit(6,0.)
    rough=unit(4,.5)
    if params.get(5)==1:rough=1.-rough
    material.set('diffuse',tuple(x*weight for x in color(2,(.5,.5,.5))))
    material.set('metallic',metal)
    material.set('shinines',1.-rough)
    material.set('glossines',unit(3,1.))
    material.set('specular',color(10,(1.,1.,1.)))
    material.set('opacity',1.) # do not turn metal or glass into alpha cutout
    material.set('transmission',unit(30,0.))
    ior=params.get(33,1.52)
    material.set('refraction',ior if isinstance(ior,(int,float)) and 1<=ior<=10 else 1.52)
    emit=unit(50,0.)
    material.set('emissive',color(51,(1.,1.,1.)))
    luminance=params.get(52,1500.)
    material.set('emission_strength',emit*max(0.,float(luminance))/1500. if isinstance(luminance,(float,int)) else emit)
    material.set('physical_parameters',params)
    # Retain existing verified-compatible base/roughness/normal bitmap lookups.
    # Do not map a physical transmission weight bitmap to alpha.
    textures=get_reference(colors)
    for key,slot in (('bitmap',1),('glossmap',2),('shinmap',4),('normalmap',21)):
        try:tex=get_bitmap(textures.get(slot))
        except (IndexError,AttributeError,TypeError,ValueError,struct.error):tex=None
        if tex is not None:material.set(key,Path(tex).name)
    material.set('physical_texture_references',[(k,str(get_cls_name(v))) for k,v in textures.items() if v])
    return material


def get_raytrace_material(rays):
    material = None
    try:
        if (len(rays) >= 2):
            colors = rays[0]
            texmap = rays[2]
            values = rays[5]
            material = Material()
            parameter = get_references(texmap)[0]
            attributes = get_references(parameter)[0]
            properties = get_references(attributes)
            for color in colors.children:
                if (color.types == 0x2) and color.get_first(0x3).data[0] == 0:
                    material.set('ambient', color.get_first(0x102).data)
                if (color.types == 0x2) and color.get_first(0x3).data[0] == 3:
                    material.set('diffuse', color.get_first(0x102).data)
                if (color.types == 0x2) and color.get_first(0x3).data[0] == 7:
                    material.set('emissive', color.get_first(0x102).data)
                if (color.types == 0x2) and color.get_first(0x3).data[0] == 14:
                    material.set('specular', color.get_first(0x102).data)
            material.set('shinines', get_value(values, 0x01))
            material.set('metallic', get_value(values, 0x02))
            material.set('glossines', get_value(values, 0x03))
            material.set('opacity', 1.0 - get_value(values, 0x04))
    except Exception as exc:
        print("\t'RaytraceMtl' Error:", exc)
    return material


def get_vray_material(vray):
    material = Material()
    try:
        parameter = vray.get(1)
        bitmap = get_bitmap(vray.get(7))
        shinmap = get_bitmap(vray.get(8))
        glossmap = get_bitmap(vray.get(11))
        transmap = get_bitmap(vray.get(19))
        normal = get_references(vray.get(10))
        material.set('diffuse', get_color(parameter, 0x01))
        material.set('specular', get_color(parameter, 0x02))
        material.set('shinines', get_value(parameter, 0x03))
        material.set('emissive', get_color(parameter, 0x33))
        material.set('glossines', get_value(parameter, 0x06))
        material.set('metallic', get_value(parameter, 0x19))
        material.set('refraction', get_value(parameter, 0x09))
        material.set('opacity', 1.0 - get_value(parameter, 0x1D))
        if (bitmap is not None):
            material.set('bitmap', Path(bitmap).name)
        if (shinmap is not None):
            material.set('shinmap', Path(shinmap).name)
        if (glossmap is not None):
            material.set('glossmap', Path(glossmap).name)
        if (transmap is not None):
            material.set('transmap', Path(transmap).name)
        if (normal and len(normal) > 0):
            material.set('strength', get_value(parameter, 0x06))
            refs = get_references(normal[0])
            if refs:
                normalmap = get_bitmap(refs[0])
                if (normalmap is not None):
                    material.set('normalmap', Path(normalmap).name)
    except Exception as exc:
        print("\t'VrayMtl' Error:", exc)
    return material


def get_corona_material(mtl):
    material = Material()
    try:
        corona = mtl[0].children
        parameter = get_reference(mtl[0])
        bitmap = get_bitmap(parameter.get(0))
        shinmap = get_bitmap(parameter.get(1))
        glossmap = get_bitmap(parameter.get(2))
        transmap = get_bitmap(parameter.get(5))
        normal = get_references(parameter.get(6))
        material.set('diffuse', get_parameter(corona[0x03], 1))
        material.set('specular', get_parameter(corona[0x05], 1))
        material.set('shinines', get_parameter(corona[0x0D], 2))
        material.set('emissive', get_parameter(corona[0x08], 1))
        material.set('glossines', get_parameter(corona[0x0A], 2))
        material.set('metallic', get_parameter(corona[0x0E], 2))
        material.set('refraction', get_parameter(corona[0x3F], 2))
        material.set('opacity', 1.0 - get_parameter(corona[0x0B], 2))
        if (bitmap is not None):
            material.set('bitmap', Path(bitmap).name)
        if (shinmap is not None):
            material.set('shinmap', Path(shinmap).name)
        if (glossmap is not None):
            material.set('glossmap', Path(glossmap).name)
        if (transmap is not None):
            material.set('transmap', Path(transmap).name)
        if (normal and len(normal) > 0):
            values = normal[0].children
            refs = get_references(normal[0])
            if refs:
                normalmap = get_bitmap(refs[0])
                material.set('strength', get_parameter(values[0x03], 2))
                if (normalmap is not None):
                    material.set('normalmap', Path(normalmap).name)
    except Exception as exc:
        print("\t'CoronaMtl' Error:", exc)
    return material


def get_skinhair_material(mtl):
    material = Material()
    try:
        corona = mtl[0].children
        parameter = get_reference(mtl[0])
        bitmap = get_bitmap(parameter.get(0))
        shinmap = get_bitmap(parameter.get(1))
        glossmap = get_bitmap(parameter.get(5))
        transmap = get_bitmap(parameter.get(2))
        normal = get_references(parameter.get(6))
        material.set('diffuse', get_parameter(corona[0x03], 1))
        material.set('specular', get_parameter(corona[0x0A], 1))
        material.set('shinines', get_parameter(corona[0x0C], 2))
        material.set('glossines', get_parameter(corona[0x08], 2))
        material.set('refraction', get_parameter(corona[0x0B], 2))
        material.set('opacity', 1.0 - get_parameter(corona[0x15], 2))
        if (bitmap is not None):
            material.set('bitmap', Path(bitmap).name)
        if (shinmap is not None):
            material.set('shinmap', Path(shinmap).name)
        if (glossmap is not None):
            material.set('glossmap', Path(glossmap).name)
        if (transmap is not None):
            material.set('transmap', Path(transmap).name)
        if (normal and len(normal) > 0):
            values = normal[0].children
            refs = get_references(normal[0])
            if refs:
                normalmap = get_bitmap(refs[0])
                material.set('strength', get_parameter(values[0x03], 2))
                if (normalmap is not None):
                    material.set('normalmap', Path(normalmap).name)
    except Exception as exc:
        print("\t'CoronaSkinMtl' Error:", exc)
    return material


def get_corophysical_material(mtl):
    material = Material()
    try:
        corona = mtl[0].children
        parameter = get_reference(mtl[0])
        ambient = get_references(parameter.get(0))
        color = get_references(parameter.get(2))
        bitmap = get_bitmap(ambient[0])
        if bitmap is None:
            bitmap = get_bitmap(parameter.get(0))
        shinmap = get_bitmap(parameter.get(18))
        specmap = get_bitmap(get_reference(color[0]).get(0)) if color else None
        normal = get_references(parameter.get(20))
        material.set('diffuse', get_parameter(corona[0x52], 1))
        material.set('specular', get_parameter(corona[0x09], 1))
        material.set('shinines', 1.0 - get_parameter(corona[0x0F], 2))
        material.set('glossines', get_parameter(corona[0x3B], 2))
        material.set('metallic', get_parameter(corona[0x56], 2))
        material.set('refraction', get_parameter(corona[0x1B], 2))
        material.set('opacity', get_parameter(corona[0x36], 2))
        if (bitmap is not None):
            material.set('bitmap', Path(bitmap).name)
        if (shinmap is not None):
            material.set('shinmap', Path(shinmap).name)
        if (specmap is not None):
            material.set('glossmap', Path(specmap).name)
        if (normal and len(normal) > 0):
            values = normal[0].children
            material.set('strength', get_parameter(values[0x03], 2))
            refs = get_references(normal[0])
            if refs:
                normalmap = get_bitmap(refs[0])
                if (normalmap is not None):
                    material.set('normalmap', Path(normalmap).name)
    except Exception as exc:
        print("\t'CoronaPhysicalMtl' Error:", exc)
    return material


def get_legacy_material(mtl):
    material = None
    try:
        if (len(mtl) > 1):
            colors = mtl[0]
            texmap = mtl[1]
            material = Material()
            color = colors.children
            parameter = get_reference(texmap)
            bitmap = parameter.get(3)
            material.set('ambient', color[2].get_first(0x102).data)
            material.set('diffuse', color[3].get_first(0x102).data)
            material.set('specular', color[4].get_first(0x102).data)
            material.set('glossines', get_float(color[5].get_first(0x100).data)[0])
            material.set('shinines', 1.0 - get_float(color[6].get_first(0x100).data)[0])
            material.set('opacity', 1.0 - get_float(color[7].get_first(0x100).data)[0])
            if (bitmap is not None):
                texchunk = bitmap.get_first(0x5010)
                if texchunk:
                    namechunk = texchunk.get_first(0x1230)
                    if namechunk:
                        material.set('bitmap', Path(namechunk.data).name)
    except:
        pass
    return material


def get_arch_material(ad):
    """Translate literal mental ray Arch & Design parameters into Principled inputs."""
    material = Material()
    if not ad:
        return material
    params={}
    for chunk in ad.children:
        raw=chunk.data
        if chunk.types!=0x100e or not isinstance(raw,bytes) or len(raw) not in (19,31):
            continue
        key,kind=struct.unpack_from('<HI',raw)
        if len(raw)==31 and kind==0x17:
            value=struct.unpack_from('<4f',raw,15)
            if all(math.isfinite(v) for v in value):params[key]=value
        elif len(raw)==19:
            if kind==0:
                value=struct.unpack_from('<f',raw,15)[0]
                if math.isfinite(value):params[key]=value
            elif kind in (1,4):
                params[key]=struct.unpack_from('<i',raw,15)[0]
    def unit(key,default):
        v=params.get(key,default)
        return min(1.0,max(0.0,v)) if isinstance(v,(int,float)) else default
    def color(key,default):
        v=params.get(key,default)
        return tuple(min(1.0,max(0.0,x)) for x in v[:3]) if isinstance(v,tuple) else default
    # The 0x1a color is translucency, not diffuse. IDs 0, 2, 5, 6,
    # 10, 11, 15, 19 and 20 match the saved material variants and FBX checks.
    source_color=color(0,(.5,.5,.5))
    weight=unit(2,1.0)
    refl=unit(11,.6)
    transmission=unit(20,0.0)
    material.set('diffuse',tuple(v*weight for v in source_color) if transmission==0 else color(15,(1,1,1)))
    material.set('shinines',math.sqrt(unit(6,1.0)))
    material.set('glossines',refl)
    material.set('specular',color(5,(1,1,1)))
    material.set('metallic',refl if params.get(10)==1 else 0.0)
    material.set('transmission',transmission)
    ior=params.get(19,1.5)
    material.set('refraction',ior if isinstance(ior,(int,float)) and 1<=ior<=10 else 1.5)
    material.set('arch_parameters',params)
    if params.get(300)==1 and params.get(301)==0:
        material.set('emissive',color(303,(1,1,1)))
        physical=params.get(302)==0
        intensity=params.get(307 if physical else 308,0.0 if physical else 1.0)
        if isinstance(intensity,(int,float)) and intensity>=0:
            material.set('emission_strength',intensity/1500.0 if physical else intensity)
            material.set('emission_source_physical',physical)
    # Preserve the identity of procedural/bitmap links for further recovery.
    # Their enable flags and map amounts require separate verification.
    material.set('arch_maps',[(k,str(get_cls_name(v))) for k,v in get_reference(ad).items() if v])
    return material


def adjust_material(filename, search, obj, mat):
    material = mtl_id = mtl_name = None
    dirname = os.path.dirname(filename)
    if (mat is not None):
        uid = get_guid(mat)
        if (uid == 0x0002):  # Standard
            mtl_id = mat.get_first(0x4000)
            refs = get_references(mat)
            material = get_standard_material(refs)
        elif (uid == 0x0006):  # Legacy
            mtl_id = mat.get_first(0x4000)
            refs = get_references(mat)
            material = get_legacy_material(refs)
        elif (uid == VRAY_MTL):  # VRayMtl
            mtl_id = mat.get_first(0x5431)
            refs = get_reference(mat)
            if refs:
                material = get_vray_material(refs)
        elif (uid == CORO_MTL):  # CoronaMtl
            mtl_id = mat.get_first(0x0FA0)
            refs = get_references(mat)
            material = get_corona_material(refs)
        elif (uid == PHYS_MTL):  # PhysicalMtl
            id_chunk = mat.get_first(0x100)
            mtl_name = id_chunk.get_first(0x4001).data
            refs = get_references(mat)
            material = get_physical_material(refs)
        elif (uid == RAYT_MTL):  # RaytraceMtl
            mtl_name = get_material_name(mat)
            refs = get_references(mat)
            material = get_raytrace_material(refs)
        elif (uid == SURF_MTL):  # StandardSurface
            mtl_name = get_material_name(mat)
            refs = get_references(mat)
            shaders = get_references(refs[0])
            material = get_standard_surface(shaders)
        elif (uid in {HAIR_MTL, SKIN_MTL}):  # CoronaSkinMtl
            mtl_id = mat.get_first(0x0FA0)
            refs = get_references(mat)
            material = get_skinhair_material(refs)
        elif (uid == COPHY_MTL):  # CoronaPhysicalMtl
            refs = get_references(mat)
            mtl_id = mat.get_first(0x0FA0)
            material = get_corophysical_material(refs)
        elif (uid == LAYER_MTL):  # CoronaLayeredMtl
            refs = get_references(mat)
            layers = get_reference(refs[0])
            mtl_id = mat.get_first(0x0FA0)
            for layer in layers.values():
                material = adjust_material(filename, search, obj, layer)
        elif (uid in {SHEL_MTL, VTWO_MTL}):  # VRay2SidedMtl
            sides = get_references(mat)
            for side in sides:
                material = adjust_material(filename, search, obj, side)
        elif (uid == ARCH_MTL):  # Arch
            mtl_name = get_material_name(mat)
            refs = get_references(mat)
            material = get_arch_material(refs[0])
        elif (uid == 0x0200):  # Multi/Sub-Object
            refs = get_references(mat)
            if not refs:
                rf = get_reference(mat)
                refs = list(rf.values())
            for ref in refs:
                if (ref is not None):
                    material = adjust_material(filename, search, obj, ref)
        if (obj is not None) and (material is not None):
            if mtl_name is None:
                matname = mtl_id.children[0].data if mtl_id else get_cls_name(mat)
            else:
                matname = mtl_name
            # Make material name unique by appending bitmap name if available
            # This prevents multiple different materials with the same name from being treated as one
            texname = material.get('bitmap', None)
            if texname is not None:
                matname = f"{matname}_{Path(texname).stem}"
            import hashlib,json
            fingerprint=hashlib.sha256(json.dumps([uid,matname,material.data,dirname if texname else ''],
                sort_keys=True,default=str).encode()).hexdigest()
            objMaterial = bpy.data.materials.get(matname)
            if objMaterial is not None and objMaterial.get('max_material_fingerprint')!=fingerprint:
                objMaterial=next((item for item in bpy.data.materials if item.get('max_material_fingerprint')==fingerprint),None)
            if objMaterial is None:
                objMaterial = bpy.data.materials.new(matname)
                objMaterial['max_material_fingerprint']=fingerprint
            objMaterial['max_source_material_name']=str(matname)
            objMaterial['max_source_material_class']=str(get_cls_name(mat))
            obj.data.materials.append(objMaterial)
            shader = PrincipledBSDFWrapper(objMaterial, is_readonly=False)
            shader.base_color = objMaterial.diffuse_color[:3] = material.get('diffuse', (0.8, 0.8, 0.8))
            shader.specular_tint = objMaterial.specular_color[:3] = material.get('specular', (1, 1, 1))
            shader.specular = objMaterial.specular_intensity = material.get('glossines', 0.5)
            shader.roughness = objMaterial.roughness = 1.0 - material.get('shinines', 0.6)
            shader.alpha = objMaterial.diffuse_color[3] = material.get('opacity', 1.0)
            shader.metallic = objMaterial.metallic = material.get('metallic', 0.0)
            shader.emission_color = material.get('emissive', (0.0, 0.0, 0.0))
            shader.ior = material.get('refraction', 1.45)
            shader.transmission = material.get('transmission',0.0)
            shader.emission_strength = material.get('emission_strength',1.0)
            if material.get('arch_parameters') is not None:
                objMaterial['max_arch_parameters']=json.dumps(material.get('arch_parameters'),sort_keys=True)
                objMaterial['max_arch_map_references']=json.dumps(material.get('arch_maps',[]))
                objMaterial['max_arch_recovery_note']='Principled approximation; mental ray procedural maps and illumination units require comparison' 
            if material.get('physical_parameters') is not None:
                objMaterial['max_physical_parameters']=json.dumps(material.get('physical_parameters'),sort_keys=True)
                objMaterial['max_physical_texture_references']=json.dumps(material.get('physical_texture_references',[]))
                objMaterial['max_physical_recovery_note']='Physical metalness/roughness/transmission mapped separately; procedural maps and alpha cutout not fully decoded'
            texname = material.get('bitmap', None)
            shinmap = material.get('shinmap', None)
            glossmap = material.get('glossmap', None)
            transmap = material.get('transmap', None)
            normalmap = material.get('normalmap', None)
            if (texname is not None):
                image = load_image(str(texname), dirname, place_holder=False, recursive=search, check_existing=True)
                if (image is not None):
                    if image.depth in {32, 16}:
                        image.alpha_mode = 'CHANNEL_PACKED'
                    shader.base_color_texture.image = image
            if (shinmap is not None):
                image = load_image(str(shinmap), dirname, place_holder=False, recursive=search, check_existing=True)
                if (image is not None):
                    shader.roughness_texture.image = image
            if (glossmap is not None):
                image = load_image(str(glossmap), dirname, place_holder=False, recursive=search, check_existing=True)
                if (image is not None):
                    shader.specular_tint_texture.image = image
            if (normalmap is not None):
                shader.normalmap_strength = material.get('strength', 0.8)
                image = load_image(str(normalmap), dirname, place_holder=False, recursive=search, check_existing=True)
                if (image is not None):
                    shader.normalmap_texture.image = image
            if (transmap is not None):
                if (transmap == texname and shader.node_principled_bsdf.inputs[0].is_linked):
                    imgwrap = shader.base_color_texture.node_image
                    shader.material.node_tree.links.new(imgwrap.outputs[1], shader.node_principled_bsdf.inputs[4])
                else:
                    image = load_image(str(transmap), dirname, place_holder=False, recursive=search, check_existing=True)
                    if (image is not None):
                        shader.alpha_texture.image = image
            if (transmap or shader.node_principled_bsdf.inputs[4].default_value < 1.0):
                if hasattr(shader.material,'surface_render_method'):
                    shader.material.surface_render_method = 'DITHERED'
                elif hasattr(shader.material,'blend_method'):
                    shader.material.blend_method = 'HASHED' 


def get_bezier_floats(pos):
    values = []
    for controller in get_references(pos):
        literal = controller.get_first(0x2501) if controller else None
        if literal:
            values.append(literal.data[0])
        elif controller and get_guid(controller) == FLOAT_POINT:
            # Use the retained float controller as the static wire fallback.
            refs = get_references(controller)
            stored = refs[0].get_first(0x2501) if refs and refs[0] else None
            values.append(stored.data[0] if stored else get_point(controller))
        else:
            values.append(get_point(controller) if controller else 0.0)
    return values


def get_position(pos):
    position = mathutils.Vector()
    if (pos):
        uid = get_guid(pos)
        if (uid == MATRIX_POS):  # Position XYZ
            position = mathutils.Vector(get_bezier_floats(pos))
        elif (uid == 0x2008):  # Bezier Position
            position = mathutils.Vector(pos.get_first(0x2503).data)
        elif (uid == 0x442312):  # TCB Position
            position = mathutils.Vector(pos.get_first(0x2503).data)
        elif (uid == 0x4B4B1002):  # Position List
            refs = get_references(pos)
            if (len(refs) >= 3):
                return get_position(refs[0])
    return position


def max_quaternion(values):
    """Convert Max's stored XYZW left-hand rotation to Blender's quaternion."""
    x,y,z,w=values
    return mathutils.Quaternion((w,-x,-y,-z)).normalized()


def get_rotation(pos):
    rotation = mathutils.Quaternion()
    if (pos):
        uid = get_guid(pos)
        if (uid == 0x2012):  # Euler XYZ
            rot = get_bezier_floats(pos)
            rotation = mathutils.Euler((rot[0], rot[1], rot[2])).to_quaternion()
        elif (uid == 0x442313):  # TCB Rotation
            rot = pos.get_first(0x2504).data
            rotation = max_quaternion(rot)
        elif (uid == MATRIX_ROT):  # Rotation Wire
            return get_rotation(get_references(pos)[0])
        elif (uid == 0x4B4B1003):  # Rotation List
            refs = get_references(pos)
            if (len(refs) > 3):
                return get_rotation(refs[0])
    return rotation


def get_scale(pos):
    scale = mathutils.Vector((1.0, 1.0, 1.0))
    if (pos):
        uid = get_guid(pos)
        if (uid == MATRIX_SCL):  # ScaleXYZ
            pos = get_bezier_floats(pos)
        elif (uid == 0x2010):  # Bezier Scale
            scl = pos.get_first(0x2501)
            if (scl is None):
                scl = pos.get_first(0x2505)
            pos = scl.data
        elif (uid == 0x442315):  # TCB Zoom
            scl = pos.get_first(0x2501)
            if (scl is None):
                scl = pos.get_first(0x2505)
            pos = scl.data
        elif (uid == 0x4B4B1002):  # Scale List
            refs = get_references(pos)
            if (len(refs) >= 3):
                return get_scale(refs[0])
        else:
            pos = (1.0, 1.0, 1.0)
        scale = mathutils.Vector(pos[:3])
    return scale


def create_matrix(prc):
    uid = get_guid(prc)
    mtx = mathutils.Matrix.Identity(4)
    if (uid == 0x2005):  # Position/Rotation/Scale
        pos = get_position(get_references(prc)[0])
        rot = get_rotation(get_references(prc)[1])
        scl = get_scale(get_references(prc)[2])
        mtx = mathutils.Matrix.LocRotScale(pos, rot, scl)
    elif (uid == 0x9154):  # BipSlave Control
        biped = get_references(prc)[-1]
        if biped and (get_guid(biped) == BIPED_ANIM):
            ref = get_references(biped)
            scl = get_scale(get_references(ref[1])[0])
            rot = get_rotation(get_references(ref[2])[0])
            pos = get_position(get_references(ref[3])[0])
            mtx = mathutils.Matrix.LocRotScale(pos, rot, scl)
    return mtx


def get_matrix_mesh_material(node):
    refs = get_reference(node)
    if (refs):
        prs = refs.get(0, None)
        msh = refs.get(1, None)
        mat = refs.get(3, None)
        lyr = refs.get(6, None)
    else:
        refs = get_references(node)
        prs = refs[0] if len(refs) else None
        msh = refs[1] if len(refs) > 1 else None
        mat = refs[3] if len(refs) > 3 else None
        lyr = refs[6] if len(refs) > 6 else None
    return prs, msh, mat, lyr


def adjust_matrix(obj, node):
    mtx = create_matrix(node)
    obj.matrix_world = mtx @ obj.matrix_world.copy()
    return mtx


def draw_shape(name, mesh, faces):
    data = []
    loopstart = []
    looplines = loop = 0
    nb_faces = len(faces)
    for fid in range(nb_faces):
        polyface = faces[fid]
        looplines += len(polyface)
    shape = bpy.data.meshes.new(name)
    shape.vertices.add(len(mesh.verts) // 3)
    shape.loops.add(looplines)
    shape.polygons.add(nb_faces)
    shape.vertices.foreach_set("co", mesh.verts)
    for vtx in faces:
        loopstart.append(loop)
        data.extend(vtx)
        loop += len(vtx)
    shape.polygons.foreach_set("loop_start", loopstart)
    shape.loops.foreach_set("vertex_index", data)
    return shape


def draw_map(shape, channel, uvcoords, uvwids):
    # Max saved channel IDs are not sequential: e.g. -1,0,1,2,3,
    # or 1,3. Never let hidden channels replace primary texture UVs.
    if channel >= 0x80000000: channel -= 0x100000000
    name = 'UVMap' if channel == 1 else ('UVMap_%d' % (channel-1) if channel > 1 else 'MAX_MapChannel_%d' % channel)
    uvlayer = shape.uv_layers.new(name=name,do_init=False)
    if uvlayer:
        coords = [co for i, co in enumerate(uvcoords) if i % 3 in (0, 1)]
        uvcord = list(zip(coords[0::2], coords[1::2]))
        try:
            uvloops = tuple(uv for uvws in uvwids for uvid in uvws for uv in uvcord[uvid])
            uvlayer.data.foreach_set("uv", uvloops)
            if channel == 1:
                shape.uv_layers.active=uvlayer
                uvlayer.active_render=True
        except (IndexError,RuntimeError,ValueError) as exc:
            print('UV channel data mismatch:',exc)
            shape.uv_layers.remove(uvlayer)
    return shape


def create_shape(context, settings, node, mesh, mat):
    meshname = ""
    filename, obtypes, search = settings
    name = node.get_first(0x0962)
    if name is not None:
        meshname = name.data
    meshobject = draw_shape(meshname, mesh, mesh.faces)
    from . import smoothing
    smoothing.install_groups(meshobject,mesh.smoothing)
    if ('UV' in obtypes and mesh.maps):
        for idx, uvm in enumerate(mesh.maps[:len(mesh.cords)]):
            meshobject = draw_map(meshobject, uvm, mesh.cords[idx], mesh.uvids[idx])
    if meshobject.uv_layers.get('UVMap'):
        meshobject.uv_layers.active=meshobject.uv_layers['UVMap']
        meshobject.uv_layers['UVMap'].active_render=True
    meshobject.validate()
    meshobject.update()
    smoothing.apply_groups(meshobject)
    obj = bpy.data.objects.new(meshname, meshobject)
    context.view_layer.active_layer_collection.collection.objects.link(obj)
    if ('MATERIAL' in obtypes):
        adjust_material(filename, search, obj, mat)
        if len(mesh.mats)==len(meshobject.polygons) and mesh.mats:
            attr=meshobject.attributes.new('max_source_material_id','INT','FACE')
            attr.data.foreach_set('value',mesh.mats)
        if (len(mesh.mats) > 0 and mat and get_guid(mat)==0x0200):
            recovery_align_multi_slots(obj, mat)
            highest = max(mesh.mats)
            if highest < 256 and highest >= len(obj.data.materials):
                obj['max_missing_material_slots'] = highest + 1 - len(obj.data.materials)
                while len(obj.data.materials) <= highest:
                    index = len(obj.data.materials)
                    name = 'MAX unresolved material slot %d' % index
                    placeholder = bpy.data.materials.get(name) or bpy.data.materials.new(name)
                    placeholder.diffuse_color = (0.5, 0.5, 0.5, 1.0)
                    obj.data.materials.append(placeholder)
            try:
                obj.data.polygons.foreach_set("material_index", mesh.mats)
            except Exception as exc:
                print('\tArrayLengthMismatchError: %s' % exc)
    object_list.append(obj)
    return object_list


def create_dummy_object(context, node, uid):
    dummy = bpy.data.objects.new(get_node_name(node), None)
    dummy.empty_display_type = 'SINGLE_ARROW' if uid == BIPED_OBJ else 'PLAIN_AXES'
    context.view_layer.active_layer_collection.collection.objects.link(dummy)
    return dummy


def create_editable_poly(context, settings, node, msh, mat):
    polychunk = msh.get_first(0x08FE)
    created = []
    if (polychunk):
        mesh = Mesh3d()
        for child in polychunk.children:
            if isinstance(child.data, tuple):
                created = create_shape(context, settings, node, mesh, mat)
            elif (child.types == 0x0100):
                mesh.verts = calc_point(child.data)
            elif (child.types == 0x0108):
                mesh.polys = get_poly_loops(child)
            elif (child.types == 0x010A):
                mesh.tris = get_tri_data(child)
            elif (child.types == 0x011A):
                mesh.points = calc_point_3d(child)
            elif (child.types == 0x0118):
                face, matid = get_face_chunks(child) 
                mesh.faces.append(face)
                mesh.mats.append(matid)
                sg=child.get_first(0x140)
                mesh.smoothing.append(struct.unpack('<I',sg.data)[0] if sg and isinstance(sg.data,bytes) and len(sg.data)==4 else 0)
            elif (child.types == 0x0124):
                mesh.maps.append(get_long(child.data, 0)[0])
            elif (child.types == 0x0128):
                mesh.cords.append(calc_point_float(child.data))
            elif (child.types == 0x012B):
                mesh.uvids.append(get_poly_data(child))
            elif (child.types == 0x0310):
                mesh.polys = get_poly_data(child)
        if (mesh.points is not None):
            mesh.set(mesh.points)
            created += create_shape(context, settings, node, mesh, mat)
        elif (mesh.faces is not None):
            created += create_shape(context, settings, node, mesh, mat)
        elif (mesh.tris is not None) and 'UV' not in obtypes:
            created += create_shape(context, settings, node, mesh, mat)
    return created


def create_editable_mesh(context, settings, node, msh, mat):
    meshchunk = msh.get_first(0x08FE)
    created = []
    if (meshchunk):
        editmesh = Mesh3d()
        cnt = 0x0916 if (get_guid(msh) == 0x019) else 0x2394
        uvm = 0x0918 if (get_guid(msh) == 0x019) else 0x2396 
        vertex_chunk = meshchunk.get_first(0x0914)
        faceid_chunk = meshchunk.get_first(0x0912)
        if (vertex_chunk and faceid_chunk):
            editmesh.verts = get_point_array(vertex_chunk.data)
            editmesh.faces, editmesh.mats = get_mesh_polys(faceid_chunk.data)
            # SDK Face holds vertex indices, DWORD smGroup then flags/material ID.
            raw=faceid_chunk.data
            if len(raw)==4+20*len(editmesh.faces):
                editmesh.smoothing=[struct.unpack_from('<I',raw,4+20*i+12)[0] for i in range(len(editmesh.faces))]
            for chunk in meshchunk.children:
                if (chunk.types in {0x0924, 0x0959}):
                    editmesh.maps.append(get_long(chunk.data, 0)[0])
                elif (chunk.types == cnt):
                    editmesh.cords.append(get_point_array(chunk.data))
                elif (chunk.types == uvm):
                    editmesh.uvids.append(get_uvw_coords(chunk))
            created += create_shape(context, settings, node, editmesh, mat)
    return created


def recovery_old_paramblock(block):
    """Read literal old-style parameter block entries. Animated values stay unresolved."""
    params = {}
    if not block: return params
    for entry in getattr(block, 'children', []):
        if entry.types != 2: continue
        key = entry.get_first(3)
        value = entry.get_first(0x100) or entry.get_first(0x101)
        if not key or not value or not isinstance(key.data, bytes) or not isinstance(value.data, bytes): continue
        if len(key.data) != 4 or len(value.data) != 4: continue
        idx = struct.unpack('<I', key.data)[0]
        params[idx] = struct.unpack('<f' if value.types == 0x100 else '<i', value.data)[0]
    return params


def recovery_legacy_param_records(block):
    """Decode 0x100E legacy parameter records: 15-byte header + payload words.

    Record layout inferred from HexBoard_v07_07.max light/camera evidence (v28):
    u16 parameter id at offset 0, value type at offset 2, u32 storage code at
    offset 8, payload of 4-byte words from offset 15. Decode known numeric
    types; retain integer words for other types. The layout is inferred from
    sample files and the 2014 skylight ParamBlockDesc2; other classes may vary.
    """
    records = {}
    if not block: return records
    for entry in getattr(block, 'children', []):
        if entry.types != 0x100E: continue
        data = entry.data
        if not isinstance(data, (bytes, bytearray)) or len(data) < 19: continue
        pid = struct.unpack_from('<H', data, 0)[0]
        value_type = struct.unpack_from('<I', data, 2)[0]
        tcode = struct.unpack_from('<I', data, 8)[0]
        words = [data[i:i + 4] for i in range(15, len(data) - 3, 4)]
        vals = []
        for w in words:
            if value_type in (0, 7) or (value_type == 2 and len(words) == 3):
                vals.append(struct.unpack('<f', w)[0])
            else:
                vals.append(struct.unpack('<i', w)[0])
        records[pid] = (hex(tcode), vals)
    return records


def recovery_extrude_mesh(obj, amount):
    """Extrude a single planar mesh region (e.g. from an empty Edit Poly conversion).

    Max's Extrude pushes the filled cap by ``amount`` along the face normal, creating
    side walls and, with both caps on, a closed prism. Before anything is modified
    this requires: finite coordinates; face normals aligned with the first face; every
    vertex coplanar with the first face within a scaled tolerance; no loose vertices
    or wire edges; no edge shared by more than two faces; consistent winding across
    shared edges; and a single connected face region. After the extrude, every edge
    must be shared by exactly two faces (watertight) or the mesh data is left
    unchanged. Disconnected, non-coplanar, inconsistently wound and non-manifold
    inputs are rejected as unsupported; the reason is stored in
    ``max_extrude_rejected``.
    """
    if obj.type != 'MESH' or not math.isfinite(amount) or abs(amount) < 1e-9: return False
    import bmesh
    bm = bmesh.new()
    reason = None
    try:
        bm.from_mesh(obj.data)
        bm.normal_update()
        faces = list(bm.faces)
        edges = list(bm.edges)
        verts = list(bm.verts)
        if not faces:
            reason = 'no faces'
        elif any(not all(math.isfinite(c) for c in v.co) for v in verts):
            reason = 'non-finite coordinates'
        else:
            normal = mathutils.Vector(faces[0].normal)
            if normal.length < 1e-9:
                reason = 'degenerate first face'
            else:
                normal.normalize()
                diag = max(max(v.co[j] for v in verts) - min(v.co[j] for v in verts) for j in range(3))
                plane = faces[0].calc_center_median()
                tol = max(1e-4, 1e-6 * diag)
                if any(abs((v.co.x - plane.x) * normal.x + (v.co.y - plane.y) * normal.y
                           + (v.co.z - plane.z) * normal.z) > tol for v in verts):
                    reason = 'vertices not coplanar'
                elif any(f.normal.dot(normal) < 0.999 for f in faces):
                    reason = 'face normals not aligned'
                elif any(not v.link_edges for v in verts):
                    reason = 'loose vertices'
                elif any(not e.link_faces for e in edges):
                    reason = 'wire edges'
                elif any(len(e.link_faces) > 2 for e in edges):
                    reason = 'non-manifold edges'
                else:
                    bm.verts.ensure_lookup_table()
                    bm.faces.ensure_lookup_table()
                    # Winding consistency: the two faces sharing an edge must
                    # traverse it in opposite directions (face.verts is in winding order).
                    face_dirs = {}
                    for f in faces:
                        vs = f.verts
                        face_dirs[f.index] = {(vs[i].index, vs[(i + 1) % len(vs)].index)
                                              for i in range(len(vs))}
                    for e in edges:
                        if len(e.link_faces) == 2:
                            f1, f2 = e.link_faces
                            a, b = e.verts[0].index, e.verts[1].index
                            d1, d2 = face_dirs[f1.index], face_dirs[f2.index]
                            if not ((a, b) in d1 and (b, a) in d2) and not ((b, a) in d1 and (a, b) in d2):
                                reason = 'inconsistent winding'
                                break
                    if reason is None:
                        seen = {faces[0].index}
                        stack = [faces[0]]
                        while stack:
                            f = stack.pop()
                            for e in f.edges:
                                for g in e.link_faces:
                                    if g.index not in seen:
                                        seen.add(g.index)
                                        stack.append(g)
                        if len(seen) != len(faces):
                            reason = 'disconnected face regions'
        if reason is not None:
            obj['max_extrude_rejected'] = reason
            return False
        res = bmesh.ops.extrude_face_region(bm, geom=faces + edges + verts)
        moved = [g for g in res['geom'] if isinstance(g, bmesh.types.BMVert)]
        if not moved:
            reason = 'nothing extruded'
        else:
            bmesh.ops.translate(bm, vec=normal * amount, verts=moved)
            bm.normal_update()
            # A faithful extrude of a closed planar region is watertight.
            if any(len(e.link_faces) != 2 for e in bm.edges):
                reason = 'output not watertight'
        if reason is not None:
            obj['max_extrude_rejected'] = reason
            return False
        bm.to_mesh(obj.data)
        obj.data.update()
    finally:
        if bm.is_valid: bm.free()
    if 'max_extrude_rejected' in obj.keys(): del obj['max_extrude_rejected']
    obj['max_extrude_amount'] = amount
    obj['max_extrude_output_bounds'] = 'not verifiable; saved following-modifier bounds are stale'
    obj['max_recovery'] = 'Approximate planar mesh extrude (empty Edit Poly conversion + Extrude); extrude output bounds not verified'
    return True


def recovery_apply_extrude(obj, modifier):
    refs = get_references(modifier)
    params = recovery_old_paramblock(refs[0] if refs else None)
    amount = params.get(0)
    if not isinstance(amount, float) or not math.isfinite(amount): return False
    # Blender curve filling cannot independently disable either cap.
    if params.get(2) != 1 or params.get(3) != 1: return False
    if obj.type == 'MESH':
        return recovery_extrude_mesh(obj, amount)
    # Blender curve extrusion is centred; move the curve by half the Max amount.
    if obj.type != 'CURVE' or len(obj.data.splines) != 1: return False
    spline = obj.data.splines[0]
    if not spline.use_cyclic_u: return False
    obj.data.dimensions = '2D'
    obj.data.fill_mode = 'BOTH'
    obj.data.extrude = abs(amount) / 2
    obj.data.transform(mathutils.Matrix.Translation((0, 0, amount / 2)))
    obj['max_extrude_amount'] = amount
    obj['max_recovery'] = 'Approximate base shape with Max Extrude; remaining modifiers may be unsupported'
    return True


def recovery_pb2_literal(block, key, kind):
    if not block: return None
    # Reject controller references, whose values require time evaluation.
    if any(ref is not None for ref in get_references(block)): return None
    for entry in getattr(block, 'children', []):
        raw = entry.data
        if entry.types == 0x100E and isinstance(raw, bytes) and len(raw) == 19:
            if struct.unpack_from('<H', raw)[0] == key:
                return struct.unpack_from('<f' if kind == 'float' else '<i', raw, 15)[0]
    return None


def recovery_symmetry(context, obj, modifier, slot):
    """Evaluate a static Max mirror in modifier space before the object offset."""
    if obj.type != 'MESH' or obj.modifiers or obj.data.shape_keys:
        return False
    refs = get_references(modifier)
    ctx = slot.get_first(0x2510)
    if len(refs) != 2 or not all(refs) or get_guid(refs[1]) != 0x2005 or not ctx or len(ctx.data)<12:
        return False
    axis, sliced, welded, threshold, flipped = [
        recovery_pb2_literal(refs[0], i, 'float' if i==3 else 'int') for i in range(5)]
    if (axis not in (0,1,2) or any(x not in (0,1) for x in (sliced,welded,flipped))
            or threshold is None or not math.isfinite(threshold)):
        return False
    q = ctx.data
    context_tm = mathutils.Matrix(((q[0],q[3],q[6],q[9]), (q[1],q[4],q[7],q[10]),
                                   (q[2],q[5],q[8],q[11]), (0,0,0,1)))
    try:
        plane = context_tm.inverted() @ create_matrix(refs[1])
        inverse = plane.inverted()
    except ValueError:
        return False
    # For nonrigid gizmos the SDK's weld distance has a different metric.
    if not plane.to_3x3().is_orthogonal_axis_vectors or any(abs(x-1)>1e-4 for x in plane.to_scale()):
        return False
    original = obj.data
    source = original.copy()
    temp = bpy.data.objects.new('MAX symmetry evaluation', source)
    result = None
    try:
        context.collection.objects.link(temp)
        source.transform(inverse)
        mirror = temp.modifiers.new('Symmetry','MIRROR')
        mirror.use_axis = tuple(i==axis for i in range(3))
        mirror.use_bisect_axis = tuple(bool(sliced) and i==axis for i in range(3))
        mirror.use_bisect_flip_axis = tuple(bool(flipped) and i==axis for i in range(3))
        mirror.use_clip = False
        mirror.use_mirror_merge = bool(welded)
        mirror.merge_threshold = max(0.0,threshold)
        context.view_layer.update()
        graph = context.evaluated_depsgraph_get()
        result = bpy.data.meshes.new_from_object(temp.evaluated_get(graph),preserve_all_data_layers=True,depsgraph=graph)
        if not result.polygons:
            return False
        result.transform(plane)
        obj.data = result
    finally:
        bpy.data.objects.remove(temp,do_unlink=True)
        bpy.data.meshes.remove(source)
        if result is not None and not result.users:
            bpy.data.meshes.remove(result)
    if not original.users:
        bpy.data.meshes.remove(original)
    return True


def recovery_lathe(context, obj, modifier):
    if obj.type != 'CURVE': return None
    refs = get_references(modifier)
    if len(refs) < 2 or not refs[0] or not refs[1]: return None
    params = recovery_old_paramblock(refs[1])
    degrees, segments = params.get(0), params.get(1)
    # This implementation deliberately handles only full revolutions, no caps.
    if not isinstance(degrees, float) or abs(degrees - 360.0) > 0.001: return None
    if not isinstance(segments, int) or not 3 <= segments <= 256: return None
    tm = create_matrix(refs[0])
    if tm.translation.length > 1e-4: return None
    axis = tm.to_3x3() @ mathutils.Vector((0, 0, 1))
    if axis.length < 0.999: return None
    axis.normalize()
    i = max(range(3), key=lambda j: abs(axis[j]))
    if abs(axis[i]) < 0.999: return None
    depsgraph = context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph))
    if len(mesh.edges) == 0 or len(mesh.polygons) != 0:
        bpy.data.meshes.remove(mesh)
        return None
    name = obj.name
    newobj = bpy.data.objects.new(name + '_lathe', mesh)
    context.view_layer.active_layer_collection.collection.objects.link(newobj)
    for key in obj.keys(): newobj[key] = obj[key]
    for material in obj.data.materials: newobj.data.materials.append(material)
    bpy.data.objects.remove(obj, do_unlink=True)
    newobj.name = name
    mod = newobj.modifiers.new('MAX Lathe (approximate)', 'SCREW')
    mod.axis = 'XYZ'[i]
    mod.angle = math.tau if axis[i] >= 0 else -math.tau
    mod.steps = segments
    mod.render_steps = segments
    mod.use_merge_vertices = bool(params.get(5, 0))
    # Max 2014 SDK SurfrevMod PB_FLIPNORMALS=8, PB_SMOOTH=11.
    # Keep the authored reversal as an editable Screw modifier setting.
    mod.use_normal_flip = bool(params.get(8, 0))
    mod.use_smooth_shade = bool(params.get(11, 1))
    newobj['max_lathe_flip_normals'] = bool(params.get(8, 0))
    newobj['max_recovery'] = 'Lathe approximation: profile tessellated; saved flip and smoothing flags recovered; UVs and modifier axis need comparison'
    return newobj


def recovery_shell_modifier(obj, modifier):
    if obj.type != 'MESH': return False
    refs = get_references(modifier)
    if not refs: return False
    # PB2 IDs are inferred from this sample and require reference validation.
    inner = recovery_pb2_literal(refs[0], 0, 'float')
    outer = recovery_pb2_literal(refs[0], 1, 'float')
    if inner is None or outer is None or not all(math.isfinite(x) and x >= 0 for x in (inner, outer)): return False
    thickness = inner + outer
    if thickness <= 0: return False
    mod = obj.modifiers.new('MAX Shell (approximate)', 'SOLIDIFY')
    mod.thickness = thickness
    mod.offset = (outer - inner) / thickness
    obj['max_shell_amounts_inferred'] = [inner, outer]
    return True


def recovery_turbosmooth(obj, modifier):
    if obj.type != 'MESH': return False
    refs = get_references(modifier)
    levels = recovery_pb2_literal(refs[0], 0, 'int') if refs else None
    if levels is None or not 0 <= levels <= 4: return False
    mod = obj.modifiers.new('MAX TurboSmooth (approximate)', 'SUBSURF')
    mod.levels = levels
    mod.render_levels = levels
    return True


def recovery_planar_uvw(obj, modifier, slot, static_allowed=False):
    from . import uvw_projection
    if obj.type!='MESH':return False
    info=uvw_projection.parameters(sys.modules[__name__],modifier,slot)
    if info is None:return False
    kind,channel,tm,tiling,flips,cap=info
    if static_allowed and uvw_projection.static_project(obj,info):
        return ('planar','cylindrical','spherical','ball','box')[kind]
    if kind!=0:return False # live nonplanar mapping requires face-domain projection
    group = bpy.data.node_groups.new('MAX planar UVW', 'GeometryNodeTree')
    group.interface.new_socket(name='Geometry', in_out='INPUT', socket_type='NodeSocketGeometry')
    group.interface.new_socket(name='Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
    nodes, links = group.nodes, group.links
    inp=nodes.new('NodeGroupInput'); out=nodes.new('NodeGroupOutput')
    position=nodes.new('GeometryNodeInputPosition')
    combine=nodes.new('ShaderNodeCombineXYZ')
    for axis in range(2):
        sign=-1 if flips[axis] else 1
        dot=nodes.new('ShaderNodeVectorMath'); dot.operation='DOT_PRODUCT'
        dot.inputs[1].default_value=tuple(sign*.5*tiling[axis]*tm[axis][j] for j in range(3))
        links.new(position.outputs['Position'],dot.inputs[0])
        add=nodes.new('ShaderNodeMath');add.operation='ADD'
        add.inputs[1].default_value=(.5+sign*.5*tm[axis][3])*tiling[axis]
        links.new(dot.outputs['Value'],add.inputs[0]);links.new(add.outputs[0],combine.inputs[axis])
    store=nodes.new('GeometryNodeStoreNamedAttribute'); store.data_type='FLOAT2'; store.domain='CORNER'
    store.inputs['Name'].default_value=uvw_projection.map_name(channel)
    links.new(inp.outputs['Geometry'],store.inputs['Geometry']);links.new(combine.outputs[0],store.inputs['Value']);links.new(store.outputs['Geometry'],out.inputs['Geometry'])
    mod=obj.modifiers.new('MAX UVW Map (planar approximation)','NODES');mod.node_group=group
    return 'planar'


def recovery_uniform_xform(obj, modifier, slot):
    # Only the identity-context, zero-centre, uniform-scale case is supported.
    refs = get_references(modifier)
    if len(refs) < 2 or not refs[0] or not refs[1] or slot is None: return False
    local = slot.get_first(0x2510)
    if not local or not isinstance(local.data, tuple) or len(local.data) < 12: return False
    identity = (1.,0.,0.,0.,1.,0.,0.,0.,1.,0.,0.,0.)
    if any(abs(local.data[i] - identity[i]) > 1e-5 for i in range(12)): return False
    if get_position(refs[1]).length > 1e-5: return False
    matrix = create_matrix(refs[0])
    factor = matrix[0][0]
    if not math.isfinite(factor) or abs(factor) < 1e-8: return False
    expected = mathutils.Matrix.Diagonal((factor,factor,factor,1.0))
    if any(abs(matrix[i][j] - expected[i][j]) > 1e-5 for i in range(4) for j in range(4)): return False
    group = bpy.data.node_groups.new('MAX XForm uniform scale', 'GeometryNodeTree')
    group.interface.new_socket(name='Geometry', in_out='INPUT', socket_type='NodeSocketGeometry')
    group.interface.new_socket(name='Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
    inp=group.nodes.new('NodeGroupInput'); out=group.nodes.new('NodeGroupOutput')
    transform=group.nodes.new('GeometryNodeTransform')
    transform.inputs['Scale'].default_value=(factor,factor,factor)
    group.links.new(inp.outputs['Geometry'],transform.inputs['Geometry'])
    group.links.new(transform.outputs['Geometry'],out.inputs['Geometry'])
    mod=obj.modifiers.new('MAX XForm uniform scale (approximate)', 'NODES'); mod.node_group=group
    obj['max_xform_scale'] = factor
    return True


def recovery_affine_xform(obj, modifier, slot):
    """Approximate an affine gizmo with identity modifier context and centre."""
    if obj.type not in {'MESH','CURVE'} or slot is None:return False
    refs=get_references(modifier)
    if len(refs)<2 or not refs[0] or not refs[1]:return False
    local=slot.get_first(0x2510)
    if not local or not isinstance(local.data,tuple) or len(local.data)<12:return False
    identity=(1.,0.,0.,0.,1.,0.,0.,0.,1.,0.,0.,0.)
    if any(abs(local.data[i]-identity[i])>1e-5 for i in range(12)):return False
    if get_position(refs[1]).length>1e-5:return False
    matrix=create_matrix(refs[0]); location,rotation,scale=matrix.decompose()
    reconstructed=mathutils.Matrix.LocRotScale(location,rotation,scale)
    if any(not math.isfinite(matrix[i][j]) or abs(matrix[i][j]-reconstructed[i][j])>1e-5 for i in range(4) for j in range(4)):return False
    group=bpy.data.node_groups.new('MAX XForm affine','GeometryNodeTree')
    group.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry')
    group.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
    inp=group.nodes.new('NodeGroupInput');out=group.nodes.new('NodeGroupOutput');transform=group.nodes.new('GeometryNodeTransform')
    transform.inputs['Translation'].default_value=location
    transform.inputs['Rotation'].default_value=rotation.to_euler()
    transform.inputs['Scale'].default_value=scale
    group.links.new(inp.outputs['Geometry'],transform.inputs['Geometry']);group.links.new(transform.outputs['Geometry'],out.inputs['Geometry'])
    mod=obj.modifiers.new('MAX XForm affine (approximate)','NODES');mod.node_group=group
    obj['max_xform_matrix_inferred']=[matrix[i][j] for i in range(4) for j in range(4)]
    return True


def recovery_context_xform(obj, modifier, slot):
    """Recover a zero-centre affine gizmo in an invertible modifier context."""
    if obj.type not in {'MESH','CURVE'} or slot is None:return False
    refs=get_references(modifier)
    if len(refs)<2 or not refs[0] or not refs[1] or get_position(refs[1]).length>1e-5:return False
    local=slot.get_first(0x2510)
    if not local or not isinstance(local.data,tuple) or len(local.data)<12:return False
    v=local.data;ctx=mathutils.Matrix(((v[0],v[3],v[6],v[9]),(v[1],v[4],v[7],v[10]),(v[2],v[5],v[8],v[11]),(0,0,0,1)))
    try:matrix=ctx.inverted() @ create_matrix(refs[0]) @ ctx
    except ValueError:return False
    if any(not math.isfinite(matrix[i][j]) for i in range(4) for j in range(4)):return False
    location,rotation,scale=matrix.decompose()
    reconstructed=mathutils.Matrix.LocRotScale(location,rotation,scale)
    # Geometry Nodes' transform cannot represent general shear; leave it unresolved.
    if any(abs(matrix[i][j]-reconstructed[i][j])>1e-5 for i in range(4) for j in range(4)):return False
    group=bpy.data.node_groups.new('MAX XForm context','GeometryNodeTree')
    group.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry')
    group.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
    inp=group.nodes.new('NodeGroupInput');out=group.nodes.new('NodeGroupOutput');transform=group.nodes.new('GeometryNodeTransform')
    transform.inputs['Translation'].default_value=location
    transform.inputs['Rotation'].default_value=rotation.to_euler()
    transform.inputs['Scale'].default_value=scale
    group.links.new(inp.outputs['Geometry'],transform.inputs['Geometry']);group.links.new(transform.outputs['Geometry'],out.inputs['Geometry'])
    mod=obj.modifiers.new('MAX XForm context','NODES');mod.node_group=group
    obj['max_xform_matrix_context']=[matrix[i][j] for i in range(4) for j in range(4)]
    return True


def recovery_bevel_profile(context, obj, modifier, bounds, slot):
    """Approximate an open profile around a closed outline, guarded by saved bounds."""
    if obj.type != 'CURVE' or (bounds is not None and len(bounds) != 6): return None
    if len(obj.data.splines) != 1: return None
    spline = obj.data.splines[0]
    if spline.type not in {'POLY','BEZIER'} or not spline.use_cyclic_u: return None
    # Tessellate saved Bezier outlines as well as simple polygon primitives.
    # The recovered profile is admitted only for a single ordered closed loop.
    if spline.type == 'POLY':
        outline3 = [mathutils.Vector(p.co[:3]) for p in spline.points]
    else:
        temp=bpy.data.meshes.new_from_object(obj.evaluated_get(context.evaluated_depsgraph_get()))
        try:
            nverts=len(temp.vertices)
            if nverts<3 or nverts>100000 or len(temp.edges)!=nverts or temp.polygons:return None
            expected={tuple(sorted((i,(i+1)%nverts))) for i in range(nverts)}
            if {tuple(sorted(e.vertices)) for e in temp.edges} != expected:return None
            outline3=[v.co.copy() for v in temp.vertices]
        finally:bpy.data.meshes.remove(temp)
    if len(outline3)<3 or any(abs(p.z)>1e-5 for p in outline3):return None
    # Knot streams can repeat adjacent points; they do not define an edge.
    compact=[]
    for point in outline3:
        if not compact or (point-compact[-1]).length>1e-6:compact.append(point)
    if len(compact)>1 and (compact[0]-compact[-1]).length<=1e-6:compact.pop()
    if len(compact)<3:return None
    outline3=compact
    input_error=None
    if bounds is None:
        saved=slot.get_first(0x2511) if slot else None
        if not saved or not isinstance(saved.data,tuple) or len(saved.data)!=6:return None
        actual=[min(p[j] for p in outline3) for j in range(3)]+[max(p[j] for p in outline3) for j in range(3)]
        input_error=max(abs(a-b) for a,b in zip(actual,saved.data))
        if not math.isfinite(input_error) or input_error>max(0.05,max(abs(x) for x in saved.data)*0.005):return None
    outline = [mathutils.Vector((p.x,p.y)) for p in outline3]
    area = sum(outline[i].x*outline[(i+1)%len(outline)].y - outline[(i+1)%len(outline)].x*outline[i].y for i in range(len(outline)))
    if abs(area) < 1e-6: return None
    sign = 1 if area > 0 else -1
    miters=[]
    for i, p in enumerate(outline):
        a=p-outline[(i-1)%len(outline)]; b=outline[(i+1)%len(outline)]-p
        if a.length < 1e-6 or b.length < 1e-6: return None
        a.normalize(); b.normalize()
        cross = a.x*b.y-a.y*b.x
        # Concave corners are allowed only if every generated ring remains simple.
        n1=mathutils.Vector((a.y*sign,-a.x*sign)); n2=mathutils.Vector((b.y*sign,-b.x*sign))
        bis=n1+n2
        if bis.length < 1e-6: return None
        bis.normalize(); dot=bis.dot(n1)
        if dot < 0.1: return None
        miters.append(bis/dot)
    refs=get_references(modifier)
    if len(refs) < 3 or not refs[0] or not refs[1] or not refs[2] or slot is None: return None
    # Only identity gizmo and modifier context are currently understood.
    if get_guid(refs[2]) != 0x2005:return None
    gizmo=create_matrix(refs[2]); ident=mathutils.Matrix.Identity(4)
    if any(abs(gizmo[i][j]-ident[i][j])>1e-5 for i in range(4) for j in range(4)):return None
    context_chunk=slot.get_first(0x2510)
    if not context_chunk or not isinstance(context_chunk.data,tuple) or len(context_chunk.data)<12:return None
    if any(abs(context_chunk.data[i]-v)>1e-5 for i,v in enumerate((1,0,0,0,1,0,0,0,1,0,0,0))):return None
    # Native Bevel Profile parameters 1 and 2 select the two caps;
    # their profile-end correspondence reverses with the profile direction.
    params = recovery_old_paramblock(refs[0])
    if params.get(1) not in (0,1) or params.get(2) not in (0,1): return None
    profile_node=refs[1]
    _, shape, _, _=get_matrix_mesh_material(profile_node)
    if not shape or get_guid(shape) not in {0xA,0x1040}: return None
    made=recovery_splines(context,profile_node,shape)
    if not made: return None
    profile_obj=made[0]
    try:
        if len(profile_obj.data.splines)!=1 or profile_obj.data.splines[0].use_cyclic_u: return None
        nodeloca=profile_node.get_first(0x96A); noderota=profile_node.get_first(0x96B); nodesize=profile_node.get_first(0x96C)
        quats=noderota.data if noderota else (0,0,0,1)
        pivot=mathutils.Vector(nodeloca.data if nodeloca else (0,0,0))
        angle=max_quaternion(quats)
        scale=mathutils.Vector(nodesize.data[:3] if nodesize else (1,1,1))
        profile_obj.data.transform(mathutils.Matrix.LocRotScale(pivot,angle,scale))
        dg=context.evaluated_depsgraph_get()
        temporary=bpy.data.meshes.new_from_object(profile_obj.evaluated_get(dg))
        try:
            points=[v.co.copy() for v in temporary.vertices]
            if len(points)<2 or len(temporary.edges)!=len(points)-1 or len(points)>1024: return None
        finally: bpy.data.meshes.remove(temporary)
    finally:
        curve=profile_obj.data
        bpy.data.objects.remove(profile_obj,do_unlink=True)
        if curve.users == 0: bpy.data.curves.remove(curve)
    if len(outline)*len(points)>2000000:return None
    origin=points[0]; vertices=[]
    for p in points:
        if abs(p.z-origin.z)>1e-4: return None
        distance=p.x-origin.x; height=p.y-origin.y
        vertices.extend((pt.x + n.x*distance,pt.y+n.y*distance,height) for pt,n in zip(outline,miters))
    measured=[min(v[j] for v in vertices) for j in range(3)]+[max(v[j] for v in vertices) for j in range(3)]
    tolerance=max(0.05,max(abs(x) for x in bounds)*0.003) if bounds is not None else None
    if bounds is not None and any(abs(a-b)>tolerance for a,b in zip(measured,bounds)):return None
    n=len(outline)
    if n>1024 or n*n*len(points)>8000000:return None
    # Clip short local loops in each offset ring, then stitch the rings while
    # collapsing duplicate vertices. Large crossings stay unsupported.
    levels=[];fixes=0
    for j in range(len(points)):
        ring=[mathutils.Vector(vertices[j*n+i][:2]) for i in range(n)]
        for attempt in range(16):
            crossing=None
            for i in range(n):
                if (ring[i]-ring[(i+1)%n]).length<1e-7:continue
                for k in range(i+2,n):
                    if (i==0 and k==n-1) or (ring[k]-ring[(k+1)%n]).length<1e-7:continue
                    hit=mathutils.geometry.intersect_line_line_2d(ring[i],ring[(i+1)%n],ring[k],ring[(k+1)%n])
                    if hit is None:continue
                    if min((hit-ring[i]).length,(hit-ring[(i+1)%n]).length)<1e-6 and min((hit-ring[k]).length,(hit-ring[(k+1)%n]).length)<1e-6:continue
                    crossing=(i,k,hit);break
                if crossing:break
            if not crossing:break
            i,k,hit=crossing
            if k-i>40:return None
            for t in range(i+1,k+1):ring[t]=hit.copy()
            fixes+=1
        else:return None
        levels.append(ring)
    loftverts=[];maps=[]
    for j,ring in enumerate(levels):
        row=[];lookup={};z=vertices[j*n][2]
        for p in ring:
            key=(round(p.x,6),round(p.y,6));idx=lookup.get(key)
            if idx is None:idx=len(loftverts);lookup[key]=idx;loftverts.append((p.x,p.y,z))
            row.append(idx)
        maps.append(row)
    clipped_bounds=[min(v[k] for v in loftverts) for k in range(3)]+[max(v[k] for v in loftverts) for k in range(3)]
    if bounds is not None and any(abs(a-b)>tolerance for a,b in zip(clipped_bounds,bounds)):return None
    faces=[]
    for j in range(len(points)-1):
        a,b=maps[j],maps[j+1]
        for i in range(n):
            face=(a[i],a[(i+1)%n],b[(i+1)%n],b[i]);clean=[]
            for v in face:
                if not clean or clean[-1]!=v:clean.append(v)
            if len(clean)>1 and clean[0]==clean[-1]:clean.pop()
            if len(set(clean))>=3:faces.append(tuple(clean))
    if params[1] or params[2]:
        dz=points[-1].y-points[0].y
        if abs(dz)<1e-6:return None
        first=[];last=[]
        for row,result in ((maps[0],first),(maps[-1],last)):
            for idx in row:
                if not result or result[-1]!=idx:result.append(idx)
            if len(result)>1 and result[0]==result[-1]:result.pop()
            if len(result)<3:return None
        if (area>0)==(dz>0):first.reverse()
        else:last.reverse()
        cap_first,cap_last=(start_cap,end_cap) if dz>0 else (end_cap,start_cap)
        if cap_first:faces.append(tuple(first))
        if cap_last:faces.append(tuple(last))
    mesh=bpy.data.meshes.new(obj.name+' Bevel Profile');mesh.from_pydata(loftverts,[],faces);mesh.update()
    import bmesh
    check=bmesh.new()
    try:
        check.from_mesh(mesh)
        invalid=(any((not e.is_manifold and not e.is_boundary) or (e.is_manifold and not e.is_contiguous) for e in check.edges)
                 or any(f.calc_area()<1e-10 for f in check.faces))
    finally:check.free()
    if invalid:bpy.data.meshes.remove(mesh);return None
    name=obj.name; newobj=bpy.data.objects.new(name+'_bevel',mesh)
    context.view_layer.active_layer_collection.collection.objects.link(newobj)
    for key in obj.keys(): newobj[key]=obj[key]
    for mat in obj.data.materials: mesh.materials.append(mat)
    bpy.data.objects.remove(obj,do_unlink=True);newobj.name=name
    if bounds is not None:
        newobj['max_bevel_profile_bounds_error']=max(abs(a-b) for a,b in zip(clipped_bounds,bounds))
    else:
        newobj['max_bevel_profile_input_bounds_error']=input_error
        newobj['max_profile_output_bounds_unavailable']=True
    newobj['max_bevel_profile_local_loops_clipped']=fixes
    newobj['max_recovery']='Approximate Bevel Profile; output bounds may be unavailable, local loops may be clipped; caps, normals and UVs unverified'
    return newobj


def recovery_repair_profile_mesh(mesh, expected_boundary=None):
    import bmesh
    check=bmesh.new()
    try:
        check.from_mesh(mesh)
        changed=False
        # Tessellation may emit zero-area cap triangles to preserve collinear
        # boundary vertices. Merge each into a coplanar cap neighbor instead
        # of deleting it, which would leave a gap along the surface boundary.
        for cycle in range(4):
            for _ in range(256):
                degenerate=next((face for face in check.faces if face.calc_area()<1e-10),None)
                if degenerate is None:break
                z=degenerate.verts[0].co.z; shared=None
                if any(abs(v.co.z-z)>1e-5 for v in degenerate.verts):break
                for edge in degenerate.edges:
                    others=[face for face in edge.link_faces if face!=degenerate]
                    if len(others)==1 and others[0].calc_area()>=1e-10 and all(abs(v.co.z-z)<1e-5 for v in others[0].verts):
                        shared=edge;break
                if shared is not None:
                    bmesh.ops.dissolve_edges(check,edges=[shared],use_verts=False,use_face_split=False)
                    changed=True
                    continue
                # A zero-area triangle may bridge a long boundary edge and two
                # collinear shorter ones. Split the long edge at its middle vertex
                # and weld it, retaining the neighboring surfaces.
                if len(degenerate.verts)!=3:break
                longest=max(degenerate.edges,key=lambda edge:edge.calc_length())
                a,b=longest.verts;middle=next((v for v in degenerate.verts if v not in (a,b)),None)
                if middle is None or longest.calc_length()<1e-8:break
                direction=b.co-a.co;factor=(middle.co-a.co).dot(direction)/direction.length_squared
                projection=a.co+direction*factor
                if not 1e-6<factor<1-1e-6 or (projection-middle.co).length>1e-5:break
                target=middle.co.copy()
                bmesh.ops.delete(check,geom=[degenerate],context='FACES_ONLY')
                _,inserted=bmesh.utils.edge_split(longest,a,factor)
                bmesh.ops.pointmerge(check,verts=[middle,inserted],merge_co=target)
                changed=True
            if any(e.is_manifold and not e.is_contiguous for e in check.edges):
                bmesh.ops.recalc_face_normals(check,faces=list(check.faces));changed=True
            if not any(f.calc_area()<1e-10 for f in check.faces) and not any(e.is_manifold and not e.is_contiguous for e in check.edges):break
        invalid=(any((not e.is_manifold and not e.is_boundary) or (e.is_manifold and not e.is_contiguous) for e in check.edges)
                 or any(face.calc_area()<1e-10 for face in check.faces)
                 or (expected_boundary is not None and sum(e.is_boundary for e in check.edges)!=expected_boundary))
        if not invalid and changed:check.to_mesh(mesh);mesh.update()
    finally:check.free()
    return not invalid


def recovery_nested_bevel_profile(context, obj, modifier, slot, owner_node, next_slot=None):
    """Approximate two nested contours, clipping small local offset loops."""
    import bmesh
    if obj.type!='CURVE' or not 2<=len(obj.data.splines)<=8 or any(not s.use_cyclic_u for s in obj.data.splines):return None
    ctx=slot.get_first(0x2510) if slot else None; bounds=slot.get_first(0x2511) if slot else None
    identity=(1,0,0,0,1,0,0,0,1,0,0,0)
    if not ctx or not isinstance(ctx.data,tuple) or len(ctx.data)<12 or any(abs(ctx.data[i]-identity[i])>1e-5 for i in range(9)):return None
    if not bounds or not isinstance(bounds.data,tuple) or len(bounds.data)!=6:return None
    refs=get_references(modifier);linear=get_guid(modifier)==0x7F9E00001017
    if not refs or not refs[0]:return None
    if not linear:
        if len(refs)<3 or not all(refs[:3]) or get_guid(refs[2])!=0x2005:return None
        gizmo=create_matrix(refs[2]);ident=mathutils.Matrix.Identity(4)
        if any(abs(gizmo[i][j]-ident[i][j])>1e-5 for i in range(4) for j in range(4)):return None
    params=recovery_old_paramblock(refs[0])
    if linear:
        if params.get(5)!=1 or params.get(6)!=1 or params.get(12) not in (0,1) or params.get(15) not in (0,1):return None
        if not all(isinstance(params.get(i),float) and math.isfinite(params[i]) for i in (9,10,11,13,14,16,17)):return None
        start_cap=end_cap=1
    else:
        if params.get(1) not in (0,1) or params.get(2) not in (0,1):return None
        start_cap,end_cap=params[1],params[2]
    def inside(point,ring):
        result=False;previous=ring[-1]
        for current in ring:
            if (current.y>point.y)!=(previous.y>point.y):
                x=(previous.x-current.x)*(point.y-current.y)/(previous.y-current.y)+current.x
                if point.x<x:result=not result
            previous=current
        return result
    def area(r):return sum(r[i].x*r[(i+1)%len(r)].y-r[(i+1)%len(r)].x*r[i].y for i in range(len(r)))
    context.view_layer.update();temp=bpy.data.meshes.new_from_object(obj.evaluated_get(context.evaluated_depsgraph_get()))
    try:
        if temp.polygons or not temp.vertices or len(temp.vertices)>1024:return None
        adjacency=[[] for _ in temp.vertices]
        for e in temp.edges:
            a,b=e.vertices;adjacency[a].append(b);adjacency[b].append(a)
        if any(len(x)!=2 for x in adjacency):return None
        seen=set();loops=[]
        for start in range(len(adjacency)):
            if start in seen:continue
            prev=-1;i=start;ring=[]
            while i not in seen:
                seen.add(i);v=temp.vertices[i].co
                if abs(v.z)>1e-4:return None
                ring.append(mathutils.Vector((v.x,v.y)))
                neighbors=[j for j in adjacency[i] if j!=prev];prev,i=i,neighbors[0]
            if i!=start or len(ring)<3:return None
            loops.append(ring)
        if len(loops)!=len(obj.data.splines):return None
    finally:bpy.data.meshes.remove(temp)
    compact_loops=[]
    for ring in loops:
        compact=[]
        for point in ring:
            if not compact or (point-compact[-1]).length>1e-6:compact.append(point)
        if len(compact)>1 and (compact[0]-compact[-1]).length<=1e-6:compact.pop()
        if len(compact)<3:return None
        compact_loops.append(compact)
    loops=compact_loops
    points=[p for ring in loops for p in ring]
    tx,ty,tz=ctx.data[9:12]
    measured=[min(p.x for p in points)+tx,min(p.y for p in points)+ty,tz,max(p.x for p in points)+tx,max(p.y for p in points)+ty,tz]
    error=max(abs(a-b) for a,b in zip(measured,bounds.data))
    if not math.isfinite(error) or error>max(0.05,max(abs(x) for x in bounds.data)*0.005):return None
    loops.sort(key=lambda r:abs(area(r)),reverse=True)
    if any(not inside(ring[0],loops[0]) for ring in loops[1:]):return None
    depths=[sum(inside(ring[0],other) for j,other in enumerate(loops) if j!=i) for i,ring in enumerate(loops)]
    for depth,ring in zip(depths,loops):
        if (area(ring)>0)!=(depth%2==0):ring.reverse()
    normals=[]
    for ring in loops:
        ns=[]
        for i,p in enumerate(ring):
            a=p-ring[(i-1)%len(ring)];b=ring[(i+1)%len(ring)]-p
            if a.length<1e-7 or b.length<1e-7:return None
            a.normalize();b.normalize();n1=mathutils.Vector((a.y,-a.x));n2=mathutils.Vector((b.y,-b.x));bis=n1+n2
            if bis.length<1e-7:return None
            bis.normalize();dot=bis.dot(n1)
            if dot<0.1:return None
            ns.append(bis/dot)
        normals.append(ns)
    if linear:
        z=0.0;offset=params[9];profile_points=[mathutils.Vector((offset,z,0.0))]
        for enabled,h,d in ((True,10,11),(params[12],13,14),(params[15],16,17)):
            if enabled:
                z+=params[h];offset+=params[d];profile_points.append(mathutils.Vector((offset,z,0.0)))
        if any(profile_points[i+1].y<profile_points[i].y or (abs(profile_points[i+1].y-profile_points[i].y)<1e-8 and abs(profile_points[i+1].x-profile_points[i].x)<1e-8) for i in range(len(profile_points)-1)):return None
    else:
        node=refs[1];_,shape,_,_=get_matrix_mesh_material(node)
        if not shape:return None
        if get_guid(shape) in {0x2032,0x2033}:
            rs=get_references(shape);ss=[x for x in shape.children if x.types==0x2500]
            if len(rs)!=2 or len(ss)!=1 or get_guid(rs[0])!=0x60:return None
            local=ss[0].get_first(0x2512);made=recovery_splines(context,node,local) if local else []
        elif get_guid(shape) in {0xA,0x1040}:made=recovery_splines(context,node,shape)
        else:return None
        if not made:return None
        profile=made[0]
        try:
            if len(profile.data.splines)!=1 or profile.data.splines[0].use_cyclic_u:return None
            loc=node.get_first(0x96A);rot=node.get_first(0x96B);scale=node.get_first(0x96C);q=rot.data if rot else (0,0,0,1)
            profile.data.transform(mathutils.Matrix.LocRotScale(mathutils.Vector(loc.data if loc else (0,0,0)),max_quaternion(q),mathutils.Vector(scale.data[:3] if scale else (1,1,1))))
            context.view_layer.update();mesh=bpy.data.meshes.new_from_object(profile.evaluated_get(context.evaluated_depsgraph_get()))
            try:
                profile_points=[v.co.copy() for v in mesh.vertices]
                if len(profile_points)<2 or len(profile_points)>256 or len(mesh.edges)!=len(profile_points)-1:return None
            finally:bpy.data.meshes.remove(mesh)
        finally:
            curve=profile.data;bpy.data.objects.remove(profile,do_unlink=True)
            if curve.users==0:bpy.data.curves.remove(curve)
    origin=profile_points[0];dz=profile_points[-1].y-origin.y
    if abs(dz)<1e-6 or any(abs(p.z-origin.z)>1e-4 for p in profile_points):return None
    if sum(map(len,loops))*len(profile_points)>250000:return None
    if sum(len(r)*len(r) for r in loops)*len(profile_points)>8000000:return None
    levels=[];fixes=0
    for p in profile_points:
        distance=p.x-origin.x;current=[]
        for base,ns in zip(loops,normals):
            ring=[mathutils.Vector((v.x+n.x*distance,v.y+n.y*distance)) for v,n in zip(base,ns)];size=len(ring)
            for attempt in range(64):
                crossing=None
                for i in range(size):
                    if (ring[i]-ring[(i+1)%size]).length<1e-7:continue
                    for k in range(i+2,size):
                        if (i==0 and k==size-1) or (ring[k]-ring[(k+1)%size]).length<1e-7:continue
                        hit=mathutils.geometry.intersect_line_line_2d(ring[i],ring[(i+1)%size],ring[k],ring[(k+1)%size])
                        if hit is None:continue
                        if min((hit-ring[i]).length,(hit-ring[(i+1)%size]).length)<1e-6 and min((hit-ring[k]).length,(hit-ring[(k+1)%size]).length)<1e-6:continue
                        crossing=(i,k,hit);break
                    if crossing:break
                if not crossing:break
                i,k,hit=crossing
                if k-i<=40:
                    for j in range(i+1,k+1):ring[j]=hit.copy()
                elif size-(k-i)<=40:
                    for j in list(range(k+1,size))+list(range(0,i+1)):ring[j]=hit.copy()
                else:return None
                fixes+=1
            else:return None
            current.append(ring)
        current_depths=[sum(inside(ring[0],other) for j,other in enumerate(current) if j!=i) for i,ring in enumerate(current)]
        if current_depths!=depths:return None
        for left in range(len(current)):
            for right in range(left+1,len(current)):
                for i in range(len(current[left])):
                    for k in range(len(current[right])):
                        if mathutils.geometry.intersect_line_line_2d(current[left][i],current[left][(i+1)%len(current[left])],current[right][k],current[right][(k+1)%len(current[right])]) is not None:return None
        levels.append(current)
    verts=[];maps=[]
    for j,level in enumerate(levels):
        rowsets=[]
        for ring in level:
            lookup={};row=[]
            for v in ring:
                key=(round(v.x,6),round(v.y,6));index=lookup.get(key)
                if index is None:index=len(verts);lookup[key]=index;verts.append((v.x,v.y,profile_points[j].y-origin.y))
                row.append(index)
            rowsets.append(row)
        maps.append(rowsets)
    faces=[]
    for j in range(len(levels)-1):
        for r in range(len(loops)):
            a,b=maps[j][r],maps[j+1][r];size=len(a)
            for i in range(size):
                face=(a[i],a[(i+1)%size],b[(i+1)%size],b[i]);clean=[]
                for v in face:
                    if not clean or clean[-1]!=v:clean.append(v)
                if len(clean)>1 and clean[0]==clean[-1]:clean.pop()
                if len(set(clean))>=3:faces.append(tuple(clean))
    cap_first,cap_last=(params[1],params[2]) if dz>0 else (params[2],params[1])
    for which,enabled in ((0,cap_first),(len(levels)-1,cap_last)):
        if not enabled:continue
        caploops=[];capindices=[]
        for row in maps[which]:
            ids=[]
            for index in row:
                if not ids or ids[-1]!=index:ids.append(index)
            if ids[0]==ids[-1]:ids.pop()
            if len(ids)<3:return None
            capindices.extend(ids);caploops.append([mathutils.Vector(verts[x]) for x in ids])
        triangles=mathutils.geometry.tessellate_polygon(caploops)
        if not triangles:return None
        positive=(which!=0)==(dz>0)
        for tri in triangles:
            indices=[capindices[i] for i in tri];a,b,c=(mathutils.Vector(verts[i]) for i in indices)
            if ((b-a).cross(c-a).z>0)!=positive:indices.reverse()
            faces.append(tuple(indices))
    if next_slot is not None:
        output=next_slot.get_first(0x2511);next_ctx=next_slot.get_first(0x2510)
        if not output or not isinstance(output.data,tuple) or len(output.data)!=6 or not next_ctx or not isinstance(next_ctx.data,tuple) or len(next_ctx.data)<12:return None
        if any(abs(next_ctx.data[i]-ctx.data[i])>1e-5 for i in range(12)):return None
        actual=[min(v[k] for v in verts)+ctx.data[9+k] for k in range(3)]+[max(v[k] for v in verts)+ctx.data[9+k] for k in range(3)]
        output_error=max(abs(a-b) for a,b in zip(actual,output.data))
        if not math.isfinite(output_error) or output_error>max(0.08,max(abs(x) for x in output.data)*0.005):return None
    mesh=bpy.data.meshes.new(obj.name+' Nested Bevel Profile');mesh.from_pydata(verts,[],faces);mesh.update()
    expected_boundary=(sum(len(set(row)) for row in maps[0]) if not cap_first else 0)+(sum(len(set(row)) for row in maps[-1]) if not cap_last else 0)
    if not recovery_repair_profile_mesh(mesh,expected_boundary):bpy.data.meshes.remove(mesh);return None
    # Preflight the same object-offset transform that create_object applies:
    # floating-point translation can make cap triangles degenerate.
    loc=owner_node.get_first(0x96A);rot=owner_node.get_first(0x96B);sc=owner_node.get_first(0x96C)
    q=rot.data if rot else (0,0,0,1)
    offset=mathutils.Matrix.LocRotScale(mathutils.Vector(loc.data if loc else (0,0,0)),max_quaternion(q),mathutils.Vector(sc.data[:3] if sc else (1,1,1)))
    probe=mesh.copy()
    try:
        probe.transform(offset)
        if not recovery_repair_profile_mesh(probe,expected_boundary):bpy.data.meshes.remove(mesh);return None
    finally:bpy.data.meshes.remove(probe)
    name=obj.name;result=bpy.data.objects.new(name+'_bevel',mesh);context.view_layer.active_layer_collection.collection.objects.link(result)
    for key in obj.keys():result[key]=obj[key]
    for mat in obj.data.materials:mesh.materials.append(mat)
    bpy.data.objects.remove(obj,do_unlink=True);result.name=name
    result['max_bevel_profile_input_bounds_error']=error;result['max_bevel_profile_local_loops_clipped']=fixes
    if next_slot is None:result['max_profile_output_bounds_unavailable']=True
    else:result['max_bevel_output_bounds_error']=output_error
    result['max_profile_post_pivot_expected_boundary']=expected_boundary
    result['max_recovery']=('Approximate multi-contour linear Bevel; geometry and normals need reference comparison' if linear else 'Approximate multi-contour Bevel Profile; local offset loops clipped, output bounds unavailable; geometry and normals need reference comparison')
    return result


def recovery_linear_bevel(context, obj, modifier, slot, output_bounds):
    """Bounded approximation of the multi-level linear spline Bevel."""
    if obj.type != 'CURVE' or len(obj.data.splines) != 1 or not obj.data.splines[0].use_cyclic_u: return None
    if output_bounds is None or len(output_bounds) != 6: return None
    refs=get_references(modifier)
    params=recovery_old_paramblock(refs[0] if refs else None)
    if params.get(2) != 0 or params.get(3) != 0 or params.get(4) != 1: return None
    if params.get(5) != 1 or params.get(6) != 1: return None
    if params.get(12) not in (0,1) or params.get(15) not in (0,1): return None
    if not all(isinstance(params.get(i),float) and math.isfinite(params[i]) for i in (9,10,11,13,14,16,17)): return None
    context.view_layer.update()
    mesh=bpy.data.meshes.new_from_object(obj.evaluated_get(context.evaluated_depsgraph_get()))
    try:
        n=len(mesh.vertices)
        if n<3 or n>4096 or mesh.polygons or len(mesh.edges)!=n:return None
        expected={tuple(sorted((i,(i+1)%n))) for i in range(n)}
        if {tuple(sorted(e.vertices)) for e in mesh.edges} != expected:return None
        points=[mathutils.Vector((v.co.x,v.co.y)) for v in mesh.vertices]
        if any(abs(v.co.z)>1e-4 for v in mesh.vertices):return None
    finally:bpy.data.meshes.remove(mesh)
    area=sum(points[i].x*points[(i+1)%n].y-points[(i+1)%n].x*points[i].y for i in range(n))
    if abs(area)<1e-6:return None
    sign=1 if area>0 else -1
    miters=[]
    for i,p in enumerate(points):
        a=p-points[(i-1)%n]; b=points[(i+1)%n]-p
        if a.length<1e-7 or b.length<1e-7:return None
        a.normalize();b.normalize()
        n1=mathutils.Vector((a.y*sign,-a.x*sign));n2=mathutils.Vector((b.y*sign,-b.x*sign));bis=n1+n2
        if bis.length<1e-7:return None
        bis.normalize();dot=bis.dot(n1)
        if dot<0.1:return None
        miters.append(bis/dot)
    levels=[(0.0,params[9])];z=0.0;offset=params[9]
    for enabled,height,outline in ((True,10,11),(params[12],13,14),(params[15],16,17)):
        if enabled:
            z+=params[height];offset+=params[outline];levels.append((z,offset))
    if len(levels)<2 or any(levels[i+1][0] < levels[i][0] or (abs(levels[i+1][0]-levels[i][0])<1e-8 and abs(levels[i+1][1]-levels[i][1])<1e-8) for i in range(len(levels)-1)):return None
    vertices=[(p.x+normal.x*offset,p.y+normal.y*offset,z) for z,offset in levels for p,normal in zip(points,miters)]
    measured=[min(v[j] for v in vertices) for j in range(3)]+[max(v[j] for v in vertices) for j in range(3)]
    error=max(abs(a-b) for a,b in zip(measured,output_bounds))
    if not math.isfinite(error) or error>max(0.08,max(abs(x) for x in output_bounds)*0.005):return None
    if n>1024 or n*n*len(levels)>8000000:return None
    # Collapse short local offset loops and stitch the resulting contours.
    corrected=[];fixes=0
    for j in range(len(levels)):
        ring=[mathutils.Vector(vertices[j*n+i][:2]) for i in range(n)]
        for attempt in range(16):
            crossing=None
            for i in range(n):
                if (ring[i]-ring[(i+1)%n]).length<1e-7:continue
                for k in range(i+2,n):
                    if (i==0 and k==n-1) or (ring[k]-ring[(k+1)%n]).length<1e-7:continue
                    hit=mathutils.geometry.intersect_line_line_2d(ring[i],ring[(i+1)%n],ring[k],ring[(k+1)%n])
                    if hit is None:continue
                    if min((hit-ring[i]).length,(hit-ring[(i+1)%n]).length)<1e-6 and min((hit-ring[k]).length,(hit-ring[(k+1)%n]).length)<1e-6:continue
                    crossing=(i,k,hit);break
                if crossing:break
            if not crossing:break
            i,k,hit=crossing
            if k-i>40:return None
            for t in range(i+1,k+1):ring[t]=hit.copy()
            fixes+=1
        else:return None
        corrected.append(ring)
    loftverts=[];maps=[]
    for j,ring in enumerate(corrected):
        row=[];lookup={};z=vertices[j*n][2]
        for point in ring:
            key=(round(point.x,6),round(point.y,6));idx=lookup.get(key)
            if idx is None:idx=len(loftverts);lookup[key]=idx;loftverts.append((point.x,point.y,z))
            row.append(idx)
        maps.append(row)
    measured=[min(v[k] for v in loftverts) for k in range(3)]+[max(v[k] for v in loftverts) for k in range(3)]
    error=max(abs(a-b) for a,b in zip(measured,output_bounds))
    if error>max(0.08,max(abs(x) for x in output_bounds)*0.005):return None
    faces=[]
    for j in range(len(levels)-1):
        a,b=maps[j],maps[j+1]
        for i in range(n):
            face=(a[i],a[(i+1)%n],b[(i+1)%n],b[i]);clean=[]
            for v in face:
                if not clean or clean[-1]!=v:clean.append(v)
            if len(clean)>1 and clean[0]==clean[-1]:clean.pop()
            if len(set(clean))>=3:faces.append(tuple(clean))
    first=[];last=[]
    for row,result in ((maps[0],first),(maps[-1],last)):
        for idx in row:
            if not result or result[-1]!=idx:result.append(idx)
        if len(result)>1 and result[0]==result[-1]:result.pop()
        if len(result)<3:return None
    if sign>0:first.reverse()
    else:
        last.reverse()
        faces=[tuple(reversed(face)) for face in faces]
    faces.extend((tuple(first),tuple(last)))
    resultmesh=bpy.data.meshes.new(obj.name+' Bevel');resultmesh.from_pydata(loftverts,[],faces);resultmesh.update()
    import bmesh
    check=bmesh.new()
    try:
        check.from_mesh(resultmesh)
        invalid=(any((not e.is_manifold and not e.is_boundary) or (e.is_manifold and not e.is_contiguous) for e in check.edges)
                 or any(f.calc_area()<1e-10 for f in check.faces))
    finally:check.free()
    if invalid:bpy.data.meshes.remove(resultmesh);return None
    name=obj.name;result=bpy.data.objects.new(name+'_bevel',resultmesh);context.view_layer.active_layer_collection.collection.objects.link(result)
    for key in obj.keys():result[key]=obj[key]
    for material in obj.data.materials:resultmesh.materials.append(material)
    bpy.data.objects.remove(obj,do_unlink=True);result.name=name
    result['max_bevel_bounds_error']=error
    result['max_bevel_local_loops_clipped']=fixes
    result['max_recovery']='Approximate linear Bevel from literal levels; local offset loops may be clipped; topology, capping and normals need comparison'
    return result


def recovery_sphere_band_transforms(obj, slot):
    """Infer whole-latitude transforms without assuming Blender's vertex order."""
    if obj.type!='MESH' or slot is None:return False
    segments=obj.get('max_full_sphere_segments')
    if not isinstance(segments,int) or segments<4 or segments%2:return False
    mesh=obj.data; total=segments*(segments//2-1)+2
    if len(mesh.vertices)!=total:return False
    bounds=slot.get_first(0x2511);local_tm=slot.get_first(0x2510);local=slot.get_first(0x2512)
    if not bounds or not isinstance(bounds.data,tuple) or len(bounds.data)!=6 or not local_tm or not isinstance(local_tm.data,tuple) or len(local_tm.data)<12 or not local:return False
    v=local_tm.data;tm=mathutils.Matrix(((v[0],v[3],v[6],v[9]),(v[1],v[4],v[7],v[10]),(v[2],v[5],v[8],v[11]),(0,0,0,1)))
    if any(abs(tm[i][j]-(1.0 if i==j else 0.0))>1e-5 for i in range(3) for j in range(3)):return False
    positions=[tm @ vertex.co for vertex in mesh.vertices]
    measured=[min(p[j] for p in positions) for j in range(3)]+[max(p[j] for p in positions) for j in range(3)]
    if max(abs(a-b) for a,b in zip(measured,bounds.data))>max(0.05,max(abs(x) for x in bounds.data)*0.005):return False
    children=local.children;ops=[];stage=0
    for ch in children:
        if ch.types==0x230:
            if stage or not isinstance(ch.data,bytes) or len(ch.data)!=4 or struct.unpack('<i',ch.data)[0]!=53:return False
            stage=1
        elif ch.types==0x234:
            if stage!=1:return False
            stage=2
        elif ch.types==0x238:
            if stage!=2:return False
            count=ch.get_first(0x12c3);data=ch.get_first(0x12c4)
            if not count or not data or not isinstance(count.data,bytes) or len(count.data)!=4 or struct.unpack('<I',count.data)[0]!=total:return False
            if not isinstance(data.data,bytes) or len(data.data)!=12*total:return False
            vectors=list(struct.iter_unpack('<fff',data.data))
            if any(not math.isfinite(component) for v in vectors for component in v):return False
            nonzero=[i for i,v in enumerate(vectors) if any(abs(x)>1e-7 for x in v)]
            if not nonzero or nonzero!=list(range(len(nonzero))):return False
            prefix=len(nonzero)
            if (prefix-1)%segments or prefix>=total:return False
            delta=vectors[0][2]
            if not math.isfinite(delta) or any(abs(v[0])>1e-7 or abs(v[1])>1e-7 or not math.isfinite(v[2]) or abs(v[2]-delta)>1e-5 for v in vectors[:prefix]):return False
            ops.append((prefix,delta));stage=0
        elif ch.types not in (0x200,0x210,0x220,0x224,0x228,0x240):
            return False
    if stage or not ops:return False
    ordered=sorted(range(total),key=lambda i: mesh.vertices[i].co.z,reverse=True)
    # Every selected prefix must end at a clear gap between full latitude rings.
    for prefix,_ in ops:
        if mesh.vertices[ordered[prefix-1]].co.z - mesh.vertices[ordered[prefix]].co.z < 1e-5:return False
    for prefix,delta in ops:
        for i in ordered[:prefix]:mesh.vertices[i].co.z+=delta
    mesh.update()
    obj['max_sphere_band_transform_count']=len(ops)
    obj['max_recovery']='Sphere latitude-band transforms reconstructed from saved vectors and Max vertex ordering; exact topology and UVs require reference comparison'
    return True


def recovery_partial_sphere_edits(obj, slot):
    """Infer removal of a partial sphere's cap centre from its saved operation counts."""
    if obj.type != 'MESH' or 'max_sphere_hemisphere' not in obj or slot is None:return False
    seg=obj.get('max_sphere_segments');steps=obj.get('max_sphere_latitudes_inferred')
    if not isinstance(seg,int) or not isinstance(steps,int):return False
    local=slot.get_first(0x2512)
    if not local:return False
    operations=[];pending=None
    for child in local.children:
        if child.types==0x230:
            if pending is not None or not isinstance(child.data,bytes) or len(child.data)!=4:return False
            pending=struct.unpack('<i',child.data)[0]
        elif child.types==0x234:
            if pending not in (10,31):return False
            data=child.get_first(0x600);selected=data.get_first(0x400) if data else None;bits=selected.get_first(0x2700) if selected else None
            if not bits or not isinstance(bits.data,bytes) or len(bits.data)<4:return False
            count=struct.unpack_from('<I',bits.data)[0]
            if count>100000 or len(bits.data)<4+(count+7)//8:return False
            chosen=[i for i in range(count) if bits.data[4+i//8] & (1<<(i%8))]
            operations.append((pending,count,chosen));pending=None
        elif child.types==0x238:return False
    if pending is not None or len(operations) not in (1,2):return False
    if operations[0] != (10,seg*steps+2,[seg*steps+1]):return False
    if len(operations)==2 and operations[1] != (31,seg*steps,list(range(seg*steps))):return False
    mesh=obj.data
    if len(mesh.vertices)!=seg*steps+1 or len(mesh.polygons)!=seg*steps+1:return False
    cap=[p for p in mesh.polygons if len(p.vertices)==seg and all(abs(mesh.vertices[i].co.z-mesh.vertices[p.vertices[0]].co.z)<1e-5 for i in p.vertices)]
    if len(cap)!=1:return False
    cap_index=cap[0].index
    coords=[v.co[:] for v in mesh.vertices]
    faces=[tuple(reversed(p.vertices)) if len(operations)==2 else tuple(p.vertices) for p in mesh.polygons if p.index!=cap_index]
    mesh.clear_geometry();mesh.from_pydata(coords,[],faces);mesh.update()
    obj['max_sphere_cap_removal_inferred']=True
    obj['max_recovery']='Approximate partial sphere; cap-centre deletion reconstructed from saved operation and Max vertex ordering; UVs and exact tessellation unverified'
    return True


def recovery_curve_control_extent(curve):
    """Axis-aligned extent of a curve's control points and handles, in curve local space.

    A cubic Bézier segment stays inside the convex hull of its four control points, so
    any faithful conversion of the curve must lie inside this extent (plus float slack).
    Returns None when a coordinate is non-finite or the curve has no points.
    """
    mins = [float('inf')] * 3
    maxs = [float('-inf')] * 3
    seen = False
    for spline in curve.splines:
        # Bezier points live in bezier_points; the generic points accessor is empty there.
        points = spline.bezier_points if spline.type == 'BEZIER' else spline.points
        for point in points:
            coords = [point.co]
            if spline.type == 'BEZIER':
                coords.append(point.handle_left)
                coords.append(point.handle_right)
            for c in coords:
                if not all(math.isfinite(x) for x in c): return None
                seen = True
                for j in range(3):
                    if c[j] < mins[j]: mins[j] = c[j]
                    if c[j] > maxs[j]: maxs[j] = c[j]
    if not seen: return None
    return mins + maxs



def raised_outline(mesh, height, outline):
    # The fill triangulation supplies consistently oriented outer and hole boundaries.
    from mathutils import Vector, geometry
    import bmesh
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        boundary = {}
        for edge in bm.edges:
            if edge.is_manifold:
                continue
            if not edge.is_boundary:
                return
            loop = edge.link_loops[0]
            i, j = loop.vert.index, loop.link_loop_next.vert.index
            if i in boundary:
                return
            boundary[i] = j
        rings = []
        while boundary:
            i = start = next(iter(boundary))
            ring = []
            while i in boundary:
                ring.append(mesh.vertices[i].co.xy.copy())
                i = boundary.pop(i)
            if i != start or len(ring) < 3:
                return
            # Max and Blender sample straight Bezier segments differently.
            clean = []
            for j, p in enumerate(ring):
                a, b = p-ring[j-1], ring[(j+1)%len(ring)]-p
                if min(a.length,b.length) < 1e-6:
                    return
                if abs(a.cross(b)) > 2e-5*(a+b).length or a.dot(b) <= 0:
                    clean.append(p)
            if len(clean) < 3:
                return
            rings.append(clean)
    finally:
        bm.free()
    if sum(sum(p.cross(ring[(j+1)%len(ring)]) for j,p in enumerate(ring)) > 0 for ring in rings) != 1:
        return None
    base = []
    upper = []
    paths = []
    for ring in rings:
        path = []
        for j,p in enumerate(ring):
            a=(p-ring[j-1]).normalized()
            b=(ring[(j+1)%len(ring)]-p).normalized()
            denom=1+a.dot(b)
            if denom<0.02:
                return
            displacement=Vector((a.y+b.y,-a.x-b.x))*(outline/denom)
            path.append(len(base))
            base.append(p)
            upper.append(p+displacement)
        paths.append(path)
    if len(base)>4096:
        return
    # Keep vertex correspondence only for noncrossing outlines. CDT recovers
    # holes by even-odd fill and creates a fresh triangulation of the inset cap.
    edges=[(i,path[(j+1)%len(path)]) for path in paths for j,i in enumerate(path)]
    points,_,cap,orig,_,_=geometry.delaunay_2d_cdt(upper,edges,[],0,1e-6)
    if len(points)!=len(base) or any(len(ids)!=1 for ids in orig):
        return
    # Flood the triangles on the material side of each directed contour.
    # The winding of the input fill places material on the left at holes too.
    triangles = [tuple(orig[k][0] for k in tri) for tri in cap]
    neighbors = {}
    for t, tri in enumerate(triangles):
        for j, i in enumerate(tri):
            neighbors[i, tri[(j+1)%3]] = t
    constraints = set(edges)
    if not constraints.issubset(neighbors):
        return
    pending = [neighbors[edge] for edge in edges]
    selected = set()
    while pending:
        t = pending.pop()
        if t in selected:
            continue
        selected.add(t)
        tri = triangles[t]
        for j,i in enumerate(tri):
            k = tri[(j+1)%3]
            if (i,k) not in constraints and (k,i) not in constraints and (k,i) in neighbors:
                pending.append(neighbors[k,i])
    n=len(base)
    faces=[(i,j,n+j,n+i) for i,j in edges]
    cap_area=0
    for t in sorted(selected):
        ii=triangles[t]
        a,b,c=[upper[k] for k in ii]
        area=(b-a).cross(c-a)/2
        if area<=0:
            return
        cap_area+=area
        faces.append(tuple(n+k for k in ii))
    expect=sum(upper[i].cross(upper[j]) for i,j in edges)/2
    if expect<=0 or abs(cap_area-expect)>max(.001,expect*1e-5):
        return
    return [(p.x,p.y,0) for p in base]+[(p.x,p.y,height) for p in upper],faces,n


def recovery_spline_face_bevel(context, obj, slot):
    """Recover one saved cluster bevel on a flat, single-region spline conversion."""
    if obj.type != 'CURVE' or not obj.data.splines or not all(s.use_cyclic_u for s in obj.data.splines):
        return None
    local = slot.get_first(0x2512)
    bounds = slot.get_first(0x2511)
    tm = slot.get_first(0x2510)
    if not local or not bounds or not tm:
        return None
    if tuple(tm.data[:12]) != (1,0,0,0,1,0,0,0,1,0,0,0) or len(bounds.data) != 6:
        return None
    if [c.types for c in local.children] != [0x200,0x210,0x220,0x224,0x228,0x240,0x230,0x234]:
        return None
    if local.get_first(0x230).data != struct.pack('<i', 32):
        return None
    op = local.get_first(0x234).get_first(0x600)
    if not op or [c.types for c in op.children] != [0x400,0x410,0x410,0x410]:
        return None
    selection = op.children[0].get_first(0x2700)
    if not selection or selection.data != struct.pack('<IB', 1, 1):
        return None
    params = {}
    for record in op.children[1:]:
        if len(record.data) != 8:
            return None
        key = struct.unpack_from('<i', record.data)[0]
        params[key] = struct.unpack_from('<i' if key == 38 else '<f', record.data, 4)[0]
    if set(params) != {38,39,40} or params[38] != 0:
        return None
    height, outline = params[39], params[40]
    if not (math.isfinite(height) and height > 0 and math.isfinite(outline) and outline <= 0):
        return None
    # A single raised face with side walls leaves two rings and one cap.
    counts = []
    for chunk in local.children[:3]:
        bits = chunk.get_first(0x2700)
        if not bits or len(bits.data) < 4:
            return None
        counts.append(struct.unpack_from('<I', bits.data)[0])
    sides = counts[2]-1
    if sides < 3 or counts[0] != 2*sides or counts[1] not in (3*sides,3*sides+1):
        return None
    curve = obj.data
    if any(s.type != 'BEZIER' or any(abs(v.z)>1e-5 for p in s.bezier_points
            for v in (p.co,p.handle_left,p.handle_right)) for s in curve.splines):
        return None
    dims, fill = curve.dimensions, curve.fill_mode
    try:
        curve.dimensions = '2D'
        curve.fill_mode = 'BOTH'
        context.view_layer.update()
        source = bpy.data.meshes.new_from_object(obj.evaluated_get(context.evaluated_depsgraph_get()))
    finally:
        curve.dimensions = dims
        curve.fill_mode = fill
    try:
        if not source.polygons or len(source.vertices)>8192:
            return None
        actual = [fn(v.co[i] for v in source.vertices) for fn in (min,max) for i in range(3)]
        if max(abs(a-b) for a,b in zip(actual,bounds.data)) > 0.05:
            return None
        geometry = raised_outline(source, height, outline)
    finally:
        bpy.data.meshes.remove(source)
    if geometry is None:
        return None
    vertices, faces, boundary_count = geometry
    mesh = bpy.data.meshes.new(obj.name + ' Edit Poly Bevel')
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    if mesh.validate() or not recovery_repair_profile_mesh(mesh, boundary_count):
        bpy.data.meshes.remove(mesh)
        return None
    name = obj.name
    replacement = bpy.data.objects.new(name + '_bevel', mesh)
    for collection in obj.users_collection:
        collection.objects.link(replacement)
    replacement.matrix_world = obj.matrix_world
    for key in obj.keys():
        replacement[key] = obj[key]
    for material in curve.materials:
        mesh.materials.append(material)
    bpy.data.objects.remove(obj, do_unlink=True)
    if not curve.users:
        bpy.data.curves.remove(curve)
    replacement.name = name
    replacement['max_recovery'] = 'Edit Poly Bevel Face reconstructed from spline contours (approximate)'
    replacement['max_edit_poly_bevel_height'] = height
    replacement['max_edit_poly_bevel_outline'] = outline
    return replacement



def recovery_empty_edit_poly(context, obj, slot, next_slot=None):
    """Approximate a spline-to-poly conversion only for an empty saved edit history."""
    if obj.type != 'CURVE' or not slot: return None
    local = slot.get_first(0x2512)
    bounds = slot.get_first(0x2511)
    if not local or not bounds or not isinstance(bounds.data, tuple) or len(bounds.data) != 6: return None
    children = getattr(local, 'children', []) or []
    if [c.types for c in children] != [0x200, 0x210, 0x220, 0x224, 0x228, 0x240]: return None
    if not isinstance(children[-1].data, bytes) or children[-1].data: return None
    if not obj.data.splines or not any(s.use_cyclic_u for s in obj.data.splines): return None
    has_open = any(not s.use_cyclic_u for s in obj.data.splines)
    previous_dimensions, previous_fill = obj.data.dimensions, obj.data.fill_mode
    try:
        obj.data.dimensions = '2D'
        obj.data.fill_mode = 'BOTH'
        context.view_layer.update()
        mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(context.evaluated_depsgraph_get()))
    finally:
        obj.data.dimensions = previous_dimensions
        obj.data.fill_mode = previous_fill
    if not mesh.vertices or not mesh.polygons:
        bpy.data.meshes.remove(mesh); return None
    if has_open:
        # Max's mesh conversion retains vertices from open splines, without
        # treating their segments as mesh edges or faces.
        import bmesh
        bm=bmesh.new()
        try:
            bm.from_mesh(mesh)
            for edge in list(bm.edges):
                if not edge.link_faces:bm.edges.remove(edge)
            bm.to_mesh(mesh);mesh.update()
        finally:bm.free()
    local_tm = slot.get_first(0x2510)
    if not local_tm or not isinstance(local_tm.data, tuple) or len(local_tm.data) < 12:
        bpy.data.meshes.remove(mesh); return None
    v = local_tm.data
    tm = mathutils.Matrix(((v[0],v[3],v[6],v[9]), (v[1],v[4],v[7],v[10]), (v[2],v[5],v[8],v[11]), (0,0,0,1)))
    coordinates = [tm @ vertex.co for vertex in mesh.vertices]
    measured = [min(v[j] for v in coordinates) for j in range(3)] + [max(v[j] for v in coordinates) for j in range(3)]
    tolerance = max(0.05, max(abs(x) for x in bounds.data)*0.005)
    error = max(abs(a-b) for a,b in zip(measured,bounds.data))
    # Bit 8 of the 0x2513 ModApp flags marks dynamically evaluated bounds. In
    # this sample every demonstrably stale slot (Circle149 Edit Poly, Line020
    # Bevel, Line021 Extrude -- each carrying a copied sibling bound) has the
    # bit clear while every slot whose bound matches the evaluated shape has it
    # set (15/15 slots observed). That correlation comes from a single file and
    # the native rule could not be inspected, so the flag is diagnostic
    # metadata only: a matching bound is accepted regardless, but evidence from
    # a static (or absent) flag carries an explicit uncertainty note instead of
    # being presented as proven. It is NOT a modifier bypass indicator.
    flag = slot.get_first(0x2513)
    bounds_dynamic = bool(flag and isinstance(flag.data, bytes) and len(flag.data) >= 2
                          and (struct.unpack('<H', flag.data[:2])[0] >> 8) & 1)
    bound_kind = 'input'
    bounds_ok = math.isfinite(error) and error <= tolerance
    evidence_dynamic = bounds_dynamic  # flag of the bounds actually used for validation
    if not bounds_ok:
        # A saved modifier input bound can be stale. An adjacent modifier's
        # saved input provides a second, independent check of the output.
        upper_bounds=next_slot.get_first(0x2511) if next_slot else None
        upper_tm=next_slot.get_first(0x2510) if next_slot else None
        upper_flag=next_slot.get_first(0x2513) if next_slot else None
        upper_dynamic=bool(upper_flag and isinstance(upper_flag.data,bytes) and len(upper_flag.data)>=2
                           and (struct.unpack('<H',upper_flag.data[:2])[0]>>8)&1)
        if (upper_bounds and isinstance(upper_bounds.data,tuple) and len(upper_bounds.data)==6
                and upper_tm and isinstance(upper_tm.data,tuple) and len(upper_tm.data)>=12):
            q=upper_tm.data
            upper=mathutils.Matrix(((q[0],q[3],q[6],q[9]),(q[1],q[4],q[7],q[10]),(q[2],q[5],q[8],q[11]),(0,0,0,1)))
            coordinates=[upper @ vertex.co for vertex in mesh.vertices]
            measured=[min(v[j] for v in coordinates) for j in range(3)]+[max(v[j] for v in coordinates) for j in range(3)]
            error=max(abs(a-b) for a,b in zip(measured,upper_bounds.data))
            tolerance=max(0.05,max(abs(x) for x in upper_bounds.data)*0.005)
            if math.isfinite(error) and error<=tolerance:
                bound_kind='output, inferred from following modifier input'
                bounds_ok=True
                evidence_dynamic=upper_dynamic
    if not bounds_ok:
        # No saved bound matches and there is no adjacent check. The saved bound may
        # be stale, but that cannot be proven from a single object, so this fallback
        # is opt-in (MAX_RECOVERY_ALLOW_STALE_EDIT_POLY_BOUNDS). Even when enabled it
        # requires the conversion to be finite and to lie within the curve's
        # control-point extent (handles included), tying the result to the
        # authoritative spline data. The result is flagged unverified and reported as
        # unresolved by the caller, not as a recovery.
        if not MAX_RECOVERY_ALLOW_STALE_EDIT_POLY_BOUNDS:
            bpy.data.meshes.remove(mesh); return None
        if not all(math.isfinite(c) for vertex in mesh.vertices for c in vertex.co):
            bpy.data.meshes.remove(mesh); return None
        extent = recovery_curve_control_extent(obj.data)
        if extent is None:
            bpy.data.meshes.remove(mesh); return None
        raw = [min(vertex.co[j] for vertex in mesh.vertices) for j in range(3)] + \
              [max(vertex.co[j] for vertex in mesh.vertices) for j in range(3)]
        span = max(b - a for a, b in zip(extent[:3], extent[3:]))
        slack = max(1e-3, 1e-5 * span)
        if any(r < lo - slack or r > hi + slack for r, lo, hi in zip(raw, extent[:3], extent[3:])):
            bpy.data.meshes.remove(mesh); return None
        bound_kind = 'input (stale, unverified)'
        evidence_dynamic = None  # no saved-bound evidence was used for this acceptance
    name=obj.name
    result=bpy.data.objects.new(name+'_poly',mesh)
    context.view_layer.active_layer_collection.collection.objects.link(result)
    for key in obj.keys(): result[key]=obj[key]
    if not mesh.materials:
        for material in obj.data.materials: mesh.materials.append(material)
    bpy.data.objects.remove(obj,do_unlink=True); result.name=name
    if bound_kind=='input (stale, unverified)':
        result['max_edit_poly_input_bounds_error']=error
        result['max_edit_poly_bounds_stale']=True
    else:
        result['max_edit_poly_%s_bounds_error' % ('input' if bound_kind == 'input' else 'output')] = error
    result['max_edit_poly_bounds_checked']=bound_kind
    if evidence_dynamic is not None:
        # Records the 0x2513 bit-8 flag of the slot that supplied the bounds
        # actually used for validation (own input, or following modifier input);
        # the source itself is max_edit_poly_bounds_checked. Omitted on the
        # stale fallback, where no saved-bound evidence was used.
        result['max_edit_poly_bounds_dynamic']=evidence_dynamic
    if has_open:result['max_open_splines_converted_to_vertices'] = True
    if bound_kind=='input (stale, unverified)':
        recovery='Approximate planar spline-to-polygon conversion; empty saved Edit Poly operation list; saved bound stale, geometry unverified'
    elif not evidence_dynamic:
        recovery=('Approximate planar spline-to-polygon conversion; empty saved Edit Poly operation list; '
                  'validated against a static bound snapshot (0x2513 bit 8 clear or absent) whose freshness '
                  'is unverified; topology and tessellation unverified')
    else:
        recovery='Approximate planar spline-to-polygon conversion; empty saved Edit Poly operation list; topology and tessellation unverified'
    result['max_recovery']=recovery
    return result


def recovery_flip_normals(obj, modifier):
    if obj.type != 'MESH': return False
    refs=get_references(modifier)
    params=recovery_old_paramblock(refs[0] if refs else None)
    # Unify requires connected-component orientation analysis; only pure flip is supported.
    if params.get(0) != 0 or params.get(1) != 1: return False
    group=bpy.data.node_groups.new('MAX Normal flip','GeometryNodeTree')
    group.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry')
    group.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
    inp=group.nodes.new('NodeGroupInput');out=group.nodes.new('NodeGroupOutput');flip=group.nodes.new('GeometryNodeFlipFaces')
    group.links.new(inp.outputs['Geometry'],flip.inputs['Mesh']);group.links.new(flip.outputs['Mesh'],out.inputs['Geometry'])
    mod=obj.modifiers.new('MAX Normal flip','NODES');mod.node_group=group
    return True


def recovery_mark_candidate_material_faces(obj, modifier, slot, base):
    """Expose an unverified face mapping for review; do not assign materials."""
    if obj.type != 'MESH' or not base or get_guid(base) != 0x2257F99331CEA620: return False
    cache=base.get_first(0x150);raw=cache.get_first(0x912) if cache else None
    local=slot.get_first(0x2512) if slot else None
    if not raw or not local or not isinstance(raw.data,bytes) or len(raw.data)<4: return False
    count=struct.unpack_from('<I',raw.data)[0]
    if count != len(obj.data.polygons) or len(raw.data) != 4+20*count or count>1000000: return False
    operations=[]; pending=None
    for child in local.children:
        if child.types==0x230:
            if not isinstance(child.data,bytes) or len(child.data)!=4: return False
            pending=struct.unpack('<i',child.data)[0]
            if pending!=70:return False
        elif child.types==0x234:
            if pending!=70:return False
            basic=child.get_first(0x600)
            selected=basic.get_first(0x400) if basic else None
            bits=selected.get_first(0x2700) if selected else None
            params=[c for c in basic.children if c.types==0x410] if basic else []
            if not bits or not isinstance(bits.data,bytes) or len(bits.data)<4 or len(params)!=1: return False
            data=bits.data; size=struct.unpack_from('<I',data)[0]
            if size>1000000 or len(data)<4+(size+7)//8:return False
            param=params[0].data
            if not isinstance(param,bytes) or len(param)!=8:return False
            key,value=struct.unpack('<ii',param)
            if key!=58 or value<0 or value>255:return False
            selection=[i for i in range(size) if data[4+i//8] & (1<<(i%8))]
            operations.append((size,selection,value)); pending=None
        elif child.types==0x238: return False
    if pending is not None or not operations:return False
    # A final all-face operation resets any earlier history.
    reset = next((i for i in range(len(operations)-1,-1,-1) if len(operations[i][1])==operations[i][0]),None)
    if reset is None or reset==len(operations)-1:return False
    edges={};parent=list(range(count))
    def root(x):
        while parent[x]!=x:
            parent[x]=parent[parent[x]]; x=parent[x]
        return x
    for i in range(count):
        a,b,c,_,flags,_=struct.unpack_from('<IIIIHH',raw.data,4+20*i)
        for j,(u,v) in enumerate(((a,b),(b,c),(c,a))):
            edges.setdefault((min(u,v),max(u,v)),[]).append((i,u,v,bool(flags & (1<<j))))
    for adjacent in edges.values():
        if len(adjacent)!=2:return False
        a,b=adjacent
        if a[1]!=b[2] or a[2]!=b[1] or a[3]!=b[3]:return False
        if not a[3]:
            x,y=root(a[0]),root(b[0])
            if x!=y: parent[max(x,y)]=min(x,y)
    groups={}
    for i in range(count):groups.setdefault(root(i),[]).append(i)
    groups=sorted(groups.values(),key=min)
    # Max limits saved selections to the current polygon count. The
    # all-selected reset must cover that count; excess saved bits are ignored.
    if operations[reset][0] < len(groups):return False
    chosen={}
    for size,selection,value in operations[reset+1:]:
        for idx in selection:
            if idx < len(groups):chosen[idx]=value
    # Inferred ordering is intentionally not presented as an actual assignment.
    attribute=obj.data.attributes.get('max_candidate_material_id') or obj.data.attributes.new('max_candidate_material_id','INT','FACE')
    values=[-1]*count
    for index,value in chosen.items():
        for triangle in groups[index]: values[triangle]=value
    attribute.data.foreach_set('value',values)
    obj['max_candidate_material_faces'] = sum(v>=0 for v in values)
    obj['max_candidate_polygon_count'] = len(groups)
    obj['max_candidate_base_material_id'] = operations[reset][2]
    saved_bounds = slot.get_first(0x2511)
    if saved_bounds and isinstance(saved_bounds.data, tuple) and len(saved_bounds.data) == 6 and obj.data.vertices:
        measured = ([min(v.co[j] for v in obj.data.vertices) for j in range(3)] +
                    [max(v.co[j] for v in obj.data.vertices) for j in range(3)])
        obj['max_candidate_input_bounds_error'] = max(abs(a-b) for a,b in zip(measured,saved_bounds.data))
    obj['max_candidate_material_warning']='Inferred topology and polygon order; attribute is not an applied assignment'
    return True


def recovery_edit_poly_transforms_exact(obj, slot, base):
    """Replay saved unconstrained transforms on a verified raw Editable Poly.

    Max 2014 EditPolyOps.cpp stores one Point3 offset per vertex in 0x12c4;
    transform Do adds those offsets in vertex order. Never remap approximate
    meshes, topology-changing histories, constraints or preserve-map edits.
    """
    if obj.type != 'MESH' or obj.data.users != 1 or not base or get_guid(base) != EDIT_POLY:
        return False
    mesh_chunk = base.get_first(0x08fe)
    vertices_chunk = mesh_chunk.get_first(0x100) if mesh_chunk else None
    faces_chunk = mesh_chunk.get_first(0x11a) if mesh_chunk else None
    local = slot.get_first(0x2512) if slot else None
    raw = getattr(vertices_chunk, 'data', None)
    if not local or not faces_chunk or not isinstance(raw, bytes) or len(raw) < 4:
        return False
    count = struct.unpack_from('<I', raw)[0]
    if not count or count > 1000000 or len(raw) != 4 + count * 16 or count != len(obj.data.vertices):
        return False
    # Ensure importer retained the source index order and source polygon loops.
    try:
        source_verts = [struct.unpack_from('<3f', raw, 8 + 16*i) for i in range(count)]
        if any(not all(math.isfinite(v) for v in xyz) for xyz in source_verts): return False
        if any(any(abs(vertex.co[j]-xyz[j]) > max(1e-5, abs(xyz[j])*1e-6)
                   for j in range(3)) for vertex, xyz in zip(obj.data.vertices, source_verts)):
            return False
        source_faces = calc_point_3d(faces_chunk)
        if len(source_faces) != len(obj.data.polygons): return False
        if any(tuple(face.points) != tuple(poly.vertices) for face, poly in zip(source_faces, obj.data.polygons)):
            return False
    except (ValueError, IndexError, TypeError, struct.error):
        return False
    if local.get_first(0x260) or local.get_first(0x268): return False
    paint = local.get_first(0x240)
    if paint and (getattr(paint, 'children', None) or getattr(paint, 'data', b'')):
        return False
    ops = []
    current = None
    for child in getattr(local, 'children', []):
        if child.types == 0x230:
            if not isinstance(child.data, bytes) or len(child.data) != 4: return False
            if current is not None: ops.append(current)
            current = {'id': struct.unpack('<i', child.data)[0], 'params': None, 'data': None}
        elif child.types in (0x234, 0x238):
            if current is None: return False
            key = 'params' if child.types == 0x234 else 'data'
            if current[key] is not None: return False
            current[key] = child
    if current is not None: ops.append(current)
    # Limit transient decoded offsets for large or malformed histories.
    if not ops or len(ops) > 10000 or len(ops) * count > 5000000: return False
    all_offsets = []
    for op in ops:
        if op['id'] != 53 or op['params'] is None or op['data'] is None: return False
        basic = op['params'].get_first(0x600)
        if not basic: return False
        params = {}
        for c in getattr(basic, 'children', []):
            if c.types != 0x410: continue
            if not isinstance(c.data, bytes) or len(c.data) != 8: return False
            key, value = struct.unpack('<ii', c.data); key &= 0xffff
            if key in params: return False
            params[key] = value
        if params != {14: 0, 71: 0}: return False
        count_chunk = op['data'].get_first(0x12c3)
        offset_chunk = op['data'].get_first(0x12c4)
        if not count_chunk or not offset_chunk: return False
        if not isinstance(count_chunk.data, bytes) or len(count_chunk.data) != 4: return False
        if struct.unpack('<I', count_chunk.data)[0] != count: return False
        data = offset_chunk.data
        if not isinstance(data, bytes) or len(data) != count * 12: return False
        values = struct.unpack('<%df' % (count * 3), data)
        if not all(math.isfinite(x) for x in values): return False
        all_offsets.append(values)
    # Check all results before changing anything, then apply the full history.
    coords = [list(v.co) for v in obj.data.vertices]
    try:
        for values in all_offsets:
            for i in range(count):
                for axis in range(3):
                    # Max Point3 stores each intermediate result as float32.
                    value = coords[i][axis] + values[3*i+axis]
                    coords[i][axis] = struct.unpack('<f', struct.pack('<f', value))[0]
    except (OverflowError, struct.error):
        return False
    if not all(math.isfinite(c) and abs(c) < 1e30 for v in coords for c in v): return False
    obj.data.vertices.foreach_set('co', [c for xyz in coords for c in xyz])
    obj.data.update()
    obj['max_edit_poly_transform_count'] = len(all_offsets)
    obj['max_edit_poly_transform_note'] = ('Saved unconstrained vertex offsets replayed on matching raw Editable Poly; '
        'animation, transforms and visual equivalence not independently verified')
    return True


def recovery_edit_poly_history(slot):
    """Preserve SDK-identified operation data without assuming mesh indices match."""
    local = slot.get_first(0x2512)
    if not local:
        return []
    # Names are from the 3ds Max 2014 SDK epolyModButtonOp enum.
    known = {10:'Delete Vertex', 11:'Delete Face', 21:'Slice Face', 22:'Weld Vertex',
             32:'Bevel Face', 35:'Cut', 41:'Extrude Face', 43:'Connect Edge',
             49:'Remove Vertex', 50:'Remove Edge', 53:'Transform', 58:'Attach',
             59:'Target Weld Vertex', 68:'Auto Smooth', 70:'Set Material', 78:'Make Planar Z'}
    result = []
    for item in getattr(local, 'children', []):
        data = getattr(item, 'data', None)
        if item.types == 0x230 and isinstance(data, bytes) and len(data) == 4:
            op_id = struct.unpack('<i', data)[0]
            result.append({'id': op_id, 'sdk_name': known.get(op_id, 'unknown')})
        elif result and item.types == 0x238 and result[-1]['id'] == 35:
            cut = item.get_first(0x840)
            raw = getattr(cut, 'data', None)
            if not isinstance(raw, bytes) or len(raw) < 4:
                continue
            count = struct.unpack_from('<i', raw)[0]
            # LocalCutData::Save writes count, levels, indices, start, end, normal.
            if count < 0 or count > 100000 or len(raw) != 4 + count * 44:
                result[-1]['cut_data_status'] = 'invalid size or count'
                continue
            levels = struct.unpack_from('<%di' % count, raw, 4) if count else ()
            indices = struct.unpack_from('<%di' % count, raw, 4 + count * 4) if count else ()
            vectors = struct.unpack_from('<%df' % (count * 9), raw, 4 + count * 8) if count else ()
            if not all(math.isfinite(x) for x in vectors):
                result[-1]['cut_data_status'] = 'nonfinite coordinates'
                continue
            cuts = []
            for i in range(count):
                cuts.append({'start_level': levels[i], 'start_index': indices[i],
                             'start': vectors[i*3:i*3+3],
                             'end': vectors[count*3+i*3:count*3+i*3+3],
                             'normal': vectors[count*6+i*3:count*6+i*3+3]})
            result[-1]['cuts'] = cuts
    return result


def recovery_cut_prefix(obj, slot):
    """Replay complete leading Cut operations. A failed operation leaves its input intact."""
    history = recovery_edit_poly_history(slot)
    if not history or history[0]['id'] != 35 or obj.type != 'MESH':
        return 0, len(history)
    if __package__:
        from .planar_cut import planar_cap_cuts
    else:
        from planar_cut import planar_cap_cuts
    local = slot.get_first(0x2512)
    records = []
    for child in local.children:
        if child.types == 0x230:
            records.append([])
        elif records:
            records[-1].append(child)
    done = 0
    for op, record in zip(history, records):
        if op['id'] != 35 or not op.get('cuts') or [c.types for c in record] != [0x234,0x238]:
            break
        basic = record[0].get_first(0x600)
        if not basic or [c.types for c in basic.children] != [0x400,0x410]:
            break
        if basic.children[0].data or basic.children[1].data != struct.pack('<ii',15,0):
            break
        if not planar_cap_cuts(obj,op['cuts']):
            break
        done += 1
    return done, len(history)


def create_shell(context, settings, node, shell, mat, mtx):
    refs = get_references(shell)
    if not refs: return []
    created, uid = create_mesh(context, settings, node, refs[-1], mat, mtx)
    modifiers = [ref for ref in refs[:-1] if ref is not None]
    slots = [child for child in shell.children if child.types == 0x2500]
    for object_index, obj in enumerate(created):
        names = [str(get_cls_name(mod)) for mod in modifiers]
        obj['max_modifier_stack_top_to_bottom'] = ' | '.join(names)
        # Preserve links and operation IDs even when we cannot replay them.
        edit_histories = []
        for mod_index, mod in enumerate(modifiers):
            if get_guid(mod) == 0x119617227A4202D0:
                profile_refs = get_references(mod)
                if len(profile_refs) > 1 and profile_refs[1] is not None:
                    obj['max_bevel_profile_source'] = get_node_name(profile_refs[1])
            if get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                edit_histories.append({'stack_index': mod_index, 'operations': recovery_edit_poly_history(slots[mod_index])})
                local = slots[mod_index].get_first(0x2512)
                ids = []
                if local:
                    for item in getattr(local, 'children', []):
                        if item.types == 0x230 and isinstance(item.data, bytes) and len(item.data) == 4:
                            ids.append(str(struct.unpack('<i', item.data)[0]))
                if ids: obj['max_edit_poly_operation_ids'] = ', '.join(ids)
        if edit_histories:
            import json
            obj['max_edit_poly_histories'] = json.dumps(edit_histories, separators=(',', ':'))
        applied = []
        unsupported = []
        blocked = False
        for index in reversed(range(len(modifiers))):
            mod = modifiers[index]
            restored = False
            # Unwrap UVW caches include its input object-space topology and
            # face-corner map, not just UV coordinates. No object-name rules.
            if get_guid(mod)==0x72ba4e1f02df2e3a and len(slots)==len(modifiers):
                from . import unwrap_cache
                cache=unwrap_cache.read_cache(mod,slots[index])
                verified_mats=bool(mat and get_guid(mat)==0x0200 and obj.get('max_submaterial_id_table'))
                if cache and not blocked and unwrap_cache.recover_uv(obj,mod,slots[index],cache,context,verified_mats,'UV' in settings[1]):
                    restored=True
                    applied.append('Unwrap UVW (saved face-corner map, topology verified)' if 'UV' in settings[1] else 'Unwrap UVW (topology verified; UV import disabled)')
                elif cache and blocked:
                    replacement=unwrap_cache.recover_geometry(obj,cache,slots[index],context,verified_mats,'UV' in settings[1])
                    if replacement:
                        obj=replacement
                        created[object_index]=obj
                        restored=True
                        blocked=False
                        applied.append('Unwrap UVW (saved geometry checkpoint)')

            if (not blocked and index==len(modifiers)-1 and len(slots)==len(modifiers)
                    and get_guid(mod)==0x71A075B779AA6E1D and obj.type=='CURVE'):
                if __package__:
                    from . import duplicate_attach
                else:
                    import duplicate_attach
                import sys
                replacement=duplicate_attach.replay(sys.modules[__name__],obj,refs[-1],slots[index],context,settings,node,mat)
                if replacement:
                    obj=replacement
                    created[object_index]=obj
                    restored=True
                    applied.append('Edit Poly face history and duplicate Attach (geometry validated)')
            if not blocked and not restored and len(slots)==len(modifiers) and get_guid(mod)==0x71A075B779AA6E1D:
                from . import lathe_attach
                import sys
                done,total=lathe_attach.replay(sys.modules[__name__],obj,refs[-1],modifiers,slots,index,'UV' in settings[1])
                if done:
                    restored=True
                    applied.append(f'Edit Poly Lathe and Attach ({done}/{total} operations, approximate)')
                    if done<total:
                        blocked=True
                        unsupported.append(f'Edit Poly remaining operations ({total-done})')
            if not blocked and not restored and len(slots)==len(modifiers) and get_guid(mod)==0x71A075B779AA6E1D:
                if __package__:
                    from . import face_replay
                else:
                    import face_replay
                import sys
                if face_replay.replay(sys.modules[__name__],obj,refs[-1],modifiers,slots,index,'UV' in settings[1]):
                    restored=True
                    applied.append('Edit Poly face history (saved selections and topology counts verified)')
            if (not blocked and index == len(modifiers)-1 and len(slots) == len(modifiers)
                    and get_guid(mod) == 0x71A075B779AA6E1D
                    and recovery_edit_poly_transforms_exact(obj, slots[index], refs[-1])):
                restored = True
                applied.append('Edit Poly saved vertex transforms (index-verified)')
            if not blocked and not restored and get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                if __package__:
                    from .connect_poly import connect_prefix
                else:
                    from connect_poly import connect_prefix
                done,total = connect_prefix(obj,slots[index],refs[-1]) if index==len(modifiers)-1 else (0,0)
                if done:
                    restored = True
                    applied.append(f'Edit Poly Connect and Transform ({done}/{total} operations, approximate)')
                    if done < total:
                        blocked = True
                        unsupported.append(f'Edit Poly remaining operations ({total-done})')
            if not blocked and not restored and get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                done, total = recovery_cut_prefix(obj, slots[index])
                if done:
                    applied.append(f'Edit Poly planar Cut ({done}/{total} operations, approximate)')
                    restored = True
                    if done < total:
                        blocked = True
                        unsupported.append(f'Edit Poly remaining operations ({total-done})')
            if not blocked and not restored and get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                if recovery_sphere_band_transforms(obj, slots[index]):
                    restored = True
                    applied.append('Edit Poly sphere latitude transforms (inferred)')
            if not blocked and not restored and get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                if recovery_partial_sphere_edits(obj, slots[index]):
                    restored = True
                    applied.append('Edit Poly sphere cap removal (inferred)')
            if not blocked and not restored and get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                replacement = recovery_spline_face_bevel(context, obj, slots[index])
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    applied.append('Edit Poly Bevel Face (approximate spline conversion)')
            if not blocked and not restored and get_guid(mod) == 0x71A075B779AA6E1D and len(slots) == len(modifiers):
                replacement = recovery_empty_edit_poly(context, obj, slots[index], slots[index-1] if index > 0 else None)
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    if replacement.get('max_edit_poly_bounds_stale'):
                        # Accepted as an opt-in approximation only; report it as
                        # unresolved rather than as a recovered operation.
                        unsupported.append('Edit Poly empty history (unverified: stale saved bounds)')
                    else:
                        applied.append('Edit Poly empty history (approximate spline conversion)')
            if not blocked and get_guid(mod) == 0x60 and obj.type == 'CURVE' and len(slots) == len(modifiers):
                local = slots[index].get_first(0x2512)
                # Edit Spline local data stores the edited BezierShape here.
                edited = recovery_splines(context, node, local) if local else []
                if edited:
                    temp = edited[0]
                    old_data = obj.data
                    obj.data = temp.data
                    bpy.data.objects.remove(temp, do_unlink=True)
                    if old_data.users == 0: bpy.data.curves.remove(old_data)
                    restored = True
                    applied.append('Edit Spline (stored shape)')
            if not blocked and not restored and get_guid(mod) == 0x119617227A4202D0 and index > 0 and len(slots) == len(modifiers):
                next_bounds = slots[index-1].get_first(0x2511)
                replacement = recovery_bevel_profile(context, obj, mod, next_bounds.data if next_bounds else None, slots[index])
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    applied.append('Bevel Profile (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x7F9E00001017 and index == 0 and len(slots) == len(modifiers) and obj.type=='CURVE' and len(obj.data.splines)>1:
                replacement=recovery_nested_bevel_profile(context,obj,mod,slots[index],node)
                if not replacement:
                    original_curve=obj.data;original_resolution=original_curve.resolution_u
                    original_curve.resolution_u=2;context.view_layer.update()
                    try:replacement=recovery_nested_bevel_profile(context,obj,mod,slots[index],node)
                    finally:original_curve.resolution_u=original_resolution
                if replacement:
                    obj=replacement;created[object_index]=obj;restored=True
                    applied.append('Bevel multiple contours (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x7F9E00001017 and index > 0 and len(slots) == len(modifiers):
                next_bounds = slots[index-1].get_first(0x2511)
                replacement = (recovery_nested_bevel_profile(context,obj,mod,slots[index],node,slots[index-1])
                               if obj.type=='CURVE' and len(obj.data.splines)>1 else
                               recovery_linear_bevel(context, obj, mod, slots[index], next_bounds.data if next_bounds else None))
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    applied.append('Bevel linear (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x119617227A4202D0 and index == 0 and len(slots) == len(modifiers) and obj.type == 'CURVE' and len(obj.data.splines)==1:
                original_curve=obj.data
                original_resolution=original_curve.resolution_u
                original_curve.resolution_u=1
                context.view_layer.update()
                try:replacement=recovery_bevel_profile(context, obj, mod, None, slots[index])
                finally:original_curve.resolution_u=original_resolution
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    applied.append('Bevel Profile coarse outline (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x119617227A4202D0 and index == 0 and len(slots) == len(modifiers):
                replacement = recovery_nested_bevel_profile(context, obj, mod, slots[index], node)
                if not replacement and obj.type=='CURVE' and len(obj.data.splines)>2:
                    original_curve=obj.data; original_resolution=original_curve.resolution_u
                    original_curve.resolution_u=2;context.view_layer.update()
                    try:replacement=recovery_nested_bevel_profile(context, obj, mod, slots[index], node)
                    finally:original_curve.resolution_u=original_resolution
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    applied.append('Bevel Profile multiple contours (approximate)')
            if (not blocked and not restored and get_guid(mod)==0x0BE41A6E2D7E702B
                    and len(slots)==len(modifiers) and recovery_symmetry(context,obj,mod,slots[index])):
                restored = True
                applied.append('Symmetry (static mirror)')
            if not blocked and not restored and get_guid(mod) == 0xB0:
                replacement = recovery_lathe(context, obj, mod)
                if replacement:
                    obj = replacement
                    created[object_index] = obj
                    restored = True
                    applied.append('Lathe (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x6D84E8D03B9B1A16 and recovery_shell_modifier(obj, mod):
                restored = True
                applied.append('Shell (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x491D29A70D727B3E and recovery_turbosmooth(obj, mod):
                restored = True
                applied.append('TurboSmooth (approximate)')
            if not blocked and not restored and get_guid(mod) == 0xF72B1 and len(slots) == len(modifiers) and 'UV' in settings[1]:
                # Static mapping only when the source editable object's saved
                # selection level is object and no lower modifier can change it.
                base=refs[-1]
                sel=base.get_first(0x4038) if base else None
                static_allowed=(base and get_guid(base) in (EDIT_POLY,EDIT_MESH)
                    and sel and isinstance(sel.data,bytes) and sel.data==b'\x00'*4
                    and all(get_guid(x) in (0xF72B1,0x72BA4E1F02DF2E3A) for x in modifiers[index+1:]))
                projection=recovery_planar_uvw(obj, mod, slots[index],static_allowed)
                if projection:
                    restored = True
                    applied.append('UVW Map '+projection+' (approximate)')
            if not blocked and not restored and get_guid(mod) == 0x25215824 and len(slots) == len(modifiers):
                if recovery_uniform_xform(obj, mod, slots[index]):
                    restored = True
                    applied.append('XForm uniform scale (approximate)')
                elif recovery_affine_xform(obj, mod, slots[index]):
                    restored = True
                    applied.append('XForm affine (approximate)')
                elif recovery_context_xform(obj, mod, slots[index]):
                    restored = True
                    applied.append('XForm context')
            if not blocked and not restored and get_guid(mod) == 0xF8614 and recovery_flip_normals(obj, mod):
                restored = True
                applied.append('Normal flip')
            if restored:
                pass
            elif not blocked and get_guid(mod) == 0xA0 and recovery_apply_extrude(obj, mod):
                applied.append('Extrude')
            elif (not blocked and get_guid(mod) == 0x71A075B779AA6E1D
                  and obj.type == 'MESH' and obj.get('max_recovery', '').startswith('ProBoolean stored mesh cache')
                  and obj.get('max_edit_poly_operation_ids')
                  and all(x.strip() == '70' for x in obj['max_edit_poly_operation_ids'].split(','))):
                # These operations only set material IDs. Preserve the geometry,
                # but leave their material edits explicitly unrecovered.
                if len(slots) == len(modifiers):
                    recovery_mark_candidate_material_faces(obj, mod, slots[index], refs[-1])
                unsupported.append('Edit Poly material IDs (geometry unchanged)')
            elif not blocked and get_guid(mod) in (0xF72B1,0x72ba4e1f02df2e3a):
                # MappingMod::ChannelsChanged only includes texture/vertex
                # color. Unwrap saved UV topology is independent of geometric
                # topology. Keep missing UV work explicit, but let a verified
                # geometry operation above it proceed.
                unsupported.append(str(get_cls_name(mod))+' (mapping unresolved; geometry continued)')
            else:
                blocked = True
                unsupported.append(str(get_cls_name(mod)))
        if applied: obj['max_recovered_modifiers'] = ' | '.join(applied)
        if unsupported: obj['max_unrecovered_modifiers_bottom_to_top'] = ' | '.join(unsupported)
    return created


def create_plane(context, settings, node, plane, mat, mtx):
    created = []
    name = node.get_first(0x0962)
    filename, obtypes, search = settings
    parablock = get_references(plane)[0]
    if len(parablock.children[1].data) > 11:
        values = parablock.children
        length = get_float(values[1].data, len(values[1].data)-4)[0]
        width = get_float(values[2].data, len(values[2].data)-4)[0]
    else:
        try:
            length = get_float(parablock.children[2].get_first(0x100).data)[0]
            width = get_float(parablock.children[3].get_first(0x100).data)[0]    
        except:
            length = UNPACK_BOX_DATA(parablock.children[1].data)[6]
            width = UNPACK_BOX_DATA(parablock.children[2].data)[6]
    bpy.ops.mesh.primitive_plane_add(size=1.0, scale=(width, length, 0.0))
    obj = context.selected_objects[0]
    if name is not None:
        obj.name = name.data
    if ('MATERIAL' in obtypes):
        adjust_material(filename, search, obj, mat)
    adjust_matrix(obj, mtx)
    created.append(obj)
    return created


def create_box(context, settings, node, box, mat, mtx):
    created = []
    name = node.get_first(0x0962)
    filename, obtypes, search = settings
    parablock = get_references(box)
    if parablock:
        values = parablock[0].children
        if len(parablock[0].children[1].data) > 11:
            length = get_float(values[1].data, len(values[1].data)-4)[0]
            width = get_float(values[2].data, len(values[2].data)-4)[0]
            depth = get_float(values[3].data, len(values[3].data)-4)[0]
        else:
            try:
                length = get_float(values[2].get_first(0x100).data)[0]
                width = get_float(values[3].get_first(0x100).data)[0]
                depth = get_float(values[4].get_first(0x100).data)[0]
            except:
                length = UNPACK_BOX_DATA(values[1].data)[6]
                width  = UNPACK_BOX_DATA(values[2].data)[6]
                depth = UNPACK_BOX_DATA(values[3].data)[6]
        height = -depth if (depth < 0) else depth
        bpy.ops.mesh.primitive_cube_add(size=1.0, scale=(width, length, height))
        obj = context.selected_objects[0]
        if name is not None:
            obj.name = name.data
        if ('MATERIAL' in obtypes):
            adjust_material(filename, search, obj, mat)
    else:
        obj = bpy.data.objects.new(name.data, None)
        context.view_layer.active_layer_collection.collection.objects.link(obj)
        obj.empty_display_type = 'CUBE'
    adjust_matrix(obj, mtx)
    created.append(obj)
    return created


def create_sphere(context, settings, node, sphere, mat, mtx):
    created = []
    name = node.get_first(0x0962)
    filename, obtypes, search = settings
    parablock = get_references(sphere)[0]
    if len(parablock.children[1].data) > 11:
        values = parablock.children[1]
        rd = get_float(values.data, len(values.data)-4)[0]
    else:
        value = parablock.children[2].get_first(0x100)
        if value is None:
           value = parablock.children[3].get_first(0x100) 
        try:
            rd = get_float(value.data)[0]
        except:
            rd = UNPACK_BOX_DATA(parablock.children[1].data)[6]
    params = recovery_old_paramblock(parablock)
    segments = params.get(1, 32)
    hemi = params.get(3, 0.0)
    if not isinstance(segments, int) or not 4 <= segments <= 512: segments = 32
    # Chop removes the lower spherical cap at polar angle pi * (1 - hemisphere).
    partial = (isinstance(hemi, float) and 0.0 < hemi < 1.0
            and params.get(4, 0) == 0 and params.get(5, 0) == 0
            and params.get(7, 0) == 0 and rd > 0)
    if partial:
        phi_max = math.pi * (1.0 - hemi)
        # The saved Max selection sizes indicate an extra latitude at exact divisions.
        steps = max(2, math.floor(segments * (1.0 - hemi) / 2.0) + 1)
        verts = [(0.0, 0.0, rd)]
        for j in range(1, steps + 1):
            # Max uses segment-spaced latitude rings and clamps the final ring.
            # Avoid coincident rings at exact divisions, which make zero-area faces.
            exact_division = abs(phi_max / (math.tau / segments) - round(phi_max / (math.tau / segments))) < 1e-6
            phi = phi_max * j / steps if exact_division else min(phi_max, math.tau * j / segments)
            verts.extend((rd * math.sin(phi) * math.cos(math.tau*i/segments),
                          rd * math.sin(phi) * math.sin(math.tau*i/segments),
                          rd * math.cos(phi)) for i in range(segments))
        faces = [(0, 1+i, 1+(i+1)%segments) for i in range(segments)]
        for j in range(steps-1):
            top, bottom = 1+j*segments, 1+(j+1)*segments
            faces.extend((top+i, bottom+i, bottom+(i+1)%segments, top+(i+1)%segments)
                         for i in range(segments))
        faces.append(tuple(reversed(range(1+(steps-1)*segments, 1+steps*segments))))
        mesh = bpy.data.meshes.new(name.data if name else 'MAX Hemisphere')
        mesh.from_pydata(verts, [], faces); mesh.update()
        obj = bpy.data.objects.new(name.data if name else 'MAX Hemisphere', mesh)
        context.view_layer.active_layer_collection.collection.objects.link(obj)
        obj['max_recovery'] = 'Approximate chopped partial sphere; sphere topology, UVs and subsequent edits unverified'
        obj['max_sphere_hemisphere'] = hemi
        obj['max_sphere_segments'] = segments
        obj['max_sphere_latitudes_inferred'] = steps
    else:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=segments, ring_count=max(3, segments//2), radius=rd)
        obj = context.selected_objects[0]
        if name is not None:
            obj.name = name.data
        if isinstance(hemi, float) and abs(hemi) > 1e-6:
            obj['max_recovery'] = 'Sphere hemisphere parameter unsupported; full sphere placeholder'
            obj['max_unrecovered_sphere_hemisphere'] = hemi
        elif isinstance(hemi, float) and rd > 0:
            obj['max_full_sphere_segments'] = segments
    if ('MATERIAL' in obtypes):
        adjust_material(filename, search, obj, mat)
    adjust_matrix(obj, mtx)
    created.append(obj)
    return created


def create_torus_knot(context, settings, node, source, mat):
    """Reconstruct the static extended primitive from its saved parameter block."""
    from .torus_knot import mesh_geometry, configure_surface
    import json
    refs = get_references(source)
    params = recovery_old_paramblock(refs[0]) if refs else {}
    try:
        vertices, faces, texcoords = mesh_geometry(params)
    except (ValueError, OverflowError):
        return []
    mesh = bpy.data.meshes.new(get_node_name(node))
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    if mesh.validate() or not mesh.polygons:
        bpy.data.meshes.remove(mesh)
        return []
    configure_surface(mesh, params, texcoords, bool(params[13]) and 'UV' in settings[1])
    obj = bpy.data.objects.new(get_node_name(node), mesh)
    context.view_layer.active_layer_collection.collection.objects.link(obj)
    if 'MATERIAL' in settings[1] and mat:
        adjust_material(settings[0], settings[2], obj, mat)
    obj['max_recovery'] = 'Torus Knot static primitive reconstructed from Max 2014 geometry equations'
    obj['max_torus_knot_parameters'] = json.dumps(params, sort_keys=True)
    return [obj]


def create_torus(context, settings, node, torus, mat, mtx):
    created = []
    name = node.get_first(0x0962)
    filename, obtypes, search = settings
    parablock = get_references(torus)[0]
    if len(parablock.children[1].data) > 11:
        values = parablock.children
        rd1 = get_float(values[1].data, len(values[1].data)-4)[0]
        rd2 = get_float(values[2].data, len(values[2].data)-4)[0]
    else:
        try:
            rd1 = get_float(parablock.children[2].get_first(0x100).data)[0]
            rd2 = get_float(parablock.children[3].get_first(0x100).data)[0]
        except:
            rd1 = UNPACK_BOX_DATA(parablock.children[1].data)[6]
            rd2 = UNPACK_BOX_DATA(parablock.children[2].data)[6]
    bpy.ops.mesh.primitive_torus_add(major_radius=rd1, minor_radius=rd2)
    obj = context.selected_objects[0]
    if name is not None:
        obj.name = name.data
    if ('MATERIAL' in obtypes):
        adjust_material(filename, search, obj, mat)
    adjust_matrix(obj, mtx)
    created.append(obj)
    return created


def recovery_cylinder_source(context,settings,node,cylinder,mat,mtx):
    # SDK cyl.cpp BuildCylinderMesh: unsliced cylinder has its origin on
    # the bottom cap, a center vertex, cap rings, body rings, top center.
    refs=get_references(cylinder)
    if not refs:return None
    p=recovery_old_paramblock(refs[0])
    radius,height=p.get(0),p.get(1)
    levels,caps,sides=p.get(2),p.get(3),p.get(4)
    if not all(isinstance(x,(int,float)) and math.isfinite(x) for x in (radius,height)):return None
    if radius<=0 or abs(height)<1e-7 or p.get(6)!=0:return None
    if not all(isinstance(x,int) and 1<=x<=256 for x in (levels,caps)) or not isinstance(sides,int) or not 3<=sides<=512:return None
    if sides*(levels+2*caps)>200000:return None
    rings=[(radius*(i+1)/caps,0.) for i in range(caps)]
    rings += [(radius,height*i/levels) for i in range(1,levels)]
    rings += [(radius*(1-i/caps),height) for i in range(caps)]
    mesh=Mesh3d();points=[(0.,0.,0.)]
    sign=1 if height>0 else -1
    for r,z in rings:
        points += [(r*math.cos(sign*math.tau*j/sides),r*math.sin(sign*math.tau*j/sides),z) for j in range(sides)]
    points.append((0.,0.,height))
    mesh.verts=[x for v in points for x in v]
    smooth=bool(p.get(5,1))
    def face(f,grp,mid):
        mesh.faces.append(tuple(f));mesh.smoothing.append(grp);mesh.mats.append(mid)
    for j in range(sides):face((0,1+(j+1)%sides,1+j),1,1)
    for i in range(len(rings)-1):
        group=1 if i<caps-1 or i>=caps+levels-1 else (8 if smooth else 0)
        mid=0 if i<caps-1 else 1 if i>=caps+levels-1 else 2
        for j in range(sides):
            a=1+i*sides+j;b=a+sides;c=1+(i+1)*sides+(j+1)%sides;d=1+i*sides+(j+1)%sides
            face((a,c,b),group,mid);face((a,d,c),group,mid)
    top=len(points)-1;base=1+(len(rings)-1)*sides
    for j in range(sides):face((top,base+j,base+(j+1)%sides),1,0)
    if p.get(9,1) and 'UV' in settings[1]:
        # Legacy Max cylindrical projection: Z rotation, seam duplication.
        uv=[];indices=[]
        for poly in mesh.faces:
            vals=[]
            for idx in poly:
                x,y,z=points[idx]
                u=(math.atan2(x,-y)+math.pi)/math.tau if x*x+y*y>1e-12 else .5
                vals.append((u,z/height,0.))
            if max(v[0] for v in vals)-min(v[0] for v in vals)>.5:
                vals=[(u+1 if u<.5 else u,v,w) for u,v,w in vals]
            indices.append(tuple(range(len(uv),len(uv)+len(vals))));uv.extend(vals)
        mesh.maps=[1];mesh.cords=[[x for v in uv for x in v]];mesh.uvids=[indices]
    created=create_shape(context,settings,node,mesh,mat)
    for obj in created:
        adjust_matrix(obj,mtx)
        obj['max_cylinder_source_parameters']=[radius,height,levels,caps,sides,int(smooth)]
        obj['max_cylinder_recovery']='SDK unsliced segmented geometry; UV mapping approximated'
    return created


def create_cylinder(context, settings, node, cylinder, mat, mtx):
    source=recovery_cylinder_source(context,settings,node,cylinder,mat,mtx)
    if source is not None:return source
    created = []
    name = node.get_first(0x0962)
    filename, obtypes, search = settings
    parablock = get_references(cylinder)
    if parablock:
        values = parablock[0].children
        if len(values[1].data) > 11:
            rd = get_float(values[1].data, len(values[1].data)-4)[0]
            hg = get_float(values[2].data, len(values[2].data)-4)[0]
        else:
            try:
                rd = get_float(values[2].get_first(0x100).data)[0]
                hg = get_float(values[3].get_first(0x100).data)[0]
            except:
                rd = UNPACK_BOX_DATA(values[1].data)[6]
                hg = UNPACK_BOX_DATA(values[2].data)[6]
        rad = -rd if (rd < 0) else rd
        height = -hg if (hg < 0) else hg
        bpy.ops.mesh.primitive_cylinder_add(radius=rad, depth=height)
        obj = context.selected_objects[0]
        if name is not None:
            obj.name = name.data
        if ('MATERIAL' in obtypes):
            adjust_material(filename, search, obj, mat)
    else:
        obj = bpy.data.objects.new(name.data, None)
        context.view_layer.active_layer_collection.collection.objects.link(obj)
    adjust_matrix(obj, mtx)
    created.append(obj)
    return created


def create_cone(context, settings, node, cone, mat, mtx):
    created = []
    name = node.get_first(0x0962)
    filename, obtypes, search = settings
    parablock = get_references(cone)[0]
    if len(parablock.children[1].data) > 11:
        values = parablock.children
        rd1 = get_float(values[1].data, len(values[1].data)-4)[0]
        rd2 = get_float(values[2].data, len(values[2].data)-4)[0]
        hgt = get_float(values[3].data, len(values[3].data)-4)[0]
    else:
        try:
            rd1 = get_float(parablock.children[2].get_first(0x100).data)[0]
            rd2 = get_float(parablock.children[3].get_first(0x100).data)[0]
            hgt = get_float(parablock.children[4].get_first(0x100).data)[0] 
        except:
            rd1 = UNPACK_BOX_DATA(parablock.children[1].data)[6]
            rd2 = UNPACK_BOX_DATA(parablock.children[2].data)[6]
            hgt = UNPACK_BOX_DATA(parablock.children[3].data)[6]
    height = -hgt if (hgt < 0) else hgt
    bpy.ops.mesh.primitive_cone_add(radius1=rd1, radius2=rd2, depth=height)
    obj = context.selected_objects[0]
    if name is not None:
        obj.name = name.data
    if ('MATERIAL' in obtypes):
        adjust_material(filename, search, obj, mat)
    adjust_matrix(obj, mtx)
    created.append(obj)
    return created


def create_skipable(context, node, skip):
    name = node.get_first(0x0962)
    if name is not None:
        name = name.data
        print("\tskipping %s '%s'... " % (skip, name))
    return []




def recovery_primitive_curve(context, node, msh, uid):
    refs = get_references(msh)
    if len(refs) < 2 or not refs[1]: return []
    params = {}
    for entry in getattr(refs[1], 'children', []):
        if entry.types != 2: continue
        index = entry.get_first(3)
        value = entry.get_first(0x100) or entry.get_first(0x101)
        if index and value and isinstance(index.data, bytes) and isinstance(value.data, bytes) and len(value.data) == 4:
            idx = struct.unpack('<I', index.data)[0]
            params[idx] = struct.unpack('<f' if value.types == 0x100 else '<i', value.data)[0]
    if uid == 0x1097 and 0 not in params:
        for key in (0, 1):
            value = recovery_pb2_literal(refs[1], key, 'float')
            if value is not None and math.isfinite(value): params[key] = value
    if 0 not in params: return []
    coords = []
    if uid == 0x1999:
        r = abs(params[0]); coords = [(r*math.cos(2*math.pi*i/64), r*math.sin(2*math.pi*i/64), 0) for i in range(64)]
    elif uid == 0x1097 and 1 in params:
        y, x = abs(params[0])/2, abs(params[1])/2
        coords = [(x*math.cos(2*math.pi*i/64), y*math.sin(2*math.pi*i/64), 0) for i in range(64)]
    elif uid == 0x1060 and 1 in params:
        radii = (max(abs(params[0]), abs(params[1])), min(abs(params[0]), abs(params[1])))
        coords = [(radii[0]*math.cos(2*math.pi*i/64), radii[0]*math.sin(2*math.pi*i/64), 0) for i in range(64)]
    elif uid == 0x1065 and 1 in params:
        y, x = abs(params[0])/2, abs(params[1])/2
        radius = min(abs(params.get(2,0)), x, y)
        if radius > 0:
            for cx,cy,start in [(x-radius,y-radius,0),(-x+radius,y-radius,90),(-x+radius,-y+radius,180),(x-radius,-y+radius,270)]:
                for i in range(9):
                    angle=math.radians(start+i*90/8)
                    coords.append((cx+radius*math.cos(angle),cy+radius*math.sin(angle),0))
        else: coords=[(x,y,0),(-x,y,0),(-x,-y,0),(x,-y,0)]
    elif uid == 0x1050 and 1 in params:
        radius=abs(params[0]); n=int(params[1])
        if n < 3 or n > 1000: return []
        corner=abs(params.get(3,0.0))
        if corner > 0 and corner < radius*math.cos(math.pi/n):
            # Approximate a regular polygon's circular corner fillets.
            center_radius=radius-corner/math.cos(math.pi/n)
            coords=[]
            for i in range(n):
                theta=2*math.pi*i/n
                cx,cy=center_radius*math.cos(theta),center_radius*math.sin(theta)
                for k in range(9):
                    angle=theta-math.pi/n+2*math.pi*k/(n*8)
                    coords.append((cx+corner*math.cos(angle),cy+corner*math.sin(angle),0))
        else:
            coords=[(radius*math.cos(2*math.pi*i/n),radius*math.sin(2*math.pi*i/n),0) for i in range(n)]
    if not coords: return []
    name=get_node_name(node); curve=bpy.data.curves.new(name,'CURVE'); curve.dimensions='3D'
    spline=curve.splines.new('POLY'); spline.points.add(len(coords)-1); spline.use_cyclic_u=True
    for point, xyz in zip(spline.points,coords): point.co=(*xyz,1)
    if uid == 0x1060:
        inner = curve.splines.new('POLY'); inner.points.add(63); inner.use_cyclic_u = True
        for i, point in enumerate(inner.points):
            angle = -2*math.pi*i/64
            point.co = (radii[1]*math.cos(angle), radii[1]*math.sin(angle), 0, 1)
    obj=bpy.data.objects.new(name,curve)
    obj['max_recovery']='Approximate base shape; modifiers and animated parameters not applied'
    context.view_layer.active_layer_collection.collection.objects.link(obj)
    return [obj]

def recovery_splines(context, node, msh):
    # Compact BezierShape knot streams; handle order is inferred, not verified.
    found = []
    def visit(chunk):
        children = getattr(chunk, "children", None) or []
        count = chunk.get_first(0x2900) if children else None
        knots = chunk.get_first(0x290A) if children else None
        if count and knots and isinstance(count.data, bytes) and isinstance(knots.data, bytes):
            n = struct.unpack_from("<I", count.data)[0]
            if 1 < n < 100000 and len(knots.data) == n * 52:
                closed = chunk.get_first(0x290D)
                found.append((n, knots.data, bool(struct.unpack_from("<I", closed.data)[0]) if closed and len(closed.data) >= 4 else False))
        for child in children:
            if getattr(child, "children", None): visit(child)
    visit(msh)
    if not found: return []
    name = get_node_name(node)
    curve = bpy.data.curves.new(name, 'CURVE')
    curve.dimensions = '3D'
    curve.resolution_u = 12
    for count, raw, closed in found:
        spline = curve.splines.new('BEZIER')
        spline.bezier_points.add(count - 1)
        spline.use_cyclic_u = closed
        for i, point in enumerate(spline.bezier_points):
            ktype, ltype, du, *values = struct.unpack_from('<iif9fI', raw, i * 52)
            point.co = values[0:3]
            point.handle_left_type = 'FREE'
            point.handle_right_type = 'FREE'
            point.handle_left = values[3:6]
            point.handle_right = values[6:9]
    obj = bpy.data.objects.new(name, curve)
    obj['max_recovery'] = 'Stored spline; handle order is unverified; modifiers not applied'
    context.view_layer.active_layer_collection.collection.objects.link(obj)
    return [obj]

def recovery_multi_material_ids(mat):
    """Decode a bounded literal Multi/Sub-Object ID table, or leave it unknown."""
    if not mat or get_guid(mat) != 0x0200: return None
    refs = get_references(mat)
    if len(refs) < 2 or not refs[0]: return None
    block = refs[0]
    for child in getattr(block, 'children', []):
        data = child.data
        if child.types != 0x100E or not isinstance(data, bytes) or len(data) < 19: continue
        if struct.unpack_from('<H', data)[0] != 3: continue
        if struct.unpack_from('<I', data, 2)[0] != 0x0801: return None
        count = struct.unpack_from('<I', data, 15)[0]
        if count != len(refs)-1 or count > 256 or len(data) != 19 + 5*count: return None
        result=[]
        for i in range(count):
            pos=19 + i*5
            if data[pos] != 0x40 or refs[i+1] is None: return None
            value=struct.unpack_from('<i',data,pos+1)[0]
            if value < 0 or value > 255 or value in result: return None
            result.append(value)
        return result
    return None


def recovery_align_multi_slots(obj, mat):
    ids = recovery_multi_material_ids(mat)
    if ids is None or len(obj.data.materials) != len(ids): return False
    materials = list(obj.data.materials)
    indexed = dict(zip(ids, materials))
    if all(ids[i] == i for i in range(len(ids))):
        obj['max_submaterial_id_table'] = ', '.join(str(x) for x in ids)
        return True
    obj.data.materials.clear()
    for i in range(max(ids)+1):
        material = indexed.get(i)
        if material is None:
            name = 'MAX unresolved material slot %d' % i
            material = bpy.data.materials.get(name) or bpy.data.materials.new(name)
            material.diffuse_color = (0.5,0.5,0.5,1.0)
        obj.data.materials.append(material)
    obj['max_submaterial_id_table'] = ', '.join(str(x) for x in ids)
    return True


def recovery_boolean_cache(context, settings, node, msh, mat):
    cached = msh.get_first(0x150)
    if not cached: return []
    verts = cached.get_first(0x914)
    faces = cached.get_first(0x912)
    if not verts or not faces: return []
    mesh = Mesh3d()
    mesh.verts = get_point_array(verts.data)
    mesh.faces, mesh.mats = get_mesh_polys(faces.data)
    if not mesh.verts or not mesh.faces: return []
    # ProBoolean stores an evaluated triangle-map cache alongside its mesh.
    # Accept it only when every face corner points at an existing map vertex.
    uv_vertices = cached.get_first(0x2394)
    uv_faces = cached.get_first(0x2396)
    if 'UV' in settings[1] and uv_vertices and uv_faces:
        try:
            coords = get_point_array(uv_vertices.data)
            indices = get_uvw_coords(uv_faces)
            if (len(coords) % 3 == 0 and len(indices) == len(mesh.faces)
                    and all(0 <= idx < len(coords) // 3 for face in indices for idx in face)):
                mesh.maps.append(1)
                mesh.cords.append(coords)
                mesh.uvids.append(indices)
        except (ValueError, IndexError, struct.error):
            print('MAX recovery: invalid ProBoolean UV cache for', get_node_name(node))
    created = create_shape(context, settings, node, mesh, mat)
    for obj in created:
        obj['max_recovery'] = 'ProBoolean stored mesh cache; later modifiers not applied'
    return created

def recovery_scene_object(context, node, uid, source):
    # Preserve scene nodes even when a renderer-specific light has no direct equivalent.
    name = get_node_name(node)
    if uid in {0x1001, 0x1002}:
        data = bpy.data.cameras.new(name)
        obj = bpy.data.objects.new(name, data)
        refs = get_references(source)
        block = refs[0] if refs else None
        params = recovery_old_paramblock(block) if block and not any(get_references(block)) else {}
        # The 2014 SimpleCamera SDK sample defines parameter indices and
        # CAMERA_IS_ORTHO (0x268c), CAMERA_MANUAL_CLIP (0x2686).
        fov = params.get(0)
        fov_type = params.get(8)
        target_distance = params.get(1)
        is_ortho = source.get_first(0x268c) is not None
        manual_clip = source.get_first(0x2686) is not None
        data.type = 'ORTHO' if is_ortho else 'PERSP'
        obj['max_camera_projection_source'] = 'orthographic' if is_ortho else 'perspective'
        obj['max_camera_manual_clip'] = manual_clip
        valid_fov = (isinstance(fov, float) and math.isfinite(fov)
                     and 0.01 < fov < math.pi - 0.01)
        if valid_fov:
            obj['max_candidate_fov_radians'] = fov
        if is_ortho and valid_fov and isinstance(target_distance, float) and math.isfinite(target_distance) and target_distance > 0:
            # SDK sample computes orthographic width using target distance.
            # Aspect and import scaling need a reference render for confirmation.
            width = 2.0 * target_distance * math.tan(fov / 2.0)
            if math.isfinite(width) and 0.0001 <= width <= 1e12:
                data.ortho_scale = width
                obj['max_candidate_ortho_width'] = width
        elif not is_ortho and valid_fov:
            data.sensor_fit = 'HORIZONTAL'
            data.angle = fov
        near, far = params.get(2), params.get(3)
        if manual_clip and all(isinstance(v, (int, float)) and math.isfinite(v) for v in (near, far)) and 0 < near < far:
            data.clip_start, data.clip_end = near, far
        obj['max_recovery'] = ('Camera projection and literal parameters from Max 2014 SDK; '
                               'orthographic framing, aspect and target behavior need reference verification')
        # Literal camera parameters from the legacy paramblock, preserved as source
        # metadata (v28). Semantics unverified: param 0 is treated as FOV above; the
        # rest are candidates for lens/clip values (e.g. 250/1000 near/far) and are
        # NOT applied. Recorded so the original Max values survive the import.
        if params:
            obj['max_camera_literal_params'] = {str(k): round(v, 6) for k, v in params.items()}
            obj['max_camera_literal_note'] = ('Legacy paramblock literals from the camera parameter block; '
                                              'param 0 is the SDK field-of-view parameter; remaining values (lens/clip '
                                              'candidates) preserved but not applied; semantics unverified')
        RECOVERY_SCENE_INFO['cameras'].append({
            'name': name, 'guid': hex(uid),
            'projection': 'orthographic' if is_ortho else 'perspective',
            'fov_applied': bool(not is_ortho and valid_fov),
            'literal_params': {str(k): round(v, 6) for k, v in params.items()} if params else None,
            'note': 'Active render camera not identified in this file; framing must be verified manually',
        })
    elif uid in {0x875C10001B669, 0x875C20001B669, 0x522E47057BF61478, 0x382151B1335C655C}:
        kind = 'POINT' if uid == 0x875C10001B669 else 'SPOT' if uid == 0x875C20001B669 else 'AREA'
        data = bpy.data.lights.new(name, kind)
        obj = bpy.data.objects.new(name, data)
        obj.hide_render = True
        obj['max_recovery'] = 'Approximate light placeholder; source renderer and light settings not recovered; disabled for render'
        # Decode legacy parameter records from every old-style ref block (v28).
        records = {}
        for ref in get_references(source):
            if ref is not None and getattr(ref, 'types', 0) == 2:
                for k, v in recovery_legacy_param_records(ref).items():
                    records.setdefault(k, v)
        if records:
            obj['max_light_param_records'] = {str(k): {'type': t, 'values': v} for k, (t, v) in records.items()}
        color = None
        for tcode, vals in records.values():
            if len(vals) == 3 and all(isinstance(x, float) for x in vals):
                color = [round(x, 6) for x in vals]
                break
        if uid == 0x522E47057BF61478:  # Sky (skylight-like source)
            # SkyLight.dlo ParamBlockDesc2: color=0, multiplier=10,
            # enabled=13; TexSkyParams: map-on=3, sky-mode=7.
            # Mode 0 uses the scene environment; mode 1 uses sky color.
            rgb_record = records.get(0)
            color = ([round(x, 6) for x in rgb_record[1]]
                     if rgb_record and len(rgb_record[1]) == 3
                     and all(isinstance(x, float) and math.isfinite(x) for x in rgb_record[1]) else None)
            def sky_scalar(key):
                entry = records.get(key)
                return entry[1][0] if entry and len(entry[1]) == 1 else None
            enabled = sky_scalar(13)
            mode = sky_scalar(7)
            map_on = sky_scalar(3)
            strength = None
            if 10 in records:
                tcode, vals = records[10]
                if len(vals) == 1 and isinstance(vals[0], float):
                    strength = round(vals[0], 6)
            RECOVERY_SCENE_INFO['environment'].append({
                'name': name, 'kind': 'sky', 'source_guid': hex(uid),
                'color': color,
                'color_evidence': 'SkyLight.dlo parameter 0 (color)' if color else None,
                'enabled': bool(enabled) if enabled in (0, 1) else None,
                'sky_mode': mode,
                'sky_color_map_on': bool(map_on) if map_on in (0, 1) else None,
                'strength': strength,
                'strength_note': ('SkyLight.dlo parameter 10: source multiplier; Blender intensity equivalence unverified'
                                  if strength is not None else 'no multiplier candidate found'),
                'apply': bool(enabled == 1 and mode == 1 and map_on == 0),
                'note': ('Scene environment or color-map lighting is not yet recovered; no World color applied'
                         if not (enabled == 1 and mode == 1 and map_on == 0) else
                         'World color is an approximation; intensity and appearance need comparison'),
            })
        elif uid == 0x382151B1335C655C:  # mental ray Sky Portal
            RECOVERY_SCENE_INFO['environment'].append({
                'name': name, 'kind': 'sky_portal', 'source_guid': hex(uid),
                'color': color,
                'apply': False,
                'note': 'mental ray sky portal; no Blender equivalent; metadata only',
            })
        else:
            RECOVERY_SCENE_INFO['lights'].append({
                'name': name, 'kind': kind, 'source_guid': hex(uid),
                'color': color,
                'param_records': {str(k): {'type': t, 'values': v} for k, (t, v) in records.items()},
                'note': 'Placeholder light disabled for render; parameters preserved as metadata only',
            })
    else:
        obj = bpy.data.objects.new(name, None)
        obj.empty_display_type = 'PLAIN_AXES'
        obj['max_recovery'] = 'Helper node and transform; display and target settings not recovered'
        if uid == 0x2013:
            refs=get_references(source)
            size=recovery_pb2_literal(refs[0],0,'float') if refs else None
            if isinstance(size,float) and math.isfinite(size) and 0.0 < size < 1e8:
                obj.empty_display_size=size
                obj['max_point_display_size_inferred']=size
                obj['max_recovery']='Point helper and transform; display size inferred from saved parameter; other display settings unverified'
    obj['max_source_class_id'] = hex(uid)
    context.view_layer.active_layer_collection.collection.objects.link(obj)
    return [obj]

def create_mesh(context, settings, node, msh, mat, mtx):
    created = []
    uid = get_guid(msh)
    if msh is not None:
        object_list.clear()
        if uid == 0x2257F99331CEA620:
            created = recovery_boolean_cache(context, settings, node, msh, mat)
        elif uid in {0x1999, 0x1065, 0x1050, 0x1060, 0x1097}:
            created = recovery_primitive_curve(context, node, msh, uid)
        elif uid in {0xA, 0x1040}:
            created = recovery_splines(context, node, msh)
        elif (uid in {POLY_MESH, EDIT_POLY}):
            created = create_editable_poly(context, settings, node, msh, mat)
        elif msh.get_first(0x08FE) and (uid in {0x10, 0x11, 0x12, 0x16, 0x19, EDIT_MESH}):
            created = create_editable_mesh(context, settings, node, msh, mat)
        elif (uid in {0x10, 0x14, 0x19} and 'PRIMITIVE' in settings[1]):
            created = create_box(context, settings, node, msh, mat, mtx)
        elif (uid == 0x011 and 'PRIMITIVE' in settings[1]):
            created = create_sphere(context, settings, node, msh, mat, mtx)
        elif (uid == 0x012 and 'PRIMITIVE' in settings[1]):
            created = create_cylinder(context, settings, node, msh, mat, mtx)
        elif uid == 0x720 and 'PRIMITIVE' in settings[1]:
            created = create_torus_knot(context, settings, node, msh, mat)
        elif (uid == 0x020 and 'PRIMITIVE' in settings[1]):
            created = create_torus(context, settings, node, msh, mat, mtx)
        elif (uid == CONE and 'PRIMITIVE' in settings[1]):
            created = create_cone(context, settings, node, msh, mat, mtx)
        elif (uid == PLANE and 'PRIMITIVE' in settings[1]):
            created = create_plane(context, settings, node, msh, mat, mtx)
        elif (uid in {0x2032, 0x2033}):
            created = create_shell(context, settings, node, msh, mat, mtx)
        elif uid in {0x1001, 0x1002} and 'CAMERA' in settings[1]:
            created = recovery_scene_object(context, node, uid, msh)
        elif uid in {0x875C10001B669, 0x875C20001B669, 0x522E47057BF61478, 0x382151B1335C655C} and 'LIGHT' in settings[1]:
            created = recovery_scene_object(context, node, uid, msh)
        elif uid in {0x2013, 0x1020} and 'EMPTY' in settings[1]:
            created = recovery_scene_object(context, node, uid, msh)
        elif (uid == DUMMY and 'EMPTY' in settings[1]):
            created = [create_dummy_object(context, node, uid)]
        elif (uid == BIPED_OBJ and 'ARMATURE' in settings[1]):
            created = [create_dummy_object(context, node, uid)]
        elif (uid == BOOLEAN):
            boolrefs = get_references(get_references(msh)[0])
            for ref in boolrefs:
                created, uid = create_mesh(context, settings, node, ref, mat, mtx)  
        else:
            skip = SKIPPABLE.get(uid)
            if (skip is not None):
                created = create_skipable(context, node, skip)
    return created, uid


def create_object(context, settings, node, transform):
    parent = get_node_parent(node)
    nodename = get_node_name(node)
    parentname = get_node_name(parent)
    prs, msh, mat, lyr = get_matrix_mesh_material(node)
    created, uid = create_mesh(context, settings, node, msh, mat, prs)
    created = [idx for ob, idx in enumerate(created) if idx not in created[:ob]]
    for obj in created:
        if obj.name != nodename:
            parent_dict[obj.name] = parentname
        if 'MATERIAL' in settings[1] and mat and obj.type in {'MESH','CURVE'} and not obj.data.materials:
            adjust_material(settings[0],settings[2],obj,mat)
        if (transform and obj.type in {'MESH', 'CURVE'}):
            nodeloca = node.get_first(0x96A)
            noderota = node.get_first(0x96B)
            nodesize = node.get_first(0x96C)
            quats = noderota.data if noderota else (0.0, 0.0, 0.0, 1.0)
            pivot = mathutils.Vector(nodeloca.data if nodeloca else (0.0, 0.0, 0.0))
            angle = max_quaternion(quats)
            scale = mathutils.Vector(nodesize.data[:3] if nodesize else (1.0, 1.0, 1.0))
            p_mtx = mathutils.Matrix.LocRotScale(pivot, angle, scale)
            # Max object offsets occur after object-space modifiers. Applying
            # them to the input mesh can move a Lathe or XForm gizmo relative
            # to the geometry. Apply the offset after the recovered stack.
            identity=mathutils.Matrix.Identity(4)
            if obj.modifiers and any(abs(p_mtx[i][j]-identity[i][j])>1e-6 for i in range(4) for j in range(4)):
                group=bpy.data.node_groups.new('MAX object offset','GeometryNodeTree')
                group.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry')
                group.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
                inp=group.nodes.new('NodeGroupInput')
                out=group.nodes.new('NodeGroupOutput')
                trans=group.nodes.new('GeometryNodeTransform')
                trans.inputs['Translation'].default_value=pivot
                trans.inputs['Rotation'].default_value=angle.to_euler()
                trans.inputs['Scale'].default_value=scale
                group.links.new(inp.outputs['Geometry'],trans.inputs['Geometry'])
                final=trans.outputs['Geometry']
                if obj.type=='MESH' and p_mtx.to_3x3().determinant()<0:
                    flip=group.nodes.new('GeometryNodeFlipFaces')
                    group.links.new(final,flip.inputs['Mesh'])
                    final=flip.outputs['Mesh']
                    obj['max_baked_reflection_winding_corrected']=True
                group.links.new(final,out.inputs['Geometry'])
                mod=obj.modifiers.new('MAX object offset (after stack)','NODES');mod.node_group=group
                obj['max_object_offset_after_stack']=True
            else:
                obj.data.transform(p_mtx)
                if obj.type=='MESH' and p_mtx.to_3x3().determinant()<0:
                    obj.data.flip_normals()
                    obj.data.update()
                    obj['max_baked_reflection_winding_corrected']=True
            if obj.type=='MESH' and 'max_profile_post_pivot_expected_boundary' in obj:
                if not recovery_repair_profile_mesh(obj.data, obj['max_profile_post_pivot_expected_boundary']):
                    raise ValueError('Profile mesh failed validation after object-offset transform')
    matrix_dict[nodename] = create_matrix(prs)
    parent_dict[nodename] = parentname
    return nodename, created


def make_scene(context, settings, mscale, transform, parent):
    nodes = [chunk for chunk in parent.children
             if (isinstance(chunk, SceneChunk) and get_guid(chunk)==1 and get_super_id(chunk)==1)
             or get_node_parent(chunk)]
    # Names are display labels. Skylark legitimately has multiple MainTurretBase nodes.
    imported = {}
    local = {}
    for node in nodes:
        try:
            prs, _, _, _ = get_matrix_mesh_material(node)
            local[id(node)] = create_matrix(prs)
            _, imported[id(node)] = create_object(context, settings, node, transform)
        except Exception as exc:
            print("\tImportError: %s %s" % (exc, node), get_node_name(node))

    for node in nodes:
        objs = imported.get(id(node), ())
        if not objs:
            continue
        matrix = local[id(node)].copy()
        ancestor = get_node_parent(node)
        visited = {id(node)}
        parent_obj = None
        while ancestor and id(ancestor) not in visited:
            visited.add(id(ancestor))
            parents = imported.get(id(ancestor))
            if parents:
                parent_obj = parents[0]
                break
            if id(ancestor) in local:
                matrix = local[id(ancestor)] @ matrix
            ancestor = get_node_parent(ancestor)
        for obj in objs:
            previous = obj.matrix_world.copy()
            obj.parent = parent_obj
            if transform:
                # Blender evaluates parent chains itself, independently of file order.
                obj.matrix_basis = matrix if parent_obj else mscale @ matrix
            else:
                obj.matrix_world = mscale @ previous
            # Object transforms do not change Blender camera projection distances.
            if obj.type == 'CAMERA':
                scene_scale = abs(mscale.to_scale().x)
                if math.isfinite(scene_scale) and scene_scale > 0:
                    if obj.data.type == 'ORTHO' and 'max_candidate_ortho_width' in obj:
                        obj.data.ortho_scale = obj['max_candidate_ortho_width'] * scene_scale
                    if obj.get('max_camera_manual_clip'):
                        obj.data.clip_start *= scene_scale
                        obj.data.clip_end *= scene_scale


    if transform:
        from . import lookat
        lookat.reconstruct(sys.modules[__name__],context,nodes,imported,mscale)


def recovery_scene_render_candidates(filename):
    """Preserve RenderEnvironment candidates; active settings are unconfirmed."""
    import ntpath
    root = SCENE_LIST[0] if SCENE_LIST else None
    if root is None:
        return
    for node in getattr(root, 'children', []):
        try:
            if get_guid(node) != 0xEE448B23:
                continue
            settings_root = node.get_first(0x110)
            candidates = []
            if settings_root:
                for tag in (0x2000, 0x2100, 0x2300):
                    block = settings_root.get_first(tag)
                    if not block:
                        continue
                    def read_num(key, fmt):
                        chunk = block.get_first(key)
                        data = getattr(chunk, 'data', None)
                        return struct.unpack(fmt, data)[0] if isinstance(data, bytes) and len(data) == 4 else None
                    w, h = read_num(0x190, '<i'), read_num(0x200, '<i')
                    w2, h2 = read_num(0x500, '<i'), read_num(0x510, '<i')
                    aspect = read_num(0x210, '<f')
                    if w is not None and h is not None and 1 <= w <= 32768 and 1 <= h <= 32768:
                        candidates.append({'chunk': hex(tag), 'width_candidate': w,
                            'height_candidate': h, 'duplicate_width': w2, 'duplicate_height': h2,
                            'aspect_candidate': aspect if aspect is not None and math.isfinite(aspect) else None})
            refs = get_references(node)
            bitmap = refs[5] if len(refs) > 5 else None
            path = get_bitmap(bitmap) if bitmap and get_guid(bitmap) == 0x240 else None
            found = None
            if isinstance(path, str) and path:
                if os.path.isfile(path):
                    found = path
                else:
                    candidate = os.path.normpath(os.path.join(os.path.dirname(filename), '..', 'Artwork', ntpath.basename(path)))
                    if os.path.isfile(candidate): found = candidate
            config = RECOVERY_SCENE_INFO.get('render_config') or {}
            config.update({'dimension_candidates': candidates,
                'active_candidate': None, 'status': 'unverified; not applied',
                'environment_bitmap_candidate': path, 'located_bitmap_candidate': found})
            # Treat File Properties metadata as a saved snapshot. Require an
            # independent match to the primary RenderEnvironment dimensions.
            meta = config.get('document_summary') or {}
            primary = next((c for c in candidates if c['chunk'] == '0x2000'), None)
            try:
                sw, sh = int(meta.get('Render Width', '')), int(meta.get('Render Height', ''))
            except (TypeError, ValueError):
                sw = sh = 0
            if (primary and 1 <= sw <= 32768 and 1 <= sh <= 32768
                    and (sw, sh) == (primary['width_candidate'], primary['height_candidate'])
                    and (sw, sh) == (primary['duplicate_width'], primary['duplicate_height'])):
                config['saved_render_resolution'] = [sw, sh]
                config['status'] = 'saved metadata corroborated by primary RenderEnvironment dimensions'
                try: aspect = float(meta.get('Render Aspect', ''))
                except (TypeError, ValueError): aspect = None
                # A square value is unambiguous; non-square field semantics are
                # retained as metadata until pixel-vs-image aspect is proven.
                if aspect == 1.0 and primary['aspect_candidate'] == 1.0:
                    config['saved_square_pixels'] = True
            RECOVERY_SCENE_INFO['render_config'] = config
            RECOVERY_SCENE_INFO['render_config_note'] += (' RenderEnvironment contains multiple candidate dimension records and a bitmap reference; '
                'other configuration roles and environment mapping are not yet confirmed.')
            return
        except (AttributeError, IndexError, TypeError, ValueError, struct.error):
            continue


def read_scene(context, maxfile, settings, mscale, transform):
    global SCENE_LIST, META_DATA
    metasid = min(max(entry.sid for entry in maxfile.direntries if entry is not None), 11)
    SCENE_LIST = read_chunks(maxfile, 'Scene', SceneChunk)
    META_DATA = read_chunks(maxfile, maxfile.direntries[metasid].name, superId=metasid) if metasid >= 0xA else []
    recovery_scene_render_candidates(settings[0])
    make_scene(context, settings, mscale, transform, SCENE_LIST[0])
    # For debug: Print directory
    # print('Directory', maxfile.direntries[0].kids_dict.keys())


def read(context, filename, mscale, obtypes, search, transform):
    if (is_maxfile(filename)):
        settings = filename, obtypes, search
        maxfile = ImportMaxFile(filename)
        read_class_data(maxfile, filename)
        read_config(maxfile, filename)
        read_render_config(maxfile, filename)
        read_directory(maxfile, filename)
        read_class_directory(maxfile, filename)
        read_video_postqueue(maxfile, filename)
        read_scene(context, maxfile, settings, mscale, transform)
    else:
        print("File seems to be no 3D Studio Max file!")


def recovery_finalize_scene(context, apply_settings=False, use_candidate_environment=False, candidate_environment_path=""):
    """Store recovered scene-level info as metadata and optionally apply it.

    Metadata (always): scene['max_recovery_scene_info'] holds the JSON of
    RECOVERY_SCENE_INFO (environment/cameras/lights/render_config).

    Applied (only when apply_settings and evidence exists):
      - A supported enabled sky-color mode without an active map can create
        an approximate World. Scene-environment and mapped sky modes are
        preserved in metadata until their inputs can be recovered.
      - Source light objects stay disabled placeholders (hide_render=True), so
        applying the sky to the World never doubles illumination: no
        replacement light object is enabled anywhere.
      - Render settings: none identified in the sample file; nothing applied.
    """
    import json
    scene = context.scene
    info = RECOVERY_SCENE_INFO
    try:
        scene['max_recovery_scene_info'] = json.dumps(info, sort_keys=True, default=str)
    except (TypeError, ValueError):
        scene['max_recovery_scene_info'] = repr(info)
    applied = []
    if apply_settings:
        config = info.get('render_config') or {}
        size = config.get('saved_render_resolution')
        if (isinstance(size, list) and len(size) == 2
                and all(isinstance(n, int) and 1 <= n <= 32768 for n in size)):
            scene.render.resolution_x, scene.render.resolution_y = size
            scene.render.resolution_percentage = 100
            if config.get('saved_square_pixels'):
                scene.render.pixel_aspect_x = 1.0
                scene.render.pixel_aspect_y = 1.0
            applied.append('saved render resolution')
    if apply_settings:
        # Create an independent World: existing Worlds may be shared by other
        # scenes or contain arbitrary node graphs and non-default strength.
        # These inferred RGB values do not establish that the source sky was on.
        for env in info.get('environment', []):
            color = env.get('color')
            if (not env.get('apply') or env.get('kind') != 'sky'
                    or not isinstance(color, (list, tuple)) or len(color) != 3
                    or not all(isinstance(c, (int, float)) and math.isfinite(c) and 0.0 <= c <= 1.0 for c in color)):
                continue
            world = bpy.data.worlds.new('MAX Recovery Sky')
            world.use_nodes = True
            nt = world.node_tree
            if nt is None:
                bpy.data.worlds.remove(world)
                continue
            nt.nodes.clear()
            bg = nt.nodes.new('ShaderNodeBackground')
            output = nt.nodes.new('ShaderNodeOutputWorld')
            bg.inputs['Color'].default_value = (*color, 1.0)
            bg.inputs['Strength'].default_value = 1.0
            nt.links.new(bg.outputs['Background'], output.inputs['Surface'])
            world['max_recovery_note'] = ('Approximate sky: RGB inferred from source parameters; '
                'source enabled state and strength are unverified; Blender strength set to 1')
            scene.world = world
            applied.append(env.get('name', 'sky'))
            break  # multiple skylights require an explicit combination model
    if apply_settings and use_candidate_environment:
        # Explicit opt-in: mapping, environment enablement, orientation and
        # exposure are not decoded. Never alter a shared existing World.
        skies = [e for e in info.get('environment', [])
                 if e.get('kind') == 'sky' and e.get('enabled') is True and e.get('sky_mode') == 0]
        config = info.get('render_config') or {}
        path = (bpy.path.abspath(candidate_environment_path) if candidate_environment_path
                else config.get('located_bitmap_candidate'))
        if skies and path and os.path.isfile(path) and not any(e.get('apply') for e in info.get('environment', [])):
            try:
                image = bpy.data.images.load(path, check_existing=True)
                world = bpy.data.worlds.new('MAX Candidate Environment')
                world.use_nodes = True
                nt = world.node_tree
                if nt is None:
                    bpy.data.worlds.remove(world)
                else:
                    nt.nodes.clear()
                    tex = nt.nodes.new('ShaderNodeTexEnvironment')
                    tex.image = image
                    tex.projection = 'EQUIRECTANGULAR'
                    bg = nt.nodes.new('ShaderNodeBackground')
                    bg.inputs['Strength'].default_value = 1.0
                    out = nt.nodes.new('ShaderNodeOutputWorld')
                    nt.links.new(tex.outputs['Color'], bg.inputs['Color'])
                    nt.links.new(bg.outputs['Background'], out.inputs['Surface'])
                    world['max_recovery_note'] = ('User opted in to candidate bitmap; projection, '
                        'rotation, source enablement, exposure and strength are unverified')
                    scene.world = world
                    applied.append('candidate environment: ' + os.path.basename(path))
            except (RuntimeError, OSError, ValueError) as exc:
                scene['max_candidate_environment_error'] = str(exc)[:500]
    scene['max_recovery_scene_settings_applied'] = ', '.join(applied) if applied else 'none'


def load(operator, context, files=[], directory="", filepath="", scale_objects=1.0, use_collection=False,
         use_image_search=True, object_filter=None, use_apply_matrix=True, global_matrix=None,
         apply_scene_settings=False, use_candidate_environment=False, candidate_environment_path="",
         smooth_unknown=True, smoothing_angle=math.radians(30)):

    parent_dict.clear()
    matrix_dict.clear()
    for key in ('environment', 'cameras', 'lights'):
        RECOVERY_SCENE_INFO[key].clear()
    # render_config / render_config_note are filled per-file by read_render_config()
    # during read(); reset here so a previous import cannot leak into this one.
    RECOVERY_SCENE_INFO['render_config'] = None
    RECOVERY_SCENE_INFO['render_config_note'] = ''
    RECOVERY_SCENE_INFO['save_config_records'] = None

    context.window.cursor_set('WAIT')
    mscale = mathutils.Matrix.Scale(scale_objects, 4)
    if global_matrix is not None:
        mscale = global_matrix @ mscale

    if not object_filter:
        object_filter = {'MATERIAL', 'UV', 'PRIMITIVE', 'EMPTY'}

    default_layer = context.view_layer.active_layer_collection.collection

    if not len(files):
        files = [Path(filepath)]
        directory = Path(filepath).parent

    before_import=set(context.scene.objects)
    for fl in files:
        if use_collection:
            collection = bpy.data.collections.new(Path(fl.name).stem)
            context.scene.collection.children.link(collection)
            context.view_layer.active_layer_collection = context.view_layer.layer_collection.children[collection.name]
        read(context, os.path.join(directory, fl.name), mscale, obtypes=object_filter, search=use_image_search, transform=use_apply_matrix)

    if smooth_unknown:
        from . import smoothing
        smoothing.add_fallback([o for o in context.scene.objects if o not in before_import],smoothing_angle)
    recovery_finalize_scene(context, apply_scene_settings, use_candidate_environment, candidate_environment_path)

    parent_dict.clear()
    matrix_dict.clear()

    active = context.view_layer.layer_collection.children.get(default_layer.name)
    if active is not None:
        context.view_layer.active_layer_collection = active

    context.window.cursor_set('DEFAULT')

    return {'FINISHED'}
