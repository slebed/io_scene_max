# MAX Scene Recovery for Blender

Development fork of [Autodesk MAX Importer](https://github.com/nrgsille76/io_scene_max), focused on recovering archived 3ds Max scenes without a running 3ds Max installation.

The extension reads supported geometry, transforms, materials, UVs, scene objects and modifier data directly from MAX files. Unsupported operations are retained as recovery metadata where possible. Imports are not guaranteed to reproduce every modifier or animation rig exactly.

## Local layout

- `source/`: current Blender extension source (tested recovery v45, Blender 4.2+ manifest).
- `releases/`: locally archived installer ZIPs; not tracked in Git.
- `private-work/`: private scene tests, research artifacts and earlier working snapshots; not tracked in Git.

Install the recovery extension ZIP from Blender's Preferences > Get Extensions > Install from Disk. The import command appears under File > Import. The extension identifier remains `io_scene_max_recovery`.

## Credits

Based on the original importer by Sebastian Schrand, Jens M. Plonka and Philippe Lagadec, maintained upstream by Sebastian Sille (NRGSille). Its parser draws on FreeCAD Importer3D and olefile. The upstream license and copyright notices are retained.

This fork is under development; material and modifier support continues to be improved. No proprietary Autodesk binaries, SDKs, private MAX scenes or reverse-engineering dumps are included in the tracked source.