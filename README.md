# MAX Scene Recovery for Blender

**Read archived Autodesk 3ds Max (.max) scenes directly in Blender, without having to open or convert them in 3ds Max first.**

MAX Scene Recovery is a development fork of [NRG Sille's Autodesk MAX Importer](https://github.com/nrgsille76/io_scene_max). The original importer provides the foundation: a parser for the compound document format used by MAX files, scene-object extraction, mesh and material import. This fork expands the recovery of saved geometry, object transforms, procedural primitives, modifier histories, texture coordinates, shading, materials and scene settings.

The project was developed to recover older, highly detailed 3ds Max projects for which a working 3ds Max installation or exporter is no longer available. It is a best-effort scene recovery tool, not a complete Max evaluation engine or a guarantee of a lossless conversion.

## Current version

- **Recovery development version:** v45 (extension version `1.9.45`)
- **Extension ID:** `io_scene_max_recovery`
- **Blender:** 4.2 or later in the manifest; the current regression suite was run in Blender 5.3. Older supported Blender releases still need broader testing.
- **Platform:** Python-based Blender extension; the importer is not tied to an installed copy of Max or to the reverse-engineering tools used during development.
- **License:** GPL-3.0-or-later for the extension distribution. The original copyright notices and GPL-2.0-or-later source notices remain intact.

## What's improved over the upstream importer

The focus of this fork is on recovering a scene as it was modeled, rather than merely importing a base mesh, primitive placeholder or unevaluated shape.

### Geometry and primitives

- Improved recovery of Editable Mesh and Editable Poly data, including material IDs, texture mapping and smoothing information.
- Read saved spline contours and use them to reconstruct supported Extrude, Bevel, Bevel Profile and Lathe workflows.
- Recover supported extended primitives such as Torus Knot, including its saved parameters, cross-section variation and UV coordinates.
- Reconstruct unsliced cylinders from the original dimensions, segment counts, cap rings and base pivot instead of relying on Blender's default cylinder topology.
- Recover supported saved ProBoolean mesh caches.
- Use valid saved geometry checkpoints from Unwrap UVW where an earlier, unsupported geometry operation prevents a complete modifier replay.

The **MAX Torus Knot** mesh tool is also available independently of file import. It provides controls for the knot or circular base curve, radius, P/Q values, cross section, resolution, eccentricity, warp, twist, lumps, smoothing and UV mapping.

### Modifier stacks

Several Max modifiers can now be reconstructed from saved parameters or local modifier data. Where a direct Blender equivalent is suitable, a live Blender modifier is retained. In other cases, the importer reconstructs the saved geometry.

| Source modifier or operation | Recovery status |
| --- | --- |
| Extrude | Supported spline and guarded planar mesh cases |
| Lathe | Supported full revolutions with editable Screw modifier; saved normal flip and smoothing flags |
| Shell | Approximate equivalent for supported saved parameters |
| TurboSmooth | Approximate Subdivision Surface modifier |
| Bevel / Bevel Profile | Selected single- and multiple-contour profiles, including nested openings; approximate |
| Symmetry | Supported static mirror, slice and weld cases |
| XForm | Supported static uniform, affine and modifier-context transformations |
| Normal | Supported known flip behavior; source cache can verify winding |
| Edit Spline | Recovery of a stored edited shape where available |
| Edit Poly | Partial replay of saved vertex transforms, cuts, Connect, face operations, and selected Attach histories with topology checks |
| UVW Map | Guarded planar, cylindrical and box projections, preserving map-channel IDs |
| Unwrap UVW | Saved UV and face-corner map recovery where the current geometry matches the cache; guarded saved geometry checkpoints |

Not every combination is supported. An Edit Poly history can depend on the exact vertex, edge or face numbering produced by earlier operations. When that ordering cannot be justified, the importer avoids guessing. A known UV-only operation can be skipped without preventing an otherwise supported geometry modifier higher in the stack from being reconstructed.

### Object transforms, hierarchy and normals

- Preserve parenting and evaluate the scene hierarchy independently of node order in the file.
- Convert stored 3ds Max quaternions to Blender's rotation convention.
- Apply object offset transforms after the recovered object-space modifier stack.
- Correct the winding of baked reflected geometry and handle mirrored object transforms more faithfully.
- Reconstruct the static pose of supported single-target LookAt constraints from saved target/upnode references. Complex animated or relative-offset rigs are not fully evaluated.
- Decode source 32-bit smoothing groups and translate them to smooth faces and sharp edges. Source faces with a zero smoothing-group mask retain flat shading.
- Offer an adjustable **Smooth by Angle** fallback (30 degrees by default) when usable source smoothing information is unavailable, rather than overwriting authored smoothing groups.

Normals and smoothing are distinct from polygon topology. Explicit custom-normal records, where present, are not yet generally decoded.

### UVs and materials

- Retain actual saved UV channel identifiers, including nonconsecutive channels. Source texture channel 1 maps to Blender's primary UV map.
- Recover original face-corner UV data from structurally validated Unwrap UVW caches.
- Preserve source face material IDs and align supported Multi/Sub-Object IDs to Blender material slots.
- Preserve original source material names and class information; avoid conflating materials that happen to share a display name.
- Approximate supported mental ray **Arch & Design** and newer **Physical Material** parameters using Blender's Principled BSDF.
- Correctly distinguish Physical Material metalness, roughness, transmission and alpha, so an opaque metal is not accidentally imported as transparent.
- Preserve literal source material parameters and unresolved map references as metadata when possible.

Procedural maps, complex renderer-specific shaders, every texture-channel connection, animated material settings and certain partial Edit Poly material assignments remain incomplete.

### Scene settings

- Recover supported cameras, lights and helpers, retaining source color, intensity, target and projection-related evidence where available.
- Preserve candidate render resolution and environment information.
- Optionally apply validated saved render resolution and supported approximate World/environment lighting. Skylight behavior is approximated with a Blender World; source light placeholders can remain disabled to avoid duplicate illumination.
- Import settings, including scale, last directory, filtering and fallback smoothing options, persist across updates under the stable extension ID.

## Installation

### Install a ZIP

1. Obtain a recovery extension ZIP from the repository's Releases page when available, or build one using the instructions below.
2. Open Blender and go to **Edit > Preferences > Get Extensions**.
3. Open the menu at the top right of Get Extensions and choose **Install from Disk**.
4. Select the ZIP. Enable the add-on if necessary.
5. Choose **File > Import > Autodesk MAX Recovery (.max)** and select a MAX file.

The extension uses a different identifier from the original upstream importer, so the two can remain separate installations. If both are enabled, select the **Recovery** import command.

### Build from source

Clone the repository, check out the `recovery` branch, and run the following from the repository root with Blender available on your PATH:

```sh
git clone --branch recovery https://github.com/slebed/io_scene_max.git
cd io_scene_max
blender --background --factory-startup --command extension build --source-dir=source
```

Blender creates an installable archive named `io_scene_max_recovery-1.9.45.zip` (version changes with the manifest). Install that archive using the steps above. Do not install the GitHub repository's general source-code ZIP as a Blender extension.

## Import options and troubleshooting

- **Scale:** choose the scene unit conversion appropriate to your original Max file. For a large model, a smaller scale can make navigation easier.
- **Apply Matrix:** normally leave enabled to recover the scene's hierarchy and transforms.
- **Material / UV Maps:** leave enabled to recover materials and texture mapping.
- **Image Search:** searches for related images; disable it for a faster geometry-only inspection. Missing textures may still need to be relinked manually.
- **Collection:** optionally create a separate collection for the imported scene.
- **Smooth by angle when source groups unavailable:** leave enabled for a conservative shading fallback; adjust the angle as needed.
- **Apply scene/render/world settings:** opt in when you want recoverable source scene settings applied to the current Blender scene. Metadata is retained even when this option is off.
- **Try candidate environment image:** explicitly opt in to approximate environment recovery; its original projection and strength may be unknown.

For incomplete imports, inspect the object's Custom Properties before modifying it:

| Property | Meaning |
| --- | --- |
| `max_modifier_stack_top_to_bottom` | Source stack labels |
| `max_recovered_modifiers` | Operations reconstructed by this importer |
| `max_unrecovered_modifiers_bottom_to_top` | Operations that remain unresolved or partial |
| `max_edit_poly_histories` | Preserved Edit Poly operation IDs and known data |
| `max_unwrap_cache_faces` | Number of saved faces matched during UV recovery, where present |
| `max_unwrap_cache_geometry` | Geometry was recovered at a saved Unwrap checkpoint, rather than by replaying the earlier stack |
| `max_lookat_status` | Static constraint recovery result |
| `max_smoothing_method` | Angle fallback was applied where source smoothing information was missing |

The face attributes `max_source_material_id` and `max_smoothing_groups` preserve available source data for further inspection. Some properties are only present on objects handled by the corresponding recovery paths.

## Validation and known limitations

The v45 development build was tested on private regression scenes, including:

| Test scene | Import result |
| --- | ---: |
| 2014 modeling scene with splines, Edit Poly histories and complex UI geometry | 108 scene objects |
| Older high-detail spaceship scene | 675 scene objects |
| Later high-detail spaceship scene with complex hierarchy and newer Physical Materials | 724 scene objects |
| Seven modeled Torus Knot shapes | All seven imported |

An object count measures scene-object recovery, **not** perfect geometry, material or animation fidelity. The later spaceship test also recovered source smoothing groups on 380 meshes and used the angle fallback on 100 objects. Private source files and visual references are not distributed with this repository.

Important remaining limitations:

- Unsupported or partially reconstructed Edit Poly histories and modifier combinations.
- Complex animation, rigs, procedural controllers, constraints, skinning and keyframe playback are not generally restored.
- Third-party plug-ins and custom classes may have no equivalent in Blender.
- Some saved geometry, custom normals, selections, UV and material operations may remain incomplete.
- Renderer-specific materials, procedural textures, illumination, cameras and environment settings are approximations.
- File format details can differ across Max releases. Please keep your original .max files; never treat a recovered .blend as the only copy of the source.

## Issue reports

When reporting an issue, include the Blender version, original 3ds Max version if known, importer version, and the affected object's name/type and modifier stack. A minimal, shareable test MAX file or a small screenshot/reproduction is especially useful. Please do not upload confidential scenes, proprietary binaries, license information or restricted assets.

## Project organization and provenance

- `source/`: Blender extension code and manifest.
- `releases/`: locally archived development installers (ignored by Git).
- `private-work/`: local research and scene regression artifacts (ignored by Git).
- `LICENSE`: retained upstream GPLv2 license text.
- `LICENSE-GPL-3.0.txt`: GPLv3 license text for distribution of the recovery extension.

The importer was developed using format inspection, controlled scene comparisons, available SDK documentation, and reverse-engineering evidence. It does not bundle Autodesk executables, plugins, SDK source or raw decompilation dumps, and does not need those tools at import time.

## Credits

Built on [Autodesk MAX Importer](https://github.com/nrgsille76/io_scene_max) by Sebastian Schrand, Jens M. Plonka and Philippe Lagadec, maintained upstream by Sebastian Sille (NRGSille). The original parser draws on [FreeCAD Importer3D](https://github.com/jmplonka/Importer3D) and [olefile](https://github.com/decalage2/olefile).

The recovery fork is maintained by [slebed](https://github.com/slebed). Original copyright notices and upstream Git history are retained.

3ds Max is an Autodesk product. This is an independent Blender extension and is not affiliated with or endorsed by Autodesk or the Blender Foundation.